"""Real car MPCC inputs. The servo echo is a command estimate, not a potentiometer."""
from collections import deque
from math import atan2, cos, expm1, hypot, isfinite, sin

import numpy as np

from .model import slip_angles, step
from .reference import wrap
from .safety import fresh, stamp


DRIVE_DELAY = .07      # s, from mux receipt to longitudinal response
DRIVE_ACCEL_TAU = .30  # s, 1_2_1 CAR training bag
DRIVE_BRAKE_TAU = .12  # s
DRIVE_MIN_SPEED = .6   # m/s, lowest fitted speed command


class HardwareState:
    def __init__(self, vehicle, params, age, delay=0., *, speed_response=False):
        self.p = vehicle
        self.delay = delay
        self.age = age
        self.speed_response = speed_response
        self.gain = params['steering_angle_to_servo_gain']
        self.offset = params['steering_angle_to_servo_offset']
        if not isfinite(self.gain) or not self.gain or not 0 < self.offset < 1:
            raise ValueError('invalid CAR servo calibration')
        self.clear()

    def clear(self):
        self.latest = None
        self.times = {}
        self.delta = None
        self.echoes = deque(maxlen=64)  # (receipt ns, commanded angle)
        self.speed_commands = deque(maxlen=64)  # (mux receipt ns, speed target)

    def add_speed_command(self, t, speed):
        if (not DRIVE_MIN_SPEED <= speed <= self.p.v_max
                or (self.speed_commands and t <= self.speed_commands[-1][0])):
            self.speed_commands.clear()
            return
        self.speed_commands.append((t, speed))

    def _speed_targets(self, t, step_time, count):
        targets = []
        for i in range(count):
            # Requests past the observation time use the latest known target.
            due = min(t, t + round(((i+.5)*step_time - DRIVE_DELAY)*1e9))
            command = next(((ns, v) for ns, v in reversed(self.speed_commands) if ns <= due), None)
            if command is None or not fresh(due, command[0], self.age):
                return None
            targets.append(command[1])
        return targets

    def check(self, now):
        for key in ('scan', 'core', 'imu', 'wheel', 'pf', 'servo'):
            # URG timestamps the first beam in the configured window. On
            # this car that stamp can lead receipt by about 5 ms.
            t = self.times.get(key, 0)
            if key == 'scan' and now < t <= now + 10_000_000:
                continue
            if not fresh(now, t, self.age):
                raise ValueError('missing or stale ' + key)

    def add(self, channel, msg, now):
        t = now if channel == 'servo' else stamp(msg)
        if t <= self.times.get(channel, 0):
            raise ValueError('non-increasing ' + channel + ' stamp')
        self.times[channel] = t
        if channel == 'servo':
            self.delta = (msg.data-self.offset)/self.gain
            # AckermannDrive.steering_angle crosses the mux as float32.
            if not 0 <= msg.data <= 1 or abs(self.delta) > self.p.steer_max + 1e-6:
                raise ValueError('invalid servo command echo')
            self.echoes.append((now, self.delta))
        elif channel == 'core':
            if msg.state.fault_code or not isfinite(msg.state.speed):
                raise ValueError('VESC fault or invalid speed')
        elif channel == 'scan':
            ranges = np.asarray(msg.ranges)
            valid = np.isfinite(ranges) & (ranges >= msg.range_min) & (ranges <= msg.range_max)
            if (msg.header.frame_id != 'laser' or not msg.angle_min < 0 < msg.angle_max
                    or not 0 < msg.angle_increment < 1. or not 0 < msg.range_min < msg.range_max
                    or abs((len(ranges)-1)*msg.angle_increment
                           - (msg.angle_max-msg.angle_min)) > msg.angle_increment
                    or not valid.any()):
                raise ValueError('invalid LiDAR scan')
        elif channel == 'imu':
            if msg.header.frame_id != 'vesc_imu' or not isfinite(msg.angular_velocity.z):
                raise ValueError('invalid corrected IMU')
        elif channel == 'wheel':
            if (msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_link'
                    or not isfinite(msg.twist.twist.linear.x) or msg.twist.twist.linear.x < 0):
                raise ValueError('invalid or reverse wheel odometry')
        elif channel in ('odom', 'pf'):
            pose = msg.pose.pose
            q = pose.orientation
            if (msg.header.frame_id != 'map' or msg.child_frame_id != 'base_link'
                    or not 0.99 < hypot(q.x, q.y, q.z, q.w) < 1.01
                    or not isfinite(pose.position.x) or not isfinite(pose.position.y)):
                raise ValueError('invalid ' + channel + ' pose')
            if channel == 'pf' or self.delta is None:
                return
            yaw = atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            twist = msg.twist.twist
            vx, vy, r = twist.linear.x, twist.linear.y, twist.angular.z
            # EKF twist is at the rear axle. Translate to the center of gravity.
            lr = self.p.lr
            z = np.array([pose.position.x+lr*cos(yaw), pose.position.y+lr*sin(yaw),
                          yaw, vx, vy+lr*r, r, self.delta])
            if not np.isfinite(z).all() or vx < -.05:
                raise ValueError('invalid or reverse EKF twist')
            if abs(vx) < .05:
                z[3] = 0.  # match the wheel odometry dead band
            if self.latest is not None:
                last, prev = self.latest
                if (t-last > self.age*1e9 or np.linalg.norm(z[:2]-prev[:2]) > .40
                        or abs(wrap(yaw-prev[2])) > .6):
                    raise ValueError('EKF jump or gap')
            self.latest = t, z
            return self.latest

    def slip(self, t, z, now):
        """Slip telemetry for the received state, before delay compensation."""
        vx, vy, r = map(float, z[3:6])
        echo = next(((ns, angle) for ns, angle in reversed(self.echoes) if ns <= t), None)
        delta = echo[1] if echo is not None and fresh(t, echo[0], self.age) else None
        af = ar = beta = None
        if (vx >= self.p.low and fresh(now, t, self.age)
                and all(fresh(now, self.times.get(key, 0), self.age)
                        for key in ('pf', 'imu', 'wheel'))):
            af, ar = slip_angles(vx, vy, r, delta if delta is not None else 0., self.p)
            if delta is None:
                af = None
            beta = atan2(vy, vx)
        return dict(state_ns=t, vx_mps=vx, vy_cg_mps=vy, vy_rear_mps=vy-self.p.lr*r,
                    yaw_rate_radps=r, steering_echo_rad=delta,
                    alpha_f_rad=af, alpha_r_rad=ar, beta_rad=beta)

    def ahead(self, t, z):
        """States from the measurement z at t [ns] until a new command can act.

        Until then the wheels follow the commands already sent, so integrate
        those. The last row is the state to plan from. Its angle is the latest
        command, which is what the next command continues from.
        """
        n = int(np.ceil(self.delay/.02))
        states = np.repeat(z[None], n+1, axis=0)
        if not n:
            return states
        dt = self.delay/n
        targets = self._speed_targets(t, dt, n) if self.speed_response and z[3] >= self.p.high else None
        u = np.zeros(2)
        for i in range(n):
            x = states[i].copy()
            due = t+((i+.5)/n-1)*self.delay*1e9
            # Before the first echo, assume the oldest known command.
            x[6] = next((d for ns, d in reversed(self.echoes) if ns <= due),
                        self.echoes[0][1] if self.echoes else z[6])
            predicted_vx = None
            if targets is not None:
                error = targets[i] - x[3]
                tau = DRIVE_ACCEL_TAU if error >= 0. else DRIVE_BRAKE_TAU
                dv = -error * expm1(-dt/tau)
                u[0] = dv/dt
                predicted_vx = x[3]+dv
            states[i+1] = step(x, u, dt, self.p)
            # The response fit already includes the net longitudinal losses.
            states[i+1, 3] = predicted_vx if predicted_vx is not None else max(0., states[i+1, 3])
        states[-1, 6] = z[6]
        return states
