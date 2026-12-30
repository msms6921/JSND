"""Real car MPCC inputs. The servo echo is a command estimate, not a potentiometer."""
from collections import deque
from math import atan2, cos, hypot, isfinite, sin

import numpy as np

from .model import step
from .reference import wrap
from .safety import fresh, stamp


class HardwareState:
    def __init__(self, vehicle, params, age, delay=0.):
        self.p = vehicle
        self.delay = delay
        self.age = age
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
            if not 0 <= msg.data <= 1 or abs(self.delta) > self.p.steer_max:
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
            vx, r = twist.linear.x, twist.angular.z
            # Rear-axle base_link -> centre of gravity. No lateral wheel
            # sensor: assume no rear slip for low-speed commissioning.
            lr = self.p.lr
            z = np.array([pose.position.x+lr*cos(yaw), pose.position.y+lr*sin(yaw),
                          yaw, vx, lr*r, r, self.delta])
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

    def ahead(self, t, z):
        """States from the measurement z at t [ns] until a new command can act.

        Until then the wheels follow the commands already sent, so integrate
        those. The last row is the state to plan from. Its angle is the latest
        command, which is what the next command continues from.
        """
        n = int(np.ceil(self.delay/.02))
        states = np.repeat(z[None], n+1, axis=0)
        for i in range(n):
            x = states[i].copy()
            due = t+((i+.5)/n-1)*self.delay*1e9
            # Before the first echo, assume the oldest known command.
            x[6] = next((d for ns, d in reversed(self.echoes) if ns <= due),
                        self.echoes[0][1] if self.echoes else z[6])
            states[i+1] = step(x, np.zeros(2), self.delay/n, self.p)
            states[i+1, 3] = max(0., states[i+1, 3])
        states[-1, 6] = z[6]
        return states
