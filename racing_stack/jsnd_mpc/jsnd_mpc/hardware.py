"""Estimate MPCC body state from odometry and steering command feedback."""
from bisect import bisect_right
from collections import deque
from dataclasses import dataclass
from math import atan, atan2, cos, hypot, isfinite, sin, tan

import numpy as np

from .model import step
from .reference import wrap
from .safety import fresh, stamp


@dataclass(frozen=True)
class SteeringForecast:
    """Measured pose followed by the response to commands already at the driver."""

    states: np.ndarray
    intervals: np.ndarray
    gain: float
    curvature_bias: float
    delay_ns: int
    end_ns: int
    last_command: float
    fixed: bool = False

    def command(self, effective_angle):
        return atan((tan(effective_angle)-self.curvature_bias)/self.gain)


class HardwareState:
    def __init__(self, vehicle, params, age, *, auxiliary_channels=('core', 'imu', 'wheel', 'pf'),
                 pose_to_cg=None, delay=0.):
        self.p = vehicle
        self.age = age
        self.delay = delay
        self.required = ('scan', *auxiliary_channels, 'servo')
        self.pose_to_cg = vehicle.lr if pose_to_cg is None else pose_to_cg
        self.gain = params['steering_angle_to_servo_gain']
        self.offset = params['steering_angle_to_servo_offset']
        if not isfinite(self.gain) or not self.gain or not 0 < self.offset < 1:
            raise ValueError('invalid CAR servo calibration')
        self.clear()

    def clear(self):
        self.latest = None
        self.times = {}
        self.delta = None
        self.servo_history = deque(maxlen=64)
        self.echoes = deque(maxlen=64)

    def steering_forecast(self, t, z, now, cfg, period):
        delay = cfg.get('steering_response_delay_s', 0.)
        if not delay or not fresh(now, t, period):
            return None
        vx = z[3]
        low, high = cfg['steering_response_min_mps'], cfg['steering_response_max_mps']
        # Fade near the edges of the measured forward speed range.
        weight = min(1., (vx-low)/.15, (high-vx)/.15)
        if weight <= 0.:
            return None
        lag_ns = round(delay*weight*1e9)
        if lag_ns == 0:
            return None
        gain = 1.+weight*(cfg['steering_response_gain']-1.)
        bias = weight*cfg['steering_response_yaw_bias_radps']*self.p.wheelbase/vx
        start = t-lag_ns
        history = [sample for sample in self.servo_history if sample[0] <= now]
        index = bisect_right(history, (start, float('inf')))-1
        if index < 0:
            return None
        history = history[index:]
        max_gap = min(self.age, 2.5*period)*1e9
        # A missing or irregular stream cannot authorize a delayed prediction.
        stamps = [stamp_ns for stamp_ns, _ in history] + [now]
        if any(b-a > max_gap for a, b in zip(stamps, stamps[1:])):
            return None
        end = now+lag_ns
        edges = [t, *(stamp_ns+lag_ns for stamp_ns, _ in history[1:] if stamp_ns < now), end]
        intervals = np.diff(edges)*1e-9
        states = np.repeat(z[None, :], len(edges), axis=0)
        for i, (_, command) in enumerate(history):
            angle = atan(gain*tan(command)+bias)
            # Keep the model's original state and tire limits near full lock.
            if abs(angle) > cfg['steer_max']:
                return None
            r = vx*tan(angle)/self.p.wheelbase
            vy = self.p.lr*r
            states[i, 4:] = vy, r, angle
            if i == len(intervals):
                break  # The final echo matures exactly at the solver origin.
            dt = intervals[i]
            x, y, yaw = states[i, :3]
            mid = yaw+.5*dt*r
            states[i+1] = (x+dt*(vx*cos(mid)-vy*sin(mid)), y+dt*(vx*sin(mid)+vy*cos(mid)),
                           wrap(yaw+dt*r), vx, vy, r, angle)
        last_command = history[-1][1]
        forecast = SteeringForecast(states, intervals, gain, bias, lag_ns, end, last_command)
        limit = cfg['steer_max']
        step = period*cfg['rate_max']
        angle = states[-1, 6]
        # The optimizer's entire first steering step must map to a reachable
        # command. Clipping an infeasible output after solving changes its path.
        if (forecast.command(max(-limit, angle-step)) < max(-limit, last_command-step)-1e-9
                or forecast.command(min(limit, angle+step)) > min(limit, last_command+step)+1e-9):
            return None
        return forecast

    def check(self, now):
        for key in self.required:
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
            self.servo_history.append((t, self.delta))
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
            offset = self.pose_to_cg
            z = np.array([pose.position.x+offset*cos(yaw), pose.position.y+offset*sin(yaw),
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

    def fixed_forecast(self, t, z):
        if self.delay <= 0.:
            return None
        states = self.ahead(t, z)
        intervals = np.full(len(states)-1, self.delay/(len(states)-1))
        delay_ns = round(self.delay*1e9)
        return SteeringForecast(states, intervals, 1., 0., delay_ns, t+delay_ns, z[6], fixed=True)
