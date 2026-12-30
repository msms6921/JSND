"""Diagnostics and post-observation residuals. No control dependency on future samples."""
from collections import Counter, deque
from math import cos, sin, hypot, isfinite

import numpy as np

from .model import blend, tire_forces
from .reference import wrap


class DriveSummary:
    """Bounded, per-report aggregates for sessions without a rosbag."""

    def __init__(self):
        self.last_angle = None
        self._clear()

    def _clear(self):
        self.stops = Counter()
        self.fallbacks = self.edges = self.boundary_reentries = 0
        self.bridged = Counter()
        self.replans = Counter()
        self.modes = Counter()
        self.samples = self.confirmed = 0
        self.steer_tv = self.lateral_squared = self.peak_ms = 0.
        self.motor_peaks = {}

    def motor(self, channel, erpm):
        if isfinite(erpm):
            key = channel + '_peak_abs_erpm'
            self.motor_peaks[key] = max(self.motor_peaks.get(key, 0.), abs(erpm))

    def observe(self, angle):
        if self.last_angle is not None:
            self.steer_tv += abs(angle - self.last_angle)
        self.last_angle = angle
        self.samples += 1

    def success(self, data):
        self.fallbacks += int(data.get('status') == 'fallback')
        self.boundary_reentries += int(data.get('status') == 'boundary_reentry')
        self.edges += int(bool(data.get('at_edge')))
        if data.get('replanned_for'):
            self.replans[data['replanned_for']] += 1
        self.modes[data['state']] += 1
        self.confirmed += int(data['previous_input_confirmed'])
        self.lateral_squared += data['lateral_m'] ** 2
        self.peak_ms = max(self.peak_ms, data['cycle_ms'])

    def take(self):
        n = self.modes.total()
        report = dict(feasible_by_state=self.modes, previous_mux_matches=self.confirmed,
                      fallback_commands=self.fallbacks, boundary_reentry_commands=self.boundary_reentries,
                      replanned_for=self.replans, edge_commands=self.edges, bridged=self.bridged,
                      stop_commands=self.stops, gym_samples=self.samples,
                      steer_tv_rad=round(self.steer_tv, 4), max_success_ms=round(self.peak_ms, 2),
                      local_rms_mm=round(1000*(self.lateral_squared/n)**.5, 2) if n else None)
        report.update(self.motor_peaks)
        self._clear()
        return report


def diagnostics(p, z, result):
    x, y, psi, v, _ = result['reference'][0]
    if result.get('steering_forecast') is not None:
        x, y, psi, v, _ = result['measured_reference']
    af, ar, ff, fr = tire_forces(z, p)
    return dict(vx=z[3], vy=z[4], r=z[5], delta=z[6], weight=blend(z[3], p),
                alpha_f=af, alpha_r=ar, Fyf=ff, Fyr=fr,
                lateral_m=(z[1]-y)*cos(psi)-(z[0]-x)*sin(psi),
                heading_rad=wrap(z[2]-psi), speed_error_mps=z[3]-v,
                controller='MPCC', theta_m=float(result['progress'][-1]),
                progress_rate_mps=float(result['progress_rate'][0]),
                predicted_margin_m=result['min_margin_m'], boundary_margin_m=result['margin'],
                friction_utilization=result['circle_ratio'],
                solver_ms=result['solve_ms'], objective=result['cost'],
                accepted_steps=result['accepted'])


class Residuals:
    def __init__(self, dt):
        self.period_ns = round(dt*1e9)
        self.clear()

    def clear(self):
        self.samples = deque(maxlen=16)
        self.pending = deque(maxlen=16)  # covers the CAR steering delay

    def add(self, stamp, z, result, command_stamp, mode):
        predicted = result['states'][1]
        forecast = result.get('steering_forecast')
        if forecast is not None:
            elapsed = np.r_[0., forecast.intervals.cumsum()]
            dt = self.period_ns*1e-9
            if dt > elapsed[-1]:
                return  # The nominal trajectory starts at a different timestamp.
            i = min(int(np.searchsorted(elapsed, dt, side='right'))-1, len(elapsed)-2)
            left, right = forecast.states[i:i+2]
            fraction = (dt-elapsed[i])/forecast.intervals[i]
            predicted = left.copy()
            predicted[:2] += fraction*(right[:2]-left[:2])
            predicted[2] = wrap(left[2]+fraction*wrap(right[2]-left[2]))
            # The observation's steering field is a servo command echo.
            predicted[6] = forecast.last_command
        self.pending.append((stamp, z, predicted, result['u'], command_stamp, mode, forecast is not None))

    def observe(self, t, observation):
        self.samples.append((t, observation))
        while self.pending and self.pending[0][0]+self.period_ns <= t:
            start, z, predicted, u, command_stamp, mode, delayed = self.pending.popleft()
            end = start+self.period_ns
            for (a, left), (b, right) in zip(self.samples, list(self.samples)[1:]):
                if a <= end <= b and 0 < b-a <= 40_000_000:
                    diff = right-left
                    diff[2] = wrap(diff[2])
                    actual = left + (end-a)/(b-a)*diff
                    err = actual-predicted
                    err[2] = wrap(err[2])
                    dt = self.period_ns*1e-9
                    v = hypot(*z[3:5])
                    yield dict(start_ns=start, end_ns=end, dt=dt, bracket_ns=[a,b],
                               command_ns=command_stamp, mode=mode, z=z.tolist(), u=u.tolist(),
                               steering_delay_model=delayed,
                               predicted=predicted.tolist(), observed=actual.tolist(),
                               residual=err.tolist(), velocity_residual=err[3:6].tolist(),
                               accel_observed=(hypot(*actual[3:5])-v)/dt,
                               accel_predicted=(hypot(*predicted[3:5])-v)/dt,
                               rate_observed=(actual[6]-z[6])/dt)
                    break
