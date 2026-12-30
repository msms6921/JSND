"""ROS-independent control cycle and platform command adapters."""
from copy import copy
from math import cos, hypot, isfinite, sin
from pathlib import Path
from time import monotonic

import numpy as np
import yaml

from _jsnd_mpcc import Solver
from .reference import Reference
from .vehicle import load_vehicle, vesc_forward_limit


STEERING_RESPONSE = ('steering_response_delay_s', 'steering_response_gain',
                     'steering_response_yaw_bias_radps', 'steering_response_min_mps',
                     'steering_response_max_mps')
# Return from the track edge: extra corridor for the predicted overshoot, how
# deep the margin may be violated, and where the regular corridor resumes [m].
EDGE_ROOM, EDGE_MAX, EDGE_HOLD, EDGE_END = .10, .25, 1., 2.
STALL_SPEED, COAST = .30, -.5   # m/s, m/s²: CAR launch range, mild deceleration
EDGE_TICKS = 20   # solves with the wider corridor after the margin made one infeasible


def settings(vehicle, directory=None):
    directory = Path(directory or Path(__file__).resolve().parents[1] / 'config')
    c = yaml.safe_load((directory / 'controller.yaml').read_text())
    # Keep a finite physical bound for acados even without a user speed cap.
    if isinstance(c, dict) and c.get('speed_max') is None:
        c['speed_max'] = vehicle.v_max
    if isinstance(c, dict):
        c.setdefault('path_update_tolerance_m', c.get('recovery_exit', .10))
    if not isinstance(c, dict) or any(type(v) not in (float, int) or not isfinite(v)
                                     for v in c.values()):
        raise ValueError('controller settings must be finite numbers')
    if (any(v <= 0 for k, v in c.items() if k != 'accel_min' and k not in STEERING_RESPONSE)
            or c['accel_min'] >= 0 or not 10 <= c['hz'] <= 100
            or not 0.005 <= c['dt'] <= 0.2 or not 0.0001 <= c['max_step'] <= 0.005
            or type(c['horizon']) is not int or not 2 <= c['horizon'] <= 60
            or type(c['overtake_steer_ticks']) is not int or not 1 <= c['overtake_steer_ticks'] <= 4
            or type(c['near_steps']) is not int or not 0 < c['near_steps'] < c['horizon']-1
            or not c['dt'] <= c['far_dt'] <= .2
            or c['timeout_ms'] >= 1000/c['hz'] or c['friction'] > 1
            or c['steer_delay'] > .2 or c['car_launch_speed'] > 1.5 or c['car_speed_lead'] > .5
            or max(c['strategy_age'], c['odom_age']) > 0.5):
        raise ValueError('invalid MPCC settings or timeout exceeds control period')
    delay, gain, bias, low, high = (c.get(k, default) for k, default in
                                   zip(STEERING_RESPONSE, (0., 1., 0., .75, 1.50)))
    if not (0. <= delay <= .20 and .5 <= gain <= 2. and abs(bias) <= .25
            and 0. <= low < high):
        raise ValueError('invalid CAR steering response settings')
    c.update(zip(STEERING_RESPONSE, (delay, gain, bias, low, high)))
    for key, cap in [('speed_max', vehicle.v_max), ('steer_max', vehicle.steer_max),
                     ('rate_max', vehicle.rate_max), ('accel_max', vehicle.a_max)]:
        c[key] = min(c[key], cap)
    c['accel_min'] = max(c['accel_min'], -vehicle.a_max)
    c['recovery_speed'] = min(c['recovery_speed'], c['speed_max'])
    c['edge_speed'] = min(c['edge_speed'], c['speed_max'])
    c['overtake_rate'] = min(c['overtake_rate'], c['rate_max'])
    c['recovery_steer'] = min(c['recovery_steer'], c['steer_max'])
    c['recovery_rate'] = min(c['recovery_rate'], c['rate_max'], c['delta_rate'])
    return c


def gym_command(z, u, hold, target_cap, steer_max, gym, *, accumulated=None):
    """Invert Gym pid() on V, including its standstill branch, then cap targets.

    Gym is driven by target speed and angle. It delays steering by two ticks
    and tracks it at bang-bang rate, so the requested rate is not guaranteed.
    """
    v = hypot(z[3], z[4])
    kp = (10 if v > 0 else 2)*gym.a_max/(gym.v_max if u[0] > 0 else -gym.v_min)
    target = max(0., min(target_cap, v+u[0]/kp))
    limit = min(gym.steer_max, steer_max)
    base = z[6] if accumulated is None else accumulated
    return float(target), float(np.clip(base+hold*u[1], -limit, limit))


def reachable_steer(measured, target, tick, limit, ticks=1):
    """Quantize the target on Gym's steering grid without losing small inputs.

    Gym's delayed PID moves by one full tick even for sub-tick errors. Keep the
    demand close to the sensor to avoid windup. During OVERTAKE, allow a
    larger lead so the delayed servo can unwind on a fast curvature reversal.
    Use a relative grid so that a nonzero starting angle is also reachable.
    """
    window = ticks * tick
    accumulated = measured + min(window, max(-window, target-measured))
    angle = measured + tick * round((accumulated-measured) / tick)
    if abs(angle) > limit + 1e-9:
        angle -= np.copysign(tick, angle)
    return float(accumulated), float(min(limit, max(-limit, angle)))


class Control:
    def __init__(self, vehicle, config_dir=None, stack_config=None, *, speed_cap=None,
                 hardware=False, ackermann_targets=False):
        self.p = vehicle
        self.hardware = hardware
        c = self.cfg = settings(vehicle, config_dir)
        self.ackermann_targets = hardware or ackermann_targets
        stack = Path(stack_config or Path(__file__).resolve().parents[2] / 'stack_master/config')
        if hardware:
            if vehicle.profile != 'jsnd_car' or speed_cap is not None:
                raise ValueError('hardware requires the CAR profile')
            # Cap the reference and target separately from the OCP state
            # bound, so a slight measured overshoot still permits braking.
            c['car_target_max'] = min(c['speed_max'], c['car_speed_max'],
                                      vesc_forward_limit(stack/'CAR/vehicle_config.yaml'))
            self.body_length = c['body_length'] = vehicle.length
            self.body_width = c['body_width'] = vehicle.width
        else:
            self.gym = load_vehicle('sim', stack_config=stack_config, config_dir=config_dir)
            bridge = yaml.safe_load((stack / 'SIM/sim.yaml').read_text())['bridge']['ros__parameters']
            # Same fallback as GymBridge, independent of scan and control rates.
            hz = bridge.get('sim_step_hz', 80.)
            if type(hz) not in (int, float) or not isfinite(hz) or hz <= 0:
                raise ValueError('invalid Gym step frequency')
            self.steer_tick = c['gym_steer_tick_rad'] = self.gym.rate_max / hz
            if speed_cap is not None:  # offline Gym comparison only
                if speed_cap not in (2., 3., 4.) or speed_cap > vehicle.v_max:
                    raise ValueError('unsupported Gym test speed')
                c['speed_max'] = float(speed_cap)
            self.body_length = c['body_length'] = max(vehicle.length, self.gym.length)
            self.body_width = c['body_width'] = max(vehicle.width, self.gym.width)
        self.target_max = c.get('car_target_max', c['speed_max'])
        self.times = np.full(c['horizon'], c['far_dt'], dtype=float)
        self.times[1:1+c['near_steps']] = c['dt']
        self.times[0] = 1./c['hz']
        self.ref = self.new_reference()
        self.edge_return = True   # False restores the immediate stop (comparisons only)
        self.edge_ticks = 0       # survives reset(), or a stopped car would never leave
        self.returning = False    # hold the edge speed until settled on the line again
        self.solver = Solver(vehicle, c, self.times)
        # The regular weights answer centimetre localization noise with steering.
        self.line_solver = Solver(vehicle, dict(c, steer_rate=c['car_steer_rate'],
                                                rate_change=c['car_rate_change']), self.times) if hardware else None
        # Preallocate the same OCP with a tighter rate bound. A delayed wheel
        # reaching its stop can otherwise invalidate the next input slew bound.
        self.overtake_solver = Solver(vehicle, dict(c, rate_max=c['overtake_rate']), self.times)
        # Keep the regular speed state bound: a moving car may have to slow
        # down to the recovery speed. The reference and Gym target are capped.
        recovery = dict(c, steer_max=c['recovery_steer'], rate_max=c['recovery_rate'],
                        heading=c['recovery_heading_weight'])
        self.recovery_solver = Solver(vehicle, recovery, self.times)
        self.reset()

    def new_reference(self):
        return Reference(**{k: self.cfg[k] for k in (
            'max_offset', 'max_segment', 'braking', 'max_projection_jump',
            'recovery_limit', 'recovery_exit', 'recovery_heading', 'recovery_exit_heading',
            'recovery_speed', 'overtake_lateral_accel', 'track_lateral_accel',
            'track_accel', 'track_speed_lead')},
            launch_speed=self.cfg['car_launch_speed'] if self.hardware else 0.)

    def issue(self, z, u, cap, recovering, overtaking, speed_target, steer_target):
        """Platform command (speed, steer, steer target) for one input. No state changes."""
        c = self.cfg
        limit = c['recovery_steer'] if recovering else c['steer_max']
        if self.hardware:
            h = self.times[0]
            step = h*u[0]
            base = z[3] if speed_target is None else speed_target
            if u[0] > 0:
                # The motor stalls below about 0.15 m/s if it is asked for a
                # low speed. Skip the slow ramp and keep a clear speed error.
                if z[3] < STALL_SPEED:
                    base = max(base, c['track_speed_lead'])
            elif u[0] > COAST:
                # Give up the lead gradually, or each sign change is a jerk.
                base = min(base, max(z[3], base-h*c['accel_max']))
            else:
                base = min(base, z[3])
            ceiling = max(c['car_launch_speed'], z[3]+c['car_speed_lead']+step)
            speed = float(np.clip(base+step, 0., min(ceiling, self.target_max, cap)))
            steer = float(np.clip(z[6]+h*u[1], -limit, limit))
            return speed, steer, steer
        if self.ackermann_targets:
            h = self.times[0]
            base = z[3] if speed_target is None else speed_target
            if u[0] <= 0.:
                base = min(base, z[3])
            step = h*u[0]
            ceiling = max(c['track_speed_lead'], z[3]+.10+step)
            speed = float(np.clip(base+step, 0., min(ceiling, self.target_max, cap)))
            steer = float(np.clip(z[6]+h*u[1], -limit, limit))
            return speed, steer, steer
        limit = min(self.gym.steer_max, limit)
        speed, target = gym_command(z, u, self.times[0], cap, limit, self.gym, accumulated=steer_target)
        ticks = c['overtake_steer_ticks'] if overtaking else 1
        target, steer = reachable_steer(z[6], target, self.steer_tick, limit, ticks)
        return speed, steer, target

    def side_slack(self, state, path, arc=0.):
        """Distance [m] to the left and right corridor side beyond body and margin."""
        x, y, yaw, left, right = (np.interp(arc, path[:, 5], path[:, j]) for j in (0, 1, 2, 6, 7))
        offset = cos(yaw)*(state[1]-y)-sin(yaw)*(state[0]-x)
        angle, m = state[2]-yaw, self.cfg['margin']
        body = (.5*self.body_width+m)*abs(cos(angle))+(.5*self.body_length+m)*abs(sin(angle))
        return np.array([left-offset-body, right+offset-body])

    def _approach_edge(self, z):
        """Slow down near the track edge and leave room to steer back.

        The solver rejects any state inside the margin, although the car still
        clears the wall. Widen the corridor, fading out ahead. The unmodified
        occupancy grid then has to clear the vehicle outline.
        """
        c, path = self.cfg, self.ref.spatial
        sides = self.side_slack(z, path)
        slack = float(sides.min())
        # Leaving the edge is not enough: the car still points across the track.
        # Accelerate only once close to the line and aligned with it.
        settled = (self.ref.offset <= c['recovery_exit']
                   and self.ref.heading_error <= c['recovery_exit_heading'])
        self.returning = slack < .5*c['edge_slack'] or self.edge_ticks > 0 or (self.returning and not settled)
        if (not self.edge_return or slack < -EDGE_MAX
                or (slack >= c['edge_slack'] and not self.returning)):
            return slack, None
        corridor = path.copy()
        part = 0. if self.returning else max(0., slack)/c['edge_slack']
        cap = c['edge_speed']+part*max(0., path[:, 3].max()-c['edge_speed'])
        # Approach the lower cap at the reference deceleration, not in one step.
        cap = max(cap, z[3]-2*c['braking']*self.times[0])
        path[:, 3] = np.minimum(path[:, 3], cap)
        fade = np.clip((EDGE_END-path[:, 5])/(EDGE_END-EDGE_HOLD), 0., 1.)
        near = sides < c['edge_slack']
        if self.edge_ticks:
            near[:] = True
        path[:, 6:8] += (np.maximum(0., -sides)+EDGE_ROOM)*near*fade[:, None]
        return slack, corridor

    def reset(self, *, keep_recovery=False):
        recovering = keep_recovery and self.ref.recovering
        self.ref.reset()
        self.ref.recovering = recovering
        # After a rejected merge, do not alternate zero and drive commands
        # as the predicted footprint shifts during braking and steering lag.
        self.wait_for_stop = recovering
        self.speed_target = None
        self.steer_target = None
        self.last = np.zeros(2)
        self.warm = np.zeros(3*len(self.times))
        self.mode = None
        self.curvature = 0.

    def _assess_history(self, solver, z, history, grid, deadline, advance_ns):
        """Compare shifted controls under the current model, speed envelope and map."""
        c = self.cfg
        edges = np.r_[0., self.times.cumsum()]
        best = None
        for age_ns, controls, *advance in history:
            if not 0 < age_ns <= min(.1, c['odom_age'])*1e9:
                continue
            source_advance = advance[0] if advance else None
            if (source_advance is None) != (advance_ns is None):
                continue
            shift_ns = age_ns+(advance_ns or 0)-(source_advance or 0)
            if not 0 < shift_ns <= min(.1, c['odom_age'])*1e9:
                continue
            # Integrate the old piecewise constant inputs on the nonuniform
            # grid. The uncovered tail has zero demand, never a held command.
            integral = np.vstack((np.zeros(2), (controls*self.times[:, None]).cumsum(axis=0)))
            shifted = np.column_stack([np.interp(edges + shift_ns*1e-9, edges, col)
                                       for col in integral.T])
            request = np.zeros((len(self.times), 3))
            request[:, :2] = np.diff(shifted, axis=0)/self.times[:, None]
            request[:, 0] = np.minimum(request[:, 0], 0.)
            request[0, 0] = min(request[0, 0], -c['delta_accel'])
            remaining = deadline-monotonic()
            if remaining <= 0:
                raise TimeoutError('solver timeout')
            try:
                plan = solver.assess(z, self.ref.spatial, self.last, request.ravel(), remaining)
                grid.check(plan[1], self.body_length+2*c['margin'], self.body_width+2*c['margin'])
                if self.ref.recovering:
                    self.ref.check_reentry(plan[1], self.p.wheelbase)
            except ValueError:
                continue
            if best is None or plan[2] < best[0][2]:
                best = plan, age_ns
        return best

    def _reenter_boundary(self, solver, z, grid, deadline, corridor):
        c = self.cfg
        for lookahead in (.55, .85):
            remaining = deadline-monotonic()
            if remaining <= 0:
                raise TimeoutError('solver timeout')
            try:
                plan = solver.reenter_boundary(z, corridor, self.last,
                                               lookahead, c['recovery_speed'], remaining)
                grid.check(plan[1], self.body_length, self.body_width)
                if self.ref.recovering:
                    self.ref.check_reentry(plan[1], self.p.wheelbase)
                return plan
            except ValueError:
                continue
        return None

    def build_reference(self, strategy, z, frenet, track_length, track, forecast):
        """Retain the measured-state path and stop checks before projecting ahead."""
        measured = self.ref.build(strategy, z, self.times, self.target_max,
                                  frenet, track_length, track)
        if (not self.hardware or forecast is None or
                (strategy.state != 'GB_TRACK' and not forecast.fixed) or self.ref.recovering):
            return measured, measured, None
        prefix = forecast.states
        arc = np.r_[0., np.linalg.norm(np.diff(prefix[:, :2], axis=0), axis=1).cumsum()]
        spatial = self.ref.spatial
        if arc[-1] >= spatial[-1, 5]:
            return measured, measured, None
        path = np.column_stack([np.interp(arc, spatial[:, 5], spatial[:, j])
                                for j in (0, 1, 2, 6, 7)])
        sine, cosine = np.sin(path[:, 2]), np.cos(path[:, 2])
        lateral = (prefix[:, 1]-path[:, 1])*cosine-(prefix[:, 0]-path[:, 0])*sine
        angle = prefix[:, 2]-path[:, 2]
        margin = self.cfg['margin']
        half_body = ((self.body_width/2+margin)*np.abs(np.cos(angle))
                     + (self.body_length/2+margin)*np.abs(np.sin(angle)))
        if np.any(np.minimum(path[:, 3]-lateral, path[:, 4]+lateral) < half_body):
            return measured, measured, None
        projected = copy(self.ref)
        try:
            reference = projected.build(strategy, prefix[-1], self.times, self.target_max,
                                        frenet, track_length, track)
        except ValueError:
            return measured, measured, None
        if projected.recovering:
            return measured, measured, None
        self.ref = projected
        return reference, measured, forecast

    def run(self, z, strategy, *args, **kwargs):
        try:
            result = self._run(z, strategy, *args, **kwargs)
        except (RuntimeError, ValueError) as exc:
            if self.edge_return and any(s in str(exc) for s in (
                    'acados SQP_RTI status', 'track boundary violation', 'track too narrow',
                    'footprint intersects', 'not returning from track edge')):
                self.edge_ticks = EDGE_TICKS
            raise
        self.edge_ticks = max(0, self.edge_ticks-1)
        return result

    def _run(self, z, strategy, frenet=None, track_length=None, recovery_map=None, track=None,
             history=(), deadline=None, forecast=None, *, fallback_only=False):
        start = monotonic()
        c = self.cfg
        if deadline is None:
            deadline = start+c['timeout_ms']*0.001
        if self.wait_for_stop:
            if hypot(z[3], z[4]) > .025 or abs(z[6]) > .025:
                raise ValueError('braking before recovery retry')
            self.wait_for_stop = False
        measured = z
        _, measured_ref, forecast = self.build_reference(strategy, z, frenet, track_length, track,
                                                          forecast if recovery_map is not None else None)
        advance_ns = None
        if forecast is not None:
            recovery_map.check(forecast.states, self.body_length, self.body_width)
            z = forecast.states[-1]
            advance_ns = round(forecast.intervals.sum()*1e9)
        recovering = self.ref.recovering
        overtaking = strategy.state == 'OVERTAKE' and not recovering
        solver = self.overtake_solver if overtaking else self.solver
        if recovering:
            solver = self.recovery_solver
        if recovering and recovery_map is None:
            raise ValueError('missing recovery map')
        # The servo echo can sit exactly on a stop, or beyond the tighter
        # recovery limit. Keep the first slew window compatible with the stop.
        stop = c['recovery_steer'] if recovering else c['steer_max']
        slack, corridor = self._approach_edge(z)
        if self.edge_return:
            z = z.copy()
            z[6] = np.clip(z[6], -stop, stop)
            h, slew = self.times[0], .99*c['delta_rate']   # never an empty window by rounding
            self.last[1] = np.clip(self.last[1], (-stop-z[6])/h-slew, (stop-z[6])/h+slew)
        if self.hardware and strategy.state == 'GB_TRACK' and not recovering and corridor is None:
            solver = self.line_solver
        clear = 0. if corridor is not None else 2*c['margin']
        path = self.ref.spatial
        kappa = np.interp(0., path[:, 5], path[:, 4])
        mode = strategy.state, recovering, forecast is not None
        mode_changed = self.mode != mode
        if fallback_only and (strategy.state != 'GB_TRACK' or recovering or mode_changed
                              or z[3] <= 0 or recovery_map is None):
            raise ValueError('deadline fallback requires established track following')
        if mode_changed:
            self.steer_target = None
        if not fallback_only and (mode_changed or abs(kappa-self.curvature) > .6):
            # Start from a dynamically reachable speed and a curvature-based
            # steering guess. A straight seed cuts across corners at high speed.
            self.warm.fill(0.)
            distance, velocity, steer = 0., float(z[3]), float(z[6])
            for i, h in enumerate(self.times):
                cap = np.interp(distance, path[:, 5], path[:, 3])
                accel = np.clip((cap-velocity)/h, c['accel_min'], c['accel_max'])
                self.warm[3*i] = accel
                self.warm[3*i+2] = velocity+.5*h*accel
                distance += h*self.warm[3*i+2]
                velocity += h*accel
                curve = np.interp(distance, path[:, 5], path[:, 4])
                target = np.arctan(self.p.wheelbase*curve)
                rate = np.clip((target-steer)/h, -c['rate_max'], c['rate_max'])
                self.warm[3*i+1] = rate
                steer += h*rate
            self.mode = mode
        self.curvature = kappa
        begin = monotonic()
        budget = deadline-begin
        if budget <= 0:
            raise RuntimeError('reference timeout')
        fallback_age_ns = None
        boundary_reentry = False
        if fallback_only:
            best = self._assess_history(solver, z, history, recovery_map, deadline, advance_ns)
            if best is None:
                raise ValueError('no feasible deadline fallback')
            plan, fallback_age_ns = best
        else:
            try:
                plan = solver.solve(z, self.ref.spatial, self.last, self.warm, budget)
            except RuntimeError as exc:
                if recovery_map is None:
                    raise
                if corridor is not None and str(exc) in (
                        'initial track boundary violation', 'predicted track boundary violation'):
                    plan = self._reenter_boundary(solver, z, recovery_map, deadline, corridor)
                    if plan is None:
                        raise
                    boundary_reentry = True
                elif (str(exc).startswith('acados SQP_RTI status 4 pass ') and
                      history and not mode_changed and z[3] > 0):
                    best = self._assess_history(solver, z, history, recovery_map, deadline, advance_ns)
                    if best is None:
                        raise
                    plan, fallback_age_ns = best
                else:
                    raise
        inputs, states, cost, peak, arc, ref, margin, passes = plan
        elapsed = monotonic()-begin
        if not (np.isfinite(states).all() and np.isfinite(inputs).all() and
                isfinite(cost) and peak <= 1.000001):
            raise RuntimeError('invalid or infeasible solution')
        end_error = None
        checked_states = states
        intervals = self.times
        if forecast is not None:
            checked_states = np.vstack((forecast.states[:-1], states))
            intervals = np.r_[forecast.intervals, self.times]
        if recovery_map is not None:
            recovery_map.check(checked_states, self.body_length+clear, self.body_width+clear)
        elif corridor is not None:
            raise ValueError('missing map at track edge')
        if corridor is not None and slack < 0. and self.side_slack(states[-1], corridor, arc[-1]).min() <= slack:
            raise RuntimeError('prediction not returning from track edge')
        if recovering:
            end_error = self.ref.check_reentry(states, self.p.wheelbase)
        first = inputs[:2].copy()
        speed_cap = min(ref[0, 3], measured_ref[0, 3]) if forecast is not None else ref[0, 3]
        if boundary_reentry:
            next_speed = z[3]+self.times[0]*min(0., first[0])
            speed_cap = min(speed_cap, max(c['recovery_speed'], next_speed))
        speed, steer, self.steer_target = self.issue(
            z, first, speed_cap, recovering, overtaking, self.speed_target, self.steer_target)
        if self.ackermann_targets:
            self.speed_target = speed
        if forecast is not None:
            steer = forecast.command(steer)
        if monotonic() >= deadline:
            raise RuntimeError('cycle timeout')
        self.last = first.copy()  # pending residuals and mux history retain the issued input
        # Shift by actual control time (not by the coarser prediction grid).
        rates = np.diff(arc)/self.times
        # Average piecewise constant controls over the shifted intervals.
        # The shift is at most one interval, even at the 50/100 ms transition.
        self.warm[:] = np.column_stack((inputs.reshape(-1, 2), rates)).ravel()
        warm = self.warm.reshape(-1, 3)
        warm[:-1] += np.diff(warm, axis=0)*(self.times[0]/self.times[:-1, None])
        return dict(speed=speed, steer=steer, steer_target=self.steer_target,
                    fallback_age_ns=fallback_age_ns, boundary_reentry=boundary_reentry,
                    edge_slack_m=slack, at_edge=corridor is not None,
                    u=first, inputs=inputs.reshape(-1, 2),
                    recovering=recovering, offset_m=self.ref.offset, recovery_end_m=end_error,
                    states=states, reference=ref, measured_reference=measured_ref[0],
                    checked_states=checked_states, checked_intervals=intervals,
                    steering_forecast=forecast, model_advance_ns=advance_ns,
                    solve_ms=elapsed*1000, cost=cost,
                    circle_ratio=peak, accepted=passes, progress=arc, progress_rate=rates,
                    min_margin_m=margin+c['margin'],
                    margin=self.ref.clearance(measured, self.p.length, self.p.width))
