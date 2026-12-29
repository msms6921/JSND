"""L4acados adapter for the JSND speed-controlled chassis, no actuator I/O."""
from time import monotonic

import numpy as np

from jsnd_mpc.control import Control
from jsnd_mpc.reference import wrap

from .gp import VelocityGP
from .model import Car, N, step_function
from .solver import Controller


class LocalTrack:
    """Progress is local to the projection of each new pose on the strategy."""
    limit = .16

    def reference(self, theta):
        p = self.path
        return np.column_stack([np.interp(theta, p[:, 5], p[:, j]) for j in range(3)] + [theta])


class PaperControl(Control):
    def _setup_solvers(self, vehicle, c, hardware):
        if not hardware or vehicle.profile != 'jsnd_car':
            raise ValueError('Paper ROS controller requires JSND CAR sensors')
        self.dt = 1./30.
        self.times = np.full(N, self.dt)
        # No measured JSND torque map is available. Parameterize the existing
        # speed loop in normalized net longitudinal force, F = m * a_max * T.
        self.scale = c['accel_max']
        c.update(hz=30, horizon=N, near_steps=N-1, dt=self.dt, far_dt=self.dt,
                 effort_rate=c['delta_accel']/self.scale/self.dt,
                 steer_max=min(.30, c['steer_max']), gp_mode='prior', drive_model='net_force')
        self.car = Car(m=vehicle.m, iz=vehicle.iz, lf=vehicle.lf, lr=vehicle.lr,
                       width=vehicle.width, front=(vehicle.bf, vehicle.cf, vehicle.df),
                       rear=(vehicle.br, vehicle.cr, vehicle.dr),
                       motor=(vehicle.m*self.scale, 0.), drag=(0., 0., 0.),
                       split=1., low_speed=vehicle.high, speed_interface=True, rk_steps=9)
        self.track = LocalTrack()
        # No ETH vehicle observations are injected into the JSND controller.
        self.gp = VelocityGP()
        self.paper = Controller(self.car, self.dt, self.track, self.gp, self.target_max, limits=c)
        self.rollout = step_function(self.car, self.dt).mapaccum(N)

    def reset(self, *, keep_recovery=False):
        super().reset(keep_recovery=keep_recovery)
        self.paper.warm = None
        self.paper.solver.reset()

    def _seed(self, x):
        # Re-anchor every stage at the current path projection, including after
        # a lap wrap. Only reuse actuator rates from a mux-confirmed solution.
        if self.paper.warm is None or self.speed_target is None:
            us = np.zeros((N, 3))
            us[:, 2] = max(.1, x[3])
        else:
            prev = self.paper.warm[1]
            us = np.vstack([prev[1:], np.zeros(3)])
            us[-1, 2] = us[-2, 2]
        xs = np.vstack([x, np.asarray(self.rollout(x, us.T)).T])
        if not np.all(np.isfinite(xs)):
            raise ValueError('invalid JSND warm start')
        self.paper.warm = xs, us

    def run(self, z, strategy, frenet=None, track_length=None, recovery_map=None, track=None,
            history=(), deadline=None, lead=None):
        started = monotonic()
        c = self.cfg
        if deadline is None:
            deadline = started + c['timeout_ms']*.001
        if recovery_map is None or track is None:
            raise ValueError('missing map or racing line')
        if strategy.state not in ('GB_TRACK', 'START'):
            raise ValueError('unsupported paper mode ' + strategy.state)
        if lead is not None:
            recovery_map.check(lead, self.body_length, self.body_width)
        self.ref.build(strategy, z, self.times, self.target_max, frenet, track_length, track)
        if self.ref.recovering or abs(z[6]) > c['steer_max'] or z[3] < 0:
            raise ValueError('outside paper tracking envelope')
        p = self.track.path = self.ref.spatial
        x = np.r_[z[:6], self.last[0]/self.scale, z[6], 0.]
        self._seed(x)
        # First-tick slew limits depend on the last mux-confirmed input.
        lo = max(-c['rate_max'], self.last[1]-c['delta_rate'])
        hi = min(c['rate_max'], self.last[1]+c['delta_rate'])
        solver = self.paper.solver
        solver.constraints_set(0, 'lbu', np.array([-c['effort_rate'], lo, 0.]))
        solver.constraints_set(0, 'ubu', np.array([c['effort_rate'], hi, self.target_max]))
        self.paper.solve(x)
        _, action = self.paper.warm
        cov = self.paper.mpc.covariances_array
        if not np.isfinite(cov).all() or cov.reshape(N+1, 9, 9)[1, 3, 3] <= 0:
            raise ValueError('invalid GP covariance')
        # RTI uses a linearized prediction. Reintegrate the complete solution
        # before checking corridor, known occupancy, and physical limits.
        actual = np.vstack([x, np.asarray(self.rollout(x, action.T)).T])
        states = actual[:, [0, 1, 2, 3, 4, 5, 7]]
        arc = actual[:, 8]
        inputs = np.column_stack((actual[1:, 6]*self.scale, action[:, 1]))
        if (not np.isfinite(actual).all() or arc[-1] >= p[-1, 5]
                or not lo-1e-5 <= action[0, 1] <= hi+1e-5
                or np.min(action[:, 2]) < -1e-5 or np.max(action[:, 2]) > self.target_max+1e-5
                or np.max(abs(states[:, 6])) > c['steer_max']+1e-5
                or np.max(abs(inputs[:, 1])) > c['rate_max']+1e-5
                or np.min(inputs[:, 0]) < c['accel_min']-1e-5
                or np.max(inputs[:, 0]) > c['accel_max']+1e-5
                or np.max(abs(np.diff(actual[:, 6])))*self.scale > c['delta_accel']+1e-5):
            raise ValueError('paper plan outside actuator or path bounds')
        ref = np.column_stack([np.interp(arc, p[:, 5], p[:, j]) for j in range(5)])
        left, right = (np.interp(arc, p[:, 5], p[:, j]) for j in (6, 7))
        yaw = ref[:, 2]
        offset = (states[:, 1]-ref[:, 1])*np.cos(yaw) - (states[:, 0]-ref[:, 0])*np.sin(yaw)
        angle = wrap(states[:, 2]-yaw)
        half = (.5*self.body_width+c['margin'])*abs(np.cos(angle)) + (
            .5*self.body_length+c['margin'])*abs(np.sin(angle))
        slack = np.minimum(left-offset, right+offset)-half
        if np.min(slack) < 0:
            raise ValueError('predicted track boundary violation')
        recovery_map.check(states, self.body_length+2*c['margin'], self.body_width+2*c['margin'])
        ratio = np.hypot(inputs[:, 0], states[1:, 3]*states[1:, 5])/(self.p.mu*9.81*c['friction'])
        if np.max(ratio) > 1. or np.min(states[:, 3]) < -.05:
            raise ValueError('paper friction or reverse violation')
        first = inputs[0].copy()
        cap = min(ref[0, 3], ref[1, 3])
        speed, steer, target = self.issue(z, first, cap, False, False, self.speed_target, None)
        if (not 0 < speed <= min(cap, self.target_max) or abs(steer) > c['steer_max']
                or (z[3] > self.target_max and speed >= z[3])):
            raise ValueError('paper stop or invalid Ackermann command')
        cost = float(self.paper.solver.get_cost())
        if not np.isfinite(cost) or monotonic() >= deadline:
            raise ValueError('paper cost or deadline violation')
        self.speed_target, self.steer_target = speed, target
        return dict(speed=speed, steer=steer, steer_target=target, u=first, inputs=inputs,
                    states=states, progress=arc, progress_rate=action[:, 2], reference=ref,
                    fallback_age_ns=None, recovering=False, recovery_end_m=None, offset_m=self.ref.offset,
                    solve_ms=(monotonic()-started)*1e3, cost=cost, circle_ratio=float(ratio.max()),
                    accepted=1, edge_slack_m=float(slack[0]), at_edge=bool(slack[0] < c['edge_slack']),
                    min_margin_m=float(slack.min()+c['margin']),
                    margin=self.ref.clearance(z, self.body_length, self.body_width),
                    backend_metrics=dict(gp_mode='prior', gp_samples=0, effort=float(x[6]),
                                         effort_rate=float(action[0, 0]), period_s=self.dt))
