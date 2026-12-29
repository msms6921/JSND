"""acados SQP-RTI plus L4acados zero-order GP constraint tightening."""
import contextlib
from pathlib import Path

import casadi as ca
import numpy as np
from acados_template import AcadosOcp, ZoroDescription, AcadosSimSolver, AcadosOcpSolver
from l4acados.controllers import ZeroOrderGPMPC

from .gp import NOISE
from .model import N, NX, NU, BD, dynamics, errors, weights


def problem(car, dt, width, vx_max=3.2, limits=None):
    ocp = AcadosOcp()
    m, cost, c, opts = ocp.model, ocp.cost, ocp.constraints, ocp.solver_options
    m.name = 'crs_mpcc'
    m.x = x = ca.SX.sym('x', NX)
    m.u = u = ca.SX.sym('u', NU)
    m.xdot = ca.SX.sym('dx', NX)
    m.p = ca.SX.sym('tangent', 4)
    ocp.parameter_values = np.zeros(4)
    m.f_expl_expr = dynamics(x, u, car)
    m.f_impl_expr = m.xdot - m.f_expl_expr
    ec, el = errors(x, m.p)
    cost.cost_type = 'NONLINEAR_LS'
    m.cost_y_expr = ca.vertcat(ec, el, u, 1.)
    cost.yref = np.zeros(6)
    cost.W = weights()
    cost.cost_type_e = 'NONLINEAR_LS'
    m.cost_y_expr_e = ca.SX.zeros(0, 1)
    cost.yref_e = np.zeros(0)
    cost.W_e = np.zeros((0, 0))
    c.x0 = np.zeros(NX)
    c.idxbu = np.arange(NU)
    c.lbu = np.array([-.7, -4., 0.])
    c.ubu = np.array([.7, 4., 10.])
    if limits is not None:
        # Signed effort on the JSND speed interface. Retain the CRS OCP for ETH runs.
        c.lbu = np.array([-limits['effort_rate'], -limits['rate_max'], 0.])
        c.ubu = np.array([limits['effort_rate'], limits['rate_max'], vx_max])
    for suffix in ('', '_e'):
        setattr(c, 'idxbx'+suffix, np.arange(NX))
        setattr(c, 'lbx'+suffix, np.array([-10., -10., -1000., 0., -2., -4., 0., -.3, 0.]))
        setattr(c, 'ubx'+suffix, np.array([10., 10., 1000., vx_max, 2., 4., 1., .3, 1000.]))
        if limits is not None:
            lower, upper = getattr(c, 'lbx'+suffix), getattr(c, 'ubx'+suffix)
            lower[:2], upper[:2] = -1e4, 1e4
            lower[6], upper[6] = limits['accel_min']/limits['accel_max'], 1.
            lower[7], upper[7] = -limits['steer_max'], limits['steer_max']
        setattr(c, 'idxsbx'+suffix, np.arange(6))
        setattr(m, 'con_h_expr'+suffix, ec)
        setattr(c, 'lh'+suffix, np.array([-width]))
        setattr(c, 'uh'+suffix, np.array([width]))
        setattr(c, 'idxsh'+suffix, np.array([0]))
        for key in ('zl', 'zu', 'Zl', 'Zu'):
            setattr(cost, key+suffix, np.full(7, 500. if key.islower() else 100.))
    opts.N_horizon = N
    opts.tf = N*dt
    opts.qp_solver = 'PARTIAL_CONDENSING_HPIPM'
    opts.nlp_solver_type = 'SQP_RTI'
    opts.nlp_solver_max_iter = 1
    opts.hessian_approx = 'GAUSS_NEWTON'
    opts.integrator_type = 'ERK'
    opts.sim_method_num_stages = 4
    opts.sim_method_num_steps = car.rk_steps
    opts.levenberg_marquardt = .1
    opts.tol = 1e-4
    opts.qp_solver_iter_max = 100
    z = ZoroDescription()
    z.backoff_scaling_gamma = 1.
    z.P0_mat = np.eye(NX)*1e-6
    z.W_mat = np.diag(NOISE)
    z.fdbk_K_mat = np.zeros((NU, NX))
    z.unc_jac_G_mat = BD
    z.input_P0 = False
    z.input_P0_diag = z.input_W_diag = z.input_W_add_diag = z.output_P_matrices = True
    z.idx_lbx_t = list(range(NX))
    z.idx_ubx_t = list(range(NX))
    z.idx_lh_t, z.idx_uh_t = [0], [0]
    ocp.zoro_description = z
    ocp.make_consistent()
    return ocp


class RacingMPC(ZeroOrderGPMPC):
    """Keep generated C compiler output out of experiment metrics."""
    def build(self, **kwargs):
        self.use_cython = False
        self.ocp_solver = AcadosOcpSolver(self.ocp, json_file=kwargs['path_json_ocp'], verbose=False)
        self.sim_solver = AcadosSimSolver(self.sim, json_file=kwargs['path_json_sim'], verbose=False)


class Controller:
    def __init__(self, car, dt, track, gp, vx_max=3.2, limits=None):
        self.dt = dt
        self.track = track
        with Path('generation.log').open('w') as out, contextlib.redirect_stdout(out):
            self.mpc = RacingMPC(problem(car, dt, track.limit, vx_max, limits), B=BD,
                                      residual_model=gp, use_cython=False)
        self.solver = self.mpc.ocp_solver
        self.warm = None
        for i, weight in enumerate(np.linspace(500., 100., N+1)[1:], 1):
            for key in ('zl', 'zu'):
                self.solver.cost_set(i, key, np.full(7, weight))

    def solve(self, state):
        if self.warm is None:
            speed = np.linspace(state[3], 1.5, N+1)
            progress = state[8] + self.dt*np.cumsum(speed)
            states = np.tile(state, (N+1, 1))
            states[:, :3] = self.track.reference(progress)[:, :3]
            states[:, 3] = speed
            states[:, 8] = progress
            actions = np.tile([0., 0., state[3]], (N, 1))
        else:
            states, actions = self.warm
        states[0] = state
        self.mpc.p_hat_nonlin[:] = self.track.reference(states[:, 8])
        for i in range(N):
            self.solver.set(i, 'x', states[i])
            self.solver.set(i, 'u', actions[i])
        self.solver.set(N, 'x', states[N])
        self.solver.constraints_set(0, 'lbx', state)
        self.solver.constraints_set(0, 'ubx', state)
        self.mpc.solve()
        x, u = self.mpc.get_solution()
        if not np.isfinite(x).all() or not np.isfinite(u).all():
            raise RuntimeError('Non-finite solution')
        self.warm = x, u  # CRS theta_shift_index = 0
        return u[0]
