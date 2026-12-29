"""Fault injection with the real CAR model, spatial envelope and nonlinear rollout."""
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from jsnd_mpc.control import Control
from jsnd_mpc.recovery_map import RecoveryMap
from jsnd_mpc.vehicle import load_vehicle


QP = 'acados SQP_RTI status 4 pass 2'


@pytest.fixture
def case():
    ctrl = Control(load_vehicle('jsnd_car'), hardware=True)
    grid = RecoveryMap(np.array([-2., -2.]), .05, np.zeros((90, 130), dtype=bool))
    z = np.array([0., 0., 0., 1., 0., 0., 0.])
    pts = [SimpleNamespace(x_m=i*.1, y_m=0., s_m=i*.1, psi_rad=0., vx_mps=2.,
                           kappa_radpm=0., d_left=1., d_right=1., ax_mps2=0.)
           for i in range(40)]
    strategy = SimpleNamespace(state='GB_TRACK', local_wpnts=pts)
    ctrl.run(z, strategy, recovery_map=grid)
    ctrl.last.fill(0.)
    # The racing line and the track edge use different weights.
    ctrl.solver = ctrl.line_solver = SimpleNamespace(solve=Mock(side_effect=RuntimeError(QP)),
                                                     assess=Mock(wraps=ctrl.line_solver.assess))
    return ctrl, grid, z, strategy


def test_best_recomputed_rollout_is_not_necessarily_newest(case):
    ctrl, grid, z, strategy = case
    history = [(i*25_000_000, np.tile([.2, w], (20, 1)))
               for i, w in enumerate([.12, 0., -.15], 1)]
    z[0] = .025
    result = ctrl.run(z, strategy, recovery_map=grid, history=history)
    assert ctrl.solver.assess.call_count == 3
    assert result['fallback_age_ns'] == 50_000_000
    assert result['states'][0] == pytest.approx(z)
    assert 0 < result['speed'] < z[3]
    assert np.all(result['inputs'][:, 0] <= 0.)
    assert result['min_margin_m'] >= ctrl.cfg['margin']


@pytest.mark.parametrize('reason', ['expired', 'stopped', 'speed', 'blocked', 'boundary',
                                    'timeout', 'infeasible', 'positive_slew', 'missing'])
def test_no_replay_on_hard_fault_or_invalid_candidate(case, reason):
    ctrl, grid, z, strategy = case
    history = [(25_000_000, np.zeros((20, 2)))]
    expected = QP
    if reason == 'expired':
        history[0] = (100_000_001, history[0][1])
    elif reason == 'stopped':
        z[3] = 0.
    elif reason == 'speed':
        for w in strategy.local_wpnts:
            w.vx_mps = .3
    elif reason == 'blocked':
        grid.blocked[:] = True
    elif reason == 'boundary':
        for w in strategy.local_wpnts:
            w.d_left = .1
        z[1] = .2   # deeper than the bounded return from the track edge
    elif reason in ('timeout', 'infeasible'):
        expected = 'solver timeout' if reason == 'timeout' else 'infeasible initial state'
        ctrl.solver.solve.side_effect = RuntimeError(expected)
    elif reason == 'positive_slew':
        ctrl.last[0] = 2.
    elif reason == 'missing':
        history = []
    with pytest.raises(RuntimeError, match=expected):
        ctrl.run(z, strategy, recovery_map=grid, history=history)
    if reason in ('timeout', 'infeasible', 'expired', 'stopped', 'missing'):
        ctrl.solver.assess.assert_not_called()


def test_time_shift_drops_consumed_controls(case):
    ctrl, grid, z, strategy = case
    old = np.zeros((20, 2))
    old[0, 1] = 2.
    old[1, 1] = .1
    result = ctrl.run(z, strategy, recovery_map=grid, history=[(25_000_000, old)])
    assert result['u'][1] == pytest.approx(.1)
    assert result['inputs'][-1, 1] == pytest.approx(0.)
