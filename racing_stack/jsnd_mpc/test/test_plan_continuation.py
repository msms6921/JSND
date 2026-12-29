"""Plan continuation, soft stop and expiry, without ROS."""
from types import SimpleNamespace as Msg

import numpy as np
import pytest

from jsnd_mpc.control import Control
from jsnd_mpc.fallback import Fallback, load_limits
from jsnd_mpc.recovery_map import RecoveryMap
from jsnd_mpc.vehicle import load_vehicle


def straight(speed=2., y=0.):
    pts = [Msg(x_m=i*.1, y_m=y, s_m=i*.1, psi_rad=0., vx_mps=speed, kappa_radpm=0.,
               d_left=1.5, d_right=1.5, ax_mps2=0.) for i in range(80)]
    return Msg(state='GB_TRACK', local_wpnts=pts, trailing_targets=[])


GRID = RecoveryMap(np.array([-2., -2.]), .05, np.zeros((90, 240), dtype=bool))


@pytest.fixture(params=['sim', 'jsnd_car'])
def ready(request):
    control = Control(load_vehicle(request.param), hardware=request.param != 'sim')
    z = np.array([.5, 0., 0., 1., 0., 0., 0.])
    result = control.run(z, straight(), recovery_map=GRID)
    fallback = Fallback(control, load_limits())
    fallback.accept(1_000_000_000, result, False)

    def call(after, *, dz=(0,)*7, path=None, grid=GRID, guard=lambda *a: None, now=None):
        t = 1_000_000_000+round(after*1e9)
        i = np.r_[0., np.cumsum(control.times)]
        state = np.array([np.interp(after, i, result['states'][:, j]) for j in range(7)])+dz
        return fallback.step(10.+after if now is None else now, t, state, path or straight(),
                             None, None, None, grid, guard), state
    return fallback, call


def test_continues_then_ramps_down_then_expires(ready):
    fallback, call = ready
    modes, speeds = [], []
    with pytest.raises(RuntimeError, match='soft stop time limit'):
        for k in range(1, 40):
            out, _ = call(.02*k)
            modes.append(out['mode'])
            speeds.append(out['speed'])
    first = modes.index('soft_stop')
    assert modes == ['plan_continuation']*first+['soft_stop']*(len(modes)-first)
    assert first in (10, 11) and len(modes)-first in (10, 11)
    assert np.all(np.diff(speeds[first-1:]) < 0)


@pytest.mark.parametrize('dz', [(0, .11, 0, 0, 0, 0, 0), (.31, 0, 0, 0, 0, 0, 0),
                                (0, 0, .16, 0, 0, 0, 0), (0, 0, 0, .51, 0, 0, 0)])
def test_measured_mismatch_goes_to_soft_stop_and_stays_there(ready, dz):
    fallback, call = ready
    before = fallback.command[0]
    out, z = call(.02, dz=dz)
    assert out['mode'] == 'soft_stop' and out['speed'] < min(before, z[3])
    assert call(.04)[0]['mode'] == 'soft_stop'


def test_changed_path_or_lower_cap_refuses_plan(ready):
    fallback, call = ready
    out, _ = call(.02, path=straight(y=.2))
    assert out['refused'] == 'path changed'
    assert out['u'][1] > 0  # follows the current path while braking


def test_lower_speed_cap_and_explicit_stop(ready):
    fallback, call = ready
    out, z = call(.02, path=straight(.5))
    assert out['refused'] == 'new lower speed cap' and out['speed'] <= .5
    with pytest.raises(ValueError, match='stop waypoint'):
        call(.04, path=straight(0.))


def test_obstacle_is_a_hard_stop(ready):
    def veto(*a):
        raise ValueError('obstacle')
    with pytest.raises(ValueError, match='obstacle'):
        ready[1](.02, guard=veto)


def test_wall_is_a_hard_stop(ready):
    blocked = RecoveryMap(GRID.origin, .05, np.ones_like(GRID.blocked))
    with pytest.raises(ValueError, match='occupied'):
        ready[1](.02, grid=blocked)


def test_no_plan_and_scheduling_gap(ready):
    fallback, call = ready
    call(.02)
    assert call(.04, now=11.)[0]['mode'] == 'soft_stop'
    fallback.clear()
    with pytest.raises(RuntimeError, match='no accepted plan'):
        call(.06)
