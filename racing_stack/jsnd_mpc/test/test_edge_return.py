"""Return from the track edge instead of stopping. Native solver, no ROS."""
from types import SimpleNamespace as Msg

import numpy as np
import pytest

from jsnd_mpc.control import Control
from jsnd_mpc.recovery_map import RecoveryMap
from jsnd_mpc.vehicle import load_vehicle


@pytest.fixture
def car():
    return Control(load_vehicle('jsnd_car'), hardware=True)


def corridor(side=.40):
    pts = [Msg(x_m=i*.1, y_m=0., s_m=i*.1, psi_rad=0., vx_mps=2., kappa_radpm=0.,
               d_left=side, d_right=1., ax_mps2=0.) for i in range(60)]
    return Msg(state='GB_TRACK', local_wpnts=pts, trailing_targets=[])


def walls(y):
    blocked = np.zeros((90, 240), dtype=bool)
    blocked[int(round((y+2.)/.05)):] = True   # everything left of the wall
    return RecoveryMap(np.array([-2., -2.]), .05, blocked)


def state(y, yaw=0., steer=0.):
    return np.array([.5, y, yaw, 1.2, 0., 0., steer])


def test_regular_corridor_is_unchanged(car):
    out = car.run(state(0.), corridor(), recovery_map=walls(.45))
    assert not out['at_edge'] and out['reference'][0, 3] == pytest.approx(min(2., car.target_max))   # path speed


@pytest.mark.parametrize('y', [.15, .21, .23])
def test_returns_slowly_at_edge(car, y):
    out = car.run(state(y), corridor(), recovery_map=walls(.45))
    assert out['at_edge'] and 0. < out['speed'] < car.target_max
    assert out['u'][1] < 0. and out['states'][-1, 1] < y


def test_speed_cap_falls_with_slack(car):
    caps = []
    for y in (.13, .15, .21):
        car.reset()
        z = state(y)
        z[3] = .8
        caps.append(car.run(z, corridor(), recovery_map=walls(.45))['reference'][0, 3])
    assert caps[0] > caps[1] > caps[2] == pytest.approx(car.cfg['edge_speed'])


def test_accelerates_only_after_settling_on_the_line(car):
    grid = walls(.45)
    speed = car.cfg['edge_speed']
    def cap(y, yaw=0.):
        z = state(y, yaw)
        z[3] = .8
        return car.run(z, corridor(), recovery_map=grid)['reference'][0, 3]
    assert cap(.21) == pytest.approx(speed)
    assert cap(.11) == pytest.approx(speed)          # clear of the edge, not on the line
    assert cap(.05, -.25) == pytest.approx(speed)    # on the line, not aligned
    assert cap(.05) > speed


def test_margin_veto_relaxes_following_solves_only(car):
    # A clear outline, but the predicted margin crosses a wall ahead.
    grid = walls(.45)
    grid.blocked[int((.17+2.)/.05):, int((1.4+2.)/.05):] = True
    path = corridor(.6)
    with pytest.raises(ValueError, match='occupied'):
        car.run(state(0.), path, recovery_map=grid)
    car.reset()
    out = car.run(state(0.), path, recovery_map=grid)
    assert out['at_edge'] and 0. < out['speed'] <= 1.2
    for _ in range(25):
        out = car.run(state(0.), path, recovery_map=walls(.65))
    assert not out['at_edge']


def test_wall_contact_still_stops(car):
    with pytest.raises(ValueError, match='occupied'):
        car.run(state(.32), corridor(), recovery_map=walls(.45))


def test_edge_without_map_stops(car):
    with pytest.raises(ValueError, match='missing map'):
        car.run(state(.21), corridor())


@pytest.mark.parametrize('angle', [.30, .32, .34])
@pytest.mark.parametrize('sign', [-1, 1])
def test_wheel_at_stop_with_previous_demand_is_feasible(car, sign, angle):
    z = state(0., steer=sign*angle)
    z[3] = .8
    car.last[:] = 0., sign*car.cfg['rate_max']
    out = car.run(z, corridor(1.), recovery_map=walls(1.9))
    assert abs(out['steer']) <= car.cfg['steer_max']
