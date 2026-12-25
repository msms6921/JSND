"""Static Gym map guards, without a ROS installation or a running graph."""

from array import array
from types import SimpleNamespace as Msg

import numpy as np
import pytest

from jsnd_mpc.recovery_map import RecoveryMap


def grid():
    pos = Msg(x=-1.5, y=-1., z=0.)
    quat = Msg(x=0., y=0., z=0., w=1.)
    info = Msg(width=50, height=40, resolution=.05, origin=Msg(position=pos, orientation=quat))
    return Msg(header=Msg(frame_id="map"), info=info, data=array('b', [0]) * 2000)


def state(x=0., y=0., yaw=0.):
    return [x, y, yaw, 0., 0., 0., 0.]


@pytest.mark.parametrize('value', [100, -1, 1])
def test_whole_cell_not_just_center(value):
    msg = grid()
    original = RecoveryMap.from_msg(msg)
    # x=[.25,.30], y=[.10,.15]. Overlap near the body's front left
    # corner although the cell's center is outside the rectangle.
    msg.data[22 * 50 + 35] = value
    current = RecoveryMap.from_msg(msg)
    assert original.check([state()], .58, .2032) is None
    assert current.check([state()], .58, .18) is None
    with pytest.raises(ValueError, match='occupied or unknown'):
        current.check([state()], .58, .2032)


def test_interior_of_sweep_and_rotation():
    msg = grid()
    msg.data[20 * 50 + 35] = 100
    snapshot = RecoveryMap.from_msg(msg)
    for endpoints in ([state(x=-.2), state(x=.65)],
                      [state(yaw=-np.pi / 4), state(yaw=np.pi / 4)]):
        for z in endpoints:
            snapshot.check([z], .58, .2032)
        with pytest.raises(ValueError, match='occupied'):
            snapshot.check(endpoints, .58, .2032)


def test_diagonal_body_and_wrapped_yaw():
    msg = grid()
    # Obstacle opposite the long axis, inside its map-aligned bounding box.
    msg.data[24 * 50 + 26] = 100
    snapshot = RecoveryMap.from_msg(msg)
    snapshot.check([state(yaw=np.pi / 4)], .58, .2032)
    snapshot.check([state(yaw=3.14), state(yaw=-3.14)], .58, .2032)
    with pytest.raises(ValueError, match='occupied'):
        snapshot.check([state(yaw=-np.pi / 4)], .58, .2032)


def test_origin_and_map_bounds():
    snapshot = RecoveryMap.from_msg(grid())
    snapshot.check([state(x=-1.1), state(x=.70)], .58, .2032)
    for z in (state(x=-1.25), state(x=.75), state(y=-.9), state(y=.9)):
        with pytest.raises(ValueError, match='outside'):
            snapshot.check([state(), z], .58, .2032)


@pytest.mark.parametrize('field,value', [
    ('header.frame_id', 'base_link'), ('info.width', 42), ('info.height', 0),
    ('info.resolution', np.nan), ('info.resolution', 0.), ('info.origin.position.y', np.inf),
    ('info.origin.orientation.w', 0.), ('info.origin.orientation.z', .2),
    ('data', [np.nan] * 2000), ('data', [255] * 2000),
])
def test_invalid_map(field, value):
    msg = grid()
    target = msg
    *parents, key = field.split('.')
    for name in parents:
        target = getattr(target, name)
    setattr(target, key, value)
    with pytest.raises(ValueError):
        RecoveryMap.from_msg(msg)


@pytest.mark.parametrize('states,length,width', [
    ([], .58, .2), (state(), .58, .2), ([[0., 0., 0.]], .58, .2),
    ([state(), state(yaw=np.nan)], .58, .2), ([state()], 0., .2), ([state()], .58, np.inf)
])
def test_invalid_body(states, length, width):
    with pytest.raises(ValueError):
        RecoveryMap.from_msg(grid()).check(states, length, width)
