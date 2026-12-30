"""Slowing down on a blocked avoidance path."""
from types import SimpleNamespace as Obj

import numpy as np
import pytest

from jsnd_mpc.avoid_hold import AvoidHold
from jsnd_mpc.reference import ObstacleStop, PathStop, Reference, trailing_cap

CFG = dict(blocked_hold_s=3., blocked_gap=1., blocked_decel=.6, blocked_width=.10, braking=2.)


def box(x, y=0., static=True, size=.3):
    return Obj(x_m=x, y_m=y, size=size, is_static=static, is_visible=True, vs=0., s_center=x)


def message(state, targets=()):
    points = [Obj(x_m=.1*i, y_m=0., s_m=.1*i, psi_rad=0., vx_mps=1.2, kappa_radpm=0.,
                  d_left=1., d_right=1., ax_mps2=0.) for i in range(60)]
    return Obj(state=state, local_wpnts=points, trailing_targets=list(targets))


@pytest.fixture
def hold():
    h = AvoidHold(CFG, .29)
    h.remember(message('OVERTAKE'))
    return h


def at(x, v=1., y=0.):
    return np.array([x, y, 0., v, 0., 0., 0.])


def test_speed_ends_before_the_object_and_old_path_is_untouched(hold):
    old = hold.path
    out = hold.apply(0., at(.5), message('TRAILING', [box(1.6, .7)]), [box(1.6, .7), box(3.4)])
    assert out.state == 'OVERTAKE' and not out.trailing_targets
    v = np.array([w.vx_mps for w in out.local_wpnts])
    x = np.array([w.x_m for w in out.local_wpnts])
    end = x[np.flatnonzero(v == 0.)[0]]
    # Centre of the car to the near edge (3.25 m), path spacing 0.1 m.
    assert .94 < 3.25-end < 1.15
    assert v[int(round(end/.1))-1] < .3
    assert np.all(v**2 <= 2*.6*np.maximum(0., end-x)+1e-9)
    assert v[10] == 1.2                       # still far away, no needless braking
    assert all(w.vx_mps == 1.2 for w in old)
    ref = Reference().build(out, at(.5), np.full(20, .05), 1.2)
    assert ref[0, 3] == pytest.approx(1.2)
    with pytest.raises(PathStop):
        Reference().build(out, at(end+.05), np.full(20, .05), 1.2)


@pytest.mark.parametrize('case', ['too close', 'moving object', 'moving target', 'left the path', 'expired', 'bad data'])
def test_no_hold_means_stop_as_before(hold, case):
    target, objects, z, now = box(1.6, .7), [box(3.4)], at(.5), 0.
    if case == 'too close':
        objects = [box(1.9)]
    elif case == 'moving object':
        objects = [box(3.4, .8, static=False)]
    elif case == 'moving target':
        target.is_static = False
    elif case == 'left the path':
        z = at(.5, y=.35)
    elif case == 'bad data':
        objects = [box(float('nan'))]
    else:
        assert hold.apply(0., z, message('TRAILING', [target]), objects)
        now = 3.1
    assert hold.apply(now, z, message('TRAILING', [target]), objects) is None
    # Not again until the car drives a new avoidance path.
    assert hold.apply(now, at(.5), message('TRAILING', [box(1.6, .7)]), []) is None


def test_box_first_seen_on_the_racing_line_brakes_from_the_present_speed():
    h = AvoidHold(CFG, .29)
    h.remember(message('GB_TRACK'))
    boxes, x, v = [box(1.75)], 0., 1.2
    speeds = []
    for i in range(80):
        out = h.apply(.025*i, at(x, v), message('TRAILING', boxes), boxes)
        if out is None:
            break
        speeds.append(np.interp(x, [w.x_m for w in out.local_wpnts], [w.vx_mps for w in out.local_wpnts]))
        v += np.clip(speeds[-1]-v, -.05, .05)     # follows the profile with a small lag
        x += .025*v
    assert speeds[0] > 1.1                        # no jump, unlike the trailing stop
    assert np.all(-np.diff(speeds) < .12)
    assert speeds[-1] < .5 and 1.6-x > .9         # and it still ends 1 m before the box
    # Too close to stop at the braking limit: the caller stops at once, as before.
    h.remember(message('GB_TRACK'))
    assert h.apply(0., at(0., 2.), message('TRAILING', boxes), boxes) is None


def test_only_a_standing_object_is_a_reason_to_wait():
    for x in (.3, 1.5):
        with pytest.raises(ObstacleStop):
            trailing_cap([box(x)], (0., 1.), 20., 1.)
    for target in (box(1.5, static=False), box(.3, static=False), box(15.), Obj(**dict(vars(box(1.5)), is_visible=False))):
        with pytest.raises(ValueError) as error:
            trailing_cap([target], (0., 1.), 20., 1.)
        assert not isinstance(error.value, ObstacleStop)
