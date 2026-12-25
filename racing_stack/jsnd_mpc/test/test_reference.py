"""Use data objects instead of generated ROS messages."""
import json
from pathlib import Path
from types import SimpleNamespace as Obj

import numpy as np
import pytest

from jsnd_mpc.reference import Reference


DT = [0.02] + [0.05] * 14
REST = [0., 0., 0., 0., 0., 0., 0.]


def wp(x, y=0., yaw=0., v=2., ax=0.):
    return Obj(x_m=x, y_m=y, psi_rad=yaw, vx_mps=v, kappa_radpm=0., s_m=x,
               d_left=.5, d_right=.4, ax_mps2=ax)


def strategy(*wps, mode='GB_TRACK'):
    return Obj(state=mode, local_wpnts=list(wps), trailing_targets=[])


def test_overtake_brakes_before_curvature_peak_without_raising_local_limits():
    pts = [wp(i*.1) for i in range(40)]
    pts[4].kappa_radpm = -2.
    points = strategy(*pts, mode='OVERTAKE')
    builder = Reference(overtake_lateral_accel=2.)
    builder.build(points, REST, DT, 2.)
    assert builder.spatial[4, 3] == pytest.approx(1.)
    assert builder.spatial[0, 3] == pytest.approx(np.sqrt(1. + 2*2.*.4))
    points.state = 'GB_TRACK'
    assert builder.build(points, REST, DT, 2.)[0, 3] == pytest.approx(2.)
    points.state = 'OVERTAKE'
    pts[4].vx_mps = .25
    builder.build(points, REST, DT, 2.)
    assert builder.spatial[4, 3] == pytest.approx(.25)


def test_projection_timing_and_body_clearance():
    builder = Reference()
    pose = [.25, .1, 0., 0., 0., 0., 0.]
    msg = strategy(wp(0), wp(1), wp(2), wp(3))
    path = builder.build(msg, pose, DT, 2.)
    assert path.shape == (16, 5)
    np.testing.assert_allclose(path[:, 0], .25 + 2 * np.r_[0., np.cumsum(DT)])
    assert builder.clearance(pose, .530, .290) == pytest.approx(.4 - .145)
    pose[2] = np.pi / 2
    assert builder.clearance(pose, .530, .290) == pytest.approx(.4 - .265)
    msg.local_wpnts[0].d_left = msg.local_wpnts[1].d_left = 0.
    builder.build(msg, REST, DT, 2.)
    assert builder.clearance(REST, .530, .290) is None


def test_wrap_seam_and_duplicate_stop():
    msg = strategy(wp(0, yaw=3.12), wp(-.2, yaw=-3.12),
                   wp(-.3, yaw=-3.12), wp(-.3, v=0), wp(-.5, yaw=-3.12))
    msg.local_wpnts[0].s_m = 41.5
    pose = [0, 0, -3.14, 1., 0, 0, 0]
    path = Reference().build(msg, pose, DT, 2., track_length=41.6)
    assert np.all(abs(np.diff(path[:, 2])) < .1)
    assert path[0, 2] == pytest.approx(3.12 - 2 * np.pi)
    assert path[-1, 0] == pytest.approx(-.3)
    assert path[-1, 3] == 0.
    assert np.all(np.diff(path[:, 3]) <= 1e-10)


@pytest.mark.parametrize("mode", ["START", "RECOVERY", "OVERTAKE"])
def test_replanned_standing_departure_and_open_end(mode):
    msg = strategy(wp(0, v=0., ax=2.), wp(.1, v=.6), mode=mode)
    path = Reference().build(msg, REST, [0.05] * 30, 2.)
    # An unextended path with only two points must brake before its end.
    assert np.all(path[:, 0] <= .1)
    assert path[-1, 3] == 0.
    msg.local_wpnts.append(wp(.3))
    assert Reference().build(msg, REST, DT, 2.)[0, 3] > 0.


@pytest.mark.parametrize("mode", ["STOP", "FTGONLY", "EMERGENCY", "", "ATTACK", "LOSTLINE"])
def test_unknown_or_unsupported_state_stops(mode):
    with pytest.raises(ValueError, match='state'):
        Reference().build(strategy(wp(0), wp(1), mode=mode), REST, DT, 2.)


@pytest.mark.parametrize("points", [[], [wp(0)], [wp(0), wp(0)], [wp(0), wp(2)],
                                    [wp(0, v=-.5), wp(1)], [wp(0, v=np.nan), wp(1)],
                                    [wp(0), wp(np.inf)], [wp(0, v=0.), wp(1)],
                                    [wp(0), wp(-.1)], [wp(0, 1.2), wp(1, 1.2)]])
def test_invalid_path_and_stop_commands(points):
    with pytest.raises(ValueError):
        Reference().build(strategy(*points), REST, DT, 2.)


def test_trailing_wrap_loss_and_braking():
    msg = strategy(wp(0), wp(1), wp(2), mode='TRAILING')
    target = Obj(is_visible=True, is_static=False, vs=1., s_center=1.5)
    msg.trailing_targets = [target]
    z = [0., 0., 0., 1., 0., 0., 0.]
    builder = Reference()
    gap = (9.5, 1.), 10.
    path = builder.build(msg, z, DT, 2., *gap)
    assert path[0, 3] == pytest.approx(1.2)
    with pytest.raises(ValueError):
        builder.build(msg, z, DT, 2.)  # stale or absent Frenet
    target.s_center = 0.
    with pytest.raises(ValueError):
        builder.build(msg, z, DT, 2., *gap)
    target.s_center = 1.
    target.is_static = True
    with pytest.raises(ValueError):
        builder.build(msg, z, DT, 2., *gap)
    target.is_visible = False
    with pytest.raises(ValueError):
        builder.build(msg, z, DT, 2., *gap)
    msg.trailing_targets.clear()
    with pytest.raises(ValueError):
        builder.build(msg, z, DT, 2., *gap)


def test_path_jump_invalidates_previous_projection():
    builder = Reference()
    builder.build(strategy(wp(0, .3), wp(1, .3)), REST, DT, 2.)
    msg = strategy(wp(0, -.3), wp(1, -.3))
    with pytest.raises(ValueError, match='jump'):
        builder.build(msg, REST, DT, 2.)
    assert builder.build(msg, REST, DT, 2.)[0, 1] == -.3


def test_reentry_caps_speed_until_both_distance_and_heading_settle():
    line = strategy(*(wp(i) for i in range(5)))
    builder = Reference()
    for y, yaw, cap in ((.49, 0., 2.), (.5, 0., .55), (.4, 0., .55),
                        (.09, -.4, .55), (.09, -.1, 2.)):
        z = [.1, y, yaw, 0., 0., 0., 0.]
        ref = builder.build(line, z, DT, 2.)
        assert builder.recovering == (cap < 1.)
        assert ref[0, 3] == pytest.approx(cap)
        assert np.max(ref[:, 3]) <= cap + 1e-9
    line.local_wpnts[0].vx_mps = .25
    assert builder.build(line, [0., .51, 0., 0., 0., 0., 0.], DT, 2.)[0, 3] == pytest.approx(.25)


@pytest.mark.parametrize('pose', [(-.65, 0., 0.), (.1, -.7, 1.2), (.1, .7, -1.2)])
def test_reentry_rejects_heading_and_longitudinal_gap(pose):
    with pytest.raises(ValueError, match='heading or longitudinal'):
        Reference().build(strategy(wp(0), wp(1)), [*pose, 0., 0., 0., 0.], DT, 2.)


def test_reentry_rejects_inconsistent_limits_and_divergence():
    with pytest.raises(ValueError):
        Reference(recovery_limit=.4)
    with pytest.raises(ValueError):
        Reference(recovery_exit_heading=1.1)
    ref = Reference()
    ref.build(strategy(wp(0, .7), wp(1, .7)), REST, DT, 2.)
    with pytest.raises(ValueError, match='not closing'):
        ref.check_reentry(np.array([REST, [.3, -.04, 0., 0., 0., 0., 0.]]), .33)


def test_test0_all_iqp_windows_including_lap_seam():
    source = Path(__file__).resolve().parents[2] / 'stack_master/maps/test0/global_waypoints.json'
    wps = [Obj(**w) for w in json.loads(source.read_text())['global_traj_wpnts_iqp']['wpnts']]
    length = wps.pop().s_m  # same closure convention as the state machine
    builder = Reference()
    trip = wps + wps
    for i, point in enumerate(trip[:len(wps)+1]):
        pose = [point.x_m, point.y_m, point.psi_rad, 1., 0., 0., 0.]
        path = builder.build(strategy(*trip[i:i+50]), pose, DT, 2., track_length=length)
        assert np.all(np.isfinite(path))
        np.testing.assert_allclose(path[0, :3], pose[:3], atol=1e-9)
        assert 0. < np.min(path[:, 3]) <= np.max(path[:, 3]) <= 2. + 1e-12


def test_scaled_iqp_closed_arc_preserves_local_caps_across_seam():
    from jsnd_mpc.reference import RacingLine
    source = Path(__file__).resolve().parents[2] / 'stack_master/maps/test0/global_waypoints.json'
    pts = [Obj(**w) for w in json.loads(source.read_text())['global_traj_wpnts_iqp']['wpnts']]
    track = RacingLine(pts)
    pts.pop()
    sample = pts[-2]
    pose = [sample.x_m, sample.y_m, sample.psi_rad, 2., 0., 0., 0.]
    msg = strategy(*(pts[-2:]+pts[:4]))
    ref = Reference()
    grid = [.02]+[.05]*9+[.10]*15
    ref.build(msg, pose, grid, 4., track=track)
    assert ref.spatial[-1, 5] > 35.
    assert np.max(np.abs(np.diff(ref.spatial[:, 2]))) < .5
    assert np.min(ref.spatial[:20, 3]) > 0.
    msg.local_wpnts[3].vx_mps = 0.
    ref.build(msg, pose, grid, 4., track=track)
    assert ref.spatial[-1, 5] == pytest.approx(.3, abs=.003)
    assert ref.spatial[-1, 3] == 0.
    msg.local_wpnts[0].y_m += .8
    with pytest.raises(ValueError, match='does not match'):
        ref.build(msg, pose, grid, 4., track=track)
    pts[0].d_left = -1.
    with pytest.raises(ValueError, match='boundaries'):
        RacingLine(pts)


def test_track_speed_accounts_for_acceleration_corner_and_local_stop():
    from jsnd_mpc.reference import RacingLine
    theta = np.arange(128)*np.pi/64
    pts = [wp(5*np.sin(t), 5*(1-np.cos(t)), t, v=9.) for t in theta]
    for point in pts:
        point.kappa_radpm = .2
    track = RacingLine(pts)
    ref = Reference()
    msg = strategy(*pts[:40])
    z = [0., 0., 0., 2., 0., 0., 0.]
    ref.build(msg, z, DT, 20., track=track)
    speed, arc = ref.spatial[3:, [3, 5]].T
    assert speed[0] == pytest.approx(2.5)
    assert speed[1]**2 == pytest.approx(speed[0]**2 + 2*ref.track_accel*arc[1])
    assert max(speed)**2 == pytest.approx(ref.track_lateral_accel/.2)
    pts[5].vx_mps = 0.
    ref.build(msg, z, DT, 20., track=track)
    assert ref.spatial[-1, 3] == 0.
    assert ref.spatial[3, 3]**2 == pytest.approx(2*ref.braking*ref.spatial[-1, 5])


def test_local_planner_boundary_translation():
    from jsnd_mpc.reference import RacingLine
    theta = np.arange(64)*np.pi/32
    pts = [wp(3*np.sin(t), 3*(1-np.cos(t)), t) for t in theta]
    local = [wp(.1*i, .1) for i in range(12)]
    for w in local:
        w.d_left = w.d_right = 0.
    ref = Reference()
    ref.build(strategy(*local, mode='OVERTAKE'), REST, DT, 1., track=RacingLine(pts))
    assert ref.spatial[0, 6:8] == pytest.approx([.4, .5])
    assert np.allclose(ref.spatial[:, 1], .1)


def test_overtake_exit_preserves_acceleration_and_curvature_budgets():
    from jsnd_mpc.reference import RacingLine
    theta = np.arange(128)*np.pi/64
    pts = [wp(5*np.sin(t), 5*(1-np.cos(t)), t, v=8.) for t in theta]
    track = RacingLine(pts)
    local = [wp(.1*i, .1, v=8.) for i in range(70)]
    ref = Reference()
    msg = strategy(*local, mode='OVERTAKE')
    z = [0., .1, 0., 1.5, 0., 0., 0.]
    ref.build(msg, z, DT, 20., track=track)
    assert ref.spatial[0, 3] == pytest.approx(z[3] + ref.track_speed_lead)
    assert ref.spatial[10, 3]**2 == pytest.approx(4. + 2*ref.track_accel)
    local[10].kappa_radpm = -1.
    ref.build(msg, z, DT, 20., track=track)
    assert ref.spatial[10, 3]**2 == pytest.approx(ref.overtake_lateral_accel)


def test_immediate_stop_just_behind_projection():
    z = [.03, 0., 0., .2, 0., 0., 0.]
    with pytest.raises(ValueError, match='stop waypoint'):
        Reference().build(strategy(wp(0., v=0.), wp(.1), wp(.2)), z, DT, 2.)
