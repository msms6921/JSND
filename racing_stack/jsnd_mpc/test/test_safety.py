from concurrent.futures import Future
from types import SimpleNamespace as Msg

import numpy as np
import pytest

from jsnd_mpc.safety import Deadline, StatePair, check_recovery_obstacles, check_static_path, fresh
from jsnd_mpc.telemetry import DriveSummary, Residuals


def samples(ns=0, x=0):
    pose = Msg(orientation=Msg(x=0.,y=0.,z=0.,w=1.), position=Msg(x=x,y=0.))
    ts = Msg(sec=42,nanosec=ns)
    odom = Msg(header=Msg(stamp=ts,frame_id='map'), child_frame_id='base_link',
               pose=Msg(pose=pose),twist=Msg(twist=Msg(linear=Msg(x=1.,y=0.))))
    gt = Msg(header=Msg(stamp=ts,frame_id='base_link'),name=['vx','vy','r','delta'],
             position=[.8,.6,.1,.2])
    return odom,gt


def test_out_of_order_pairing_and_reset():
    state = StatePair()
    a,b = samples()
    c,d = samples(12500000)
    assert state.add('odom',a) is None
    assert state.add('odom',c) is None
    assert state.add('gt',b)[1] == pytest.approx([0,0,0,.8,.6,.1,.2])
    assert state.add('gt',d)[0] == 42_012_500_000
    with pytest.raises(ValueError,match='stamp'):
        state.add('odom',a)
    assert state.latest is None
    state.add('odom',a)
    state.add('gt',b)
    c,d = samples(25_000_000,1.)
    state.add('gt', d)
    with pytest.raises(ValueError,match='reset'):
        state.add('odom',c)
    assert state.latest is None


@pytest.mark.parametrize('bad',[np.nan,np.inf,1.5])
def test_bad_gt(bad):
    odom,gt = samples()
    gt.position[0] = bad
    state = StatePair()
    state.add('gt',gt)
    with pytest.raises(ValueError):
        state.add('odom',odom)


def test_freshness():
    assert fresh(500_000_000,405_000_000,.1)
    assert not fresh(500_000_000,399_000_000,.1)
    assert not fresh(500_000_000,501_000_000,.1)
    assert not fresh(500_000_000,0,.1)


def test_report_separates_steering_and_tracking_and_preserves_stop_counts():
    summary = DriveSummary()
    for angle in (0., .04, 0.):
        summary.observe(angle)
    summary.success(dict(state='GB_TRACK', previous_input_confirmed=True,
                         lateral_m=-.003, cycle_ms=5.))
    summary.stops['trailing stop'] += 2
    report = summary.take()
    assert report['steer_tv_rad'] == .08
    assert report['local_rms_mm'] == 3.
    assert report['stop_commands'] == {'trailing stop': 2}
    summary.observe(-.04)
    report = summary.take()
    assert report['steer_tv_rad'] == .04
    assert report['local_rms_mm'] is None
    assert not report['stop_commands']


def test_motor_report_preserves_zero_and_distinguishes_missing_feedback():
    summary = DriveSummary()
    summary.motor('command', 2307.)
    summary.motor('command', 0.)
    summary.motor('measured', 0.)
    report = summary.take()
    assert report['command_peak_abs_erpm'] == 2307.
    assert report['measured_peak_abs_erpm'] == 0.
    summary.motor('measured', -42.)
    summary.motor('command', float('nan'))
    report = summary.take()
    assert report['measured_peak_abs_erpm'] == 42.
    assert 'command_peak_abs_erpm' not in report


def test_recovery_virtual_obstacle_guards():
    now = 42_000_000_000
    states = np.zeros((3, 7))
    states[:, 0] = [0., .1, .2]
    args = (now, .2, states, [.02, .05], .58, .2032)
    check_recovery_obstacles({}, *args)  # virtual disabled
    msg = Msg(header=samples()[0].header, obstacles=[])
    check_recovery_obstacles({'static': msg, 'dynamic': msg}, *args)
    with pytest.raises(ValueError, match='stale'):
        check_recovery_obstacles({'static': None}, *args)
    with pytest.raises(ValueError, match='stale'):
        check_recovery_obstacles({'dynamic': msg}, now + 201_000_000, *args[1:])
    obs = Msg(x_m=.6, y_m=0., size=.3, vs=0., is_visible=True)
    msg.obstacles.append(obs)
    with pytest.raises(ValueError, match='static obstacle'):
        check_recovery_obstacles({'static': msg}, *args)
    obs.x_m = .98
    check_recovery_obstacles({'dynamic': msg}, *args)
    obs.vs = 3.
    with pytest.raises(ValueError, match='dynamic obstacle'):
        check_recovery_obstacles({'dynamic': msg}, *args)
    obs.x_m = np.nan
    with pytest.raises(ValueError, match='invalid'):
        check_recovery_obstacles({'static': msg}, *args)


def test_static_veto_covers_segments_and_does_not_shrink_during_braking():
    cfg = dict(speed_max=20., odom_age=.10, static_reaction_s=.15, braking=2., margin=.05,
               static_min_lookahead_m=1.5)
    states = np.zeros((4, 7))
    states[:, 0] = [0., 0., 1., 2.]  # stopped sample, then straddle object
    obs = Msg(x_m=.5, y_m=.48, size=.3, is_visible=True)
    msg = Msg(header=samples()[0].header, obstacles=[obs])
    args = (42_000_000_000, .2, states, np.array([.02,.05,.1]), .58, cfg)
    for speed in (2., .1, 0.):
        states[0, 3] = speed
        with pytest.raises(ValueError, match='predicted braking path'):
            check_static_path(msg, *args)
    obs.y_m = .50
    check_static_path(msg, *args)
    obs.x_m, obs.y_m = 2.00, 0.
    check_static_path(msg, *args)  # beyond 1.50 m lookahead + 0.49 m
    states[1, 3] = 3.  # moving faster in the reaction window, 3 m braking lookahead
    with pytest.raises(ValueError, match='predicted braking path'):
        check_static_path(msg, *args)
    states[1, 3] = 0.
    obs.x_m = 1.98
    with pytest.raises(ValueError, match='predicted braking path'):
        check_static_path(msg, *args)
    obs.x_m = np.nan
    with pytest.raises(ValueError, match='invalid'):
        check_static_path(msg, *args)
    msg.obstacles.clear()
    check_static_path(msg, *args)
    with pytest.raises(ValueError, match='stale'):
        check_static_path(msg, args[0]+201_000_000, *args[1:])
    with pytest.raises(ValueError, match='missing'):
        check_static_path(None, *args)


def test_watchdog_discards_late_result_even_when_blocked(monkeypatch):
    now = [10.]
    monkeypatch.setattr('jsnd_mpc.safety.monotonic',lambda: now[0])
    worker = Msg(submit=lambda _: Future())
    job = Deadline(.016)
    job.submit(worker,None)
    assert job.poll() is None
    now[0] += .017
    with pytest.raises(TimeoutError):
        job.poll()
    with pytest.raises(RuntimeError, match='busy'):
        job.submit(worker,None)
    job.future.set_result('stale high-speed command')
    assert job.poll() is None
    job.submit(worker,None)
    job.future.set_exception(ValueError('bad inputs'))
    with pytest.raises(ValueError,match='bad inputs'):
        job.poll()
    job.submit(worker,None)
    job.future.set_result('new solution')
    assert job.poll() == 'new solution'


def test_delayed_20ms_residual_interpolated_from_80hz_ticks():
    z = np.array([0,0,3.14,1,0,0,0.])
    residuals = Residuals(.02)
    result = dict(states=[z,z], u=np.zeros(2))
    residuals.add(1,z,result,2,'GB_TRACK')
    assert not list(residuals.observe(12500001,z))
    t = z.copy()
    t[2], t[3] = -3.14, 1.025
    row, = residuals.observe(25000001,t)
    assert row['velocity_residual'][0] == pytest.approx(.015)
    assert row['accel_observed'] == pytest.approx(.75)
    assert abs(row['residual'][2]) < .003
    assert row['end_ns'] == 20_000_001
