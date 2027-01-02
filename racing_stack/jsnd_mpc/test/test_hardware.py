"""Real input and command tests using synthetic messages only."""
from math import atan2, exp
from pathlib import Path
from types import SimpleNamespace as Msg

import numpy as np
import pytest
import yaml

from jsnd_mpc.control import Control
from jsnd_mpc.hardware import HardwareState
from jsnd_mpc.vehicle import load_vehicle

CAR = load_vehicle('jsnd_car')
NOW = 42_000_000_000


def samples():
    def header(frame, ns=0):
        return Msg(frame_id=frame, stamp=Msg(sec=42, nanosec=ns))

    q = Msg(x=0., y=0., z=0., w=1.)
    pose = Msg(pose=Msg(position=Msg(x=1., y=2.), orientation=q))
    twist = Msg(twist=Msg(linear=Msg(x=.2, y=-.08), angular=Msg(z=.3)))
    return dict(
        scan=Msg(header=header('laser', 5_000_000), angle_min=-1.8, angle_max=1.8,
                 angle_increment=.004, ranges=[1.]*901, range_min=.02, range_max=10.),
        imu=Msg(header=header('vesc_imu'), angular_velocity=Msg(z=.3)),
        core=Msg(header=header(''), state=Msg(speed=923., fault_code=0)),
        wheel=Msg(header=header('odom'), child_frame_id='base_link', twist=twist),
        pf=Msg(header=header('map'), child_frame_id='base_link', pose=pose),
        servo=Msg(data=.388),
        odom=Msg(header=header('map'), child_frame_id='base_link', pose=pose, twist=twist))


def state():
    return HardwareState(CAR, dict(steering_angle_to_servo_gain=-.99,
                                   steering_angle_to_servo_offset=.487), .1)


def test_car_state_and_servo_estimate():
    data = state()
    for key, msg in samples().items():
        data.add(key, msg, NOW)
    data.check(NOW)
    assert data.latest[1] == pytest.approx([1.144, 2., 0., .2, -.08+.3*.144, .3, .1])
    with pytest.raises(ValueError, match='stale'):
        data.check(NOW+110_000_000)
    with pytest.raises(ValueError, match='non-increasing'):
        data.add('odom', samples()['odom'], NOW)
    data.clear()
    assert data.latest is None


def test_car_slip_uses_rear_axle_velocity_and_recent_steering_echo():
    data = state()
    msgs = samples()
    msgs['odom'].twist.twist.linear.x = 1.
    for key, msg in msgs.items():
        data.add(key, msg, NOW)
    t, z = data.latest
    slip = data.slip(t, z, NOW)
    assert slip['state_ns'] == NOW
    assert slip['vy_rear_mps'] == pytest.approx(-.08)
    assert slip['alpha_r_rad'] == pytest.approx(-atan2(-.08, 1.))
    assert slip['alpha_f_rad'] == pytest.approx(.1-atan2(-.08+.3*CAR.wheelbase, 1.))
    assert slip['beta_rad'] == pytest.approx(atan2(-.08+.3*CAR.lr, 1.))

    data.echoes.clear()
    data.add('servo', Msg(data=.487), NOW+1)
    slip = data.slip(t, z, NOW+1)
    assert slip['alpha_f_rad'] is None
    assert slip['alpha_r_rad'] is not None

    z[3] = CAR.low-.01
    assert data.slip(t, z, NOW)['alpha_r_rad'] is None
    z[3] = 1.
    data.times['pf'] = NOW-110_000_000
    assert data.slip(t, z, NOW)['alpha_r_rad'] is None


@pytest.mark.parametrize('missing', ['scan', 'core', 'imu', 'wheel', 'pf', 'servo'])
def test_car_missing_input(missing):
    data = state()
    for key, msg in samples().items():
        if key != missing:
            data.add(key, msg, NOW)
    with pytest.raises(ValueError, match=missing):
        data.check(NOW)


def test_car_invalid_input():
    bad = samples()
    bad['servo'].data = np.nan
    bad['imu'].angular_velocity.z = np.inf
    bad['core'].state.fault_code = 1
    bad['scan'].ranges = [np.inf]*901
    bad['wheel'].twist.twist.linear.x = -1.
    bad['pf'].header.frame_id = 'laser'
    for key, msg in bad.items():
        if key != 'odom':
            with pytest.raises(ValueError):
                state().add(key, msg, NOW)

    data = state()
    data.add('servo', samples()['servo'], NOW)
    odom = samples()['odom']
    odom.twist.twist.linear.y = np.nan
    with pytest.raises(ValueError, match='invalid or reverse EKF twist'):
        data.add('odom', odom, NOW)


def test_state_ahead_follows_the_commands_already_sent():
    data = state()
    data.delay = .12
    z = np.array([0., 0., 0., 1., 0., 0., .2])
    assert data.ahead(NOW, z)[-1][6] == .2     # no echo yet: hold the angle
    data.echoes.extend([(NOW-200_000_000, 0.), (NOW, .2)])
    out = data.ahead(NOW, z)
    # The .2 rad command cannot have turned the car yet.
    assert out[0] == pytest.approx(z)
    assert out[-1][:3] == pytest.approx([.12, 0., 0.], abs=.002)
    assert out[-1][6] == .2                    # the next command continues here
    data.delay = 1e-4
    assert data.ahead(NOW, z)[-1][:3] == pytest.approx(z[:3], abs=1e-3)


@pytest.mark.parametrize('command,tau', [(2.8, .30), (1.2, .12)])
def test_speed_response_projects_forward_speed_from_confirmed_history(command, tau):
    data = HardwareState(CAR, dict(steering_angle_to_servo_gain=-.99,
                                   steering_angle_to_servo_offset=.487), .1, .12, speed_response=True)
    z = np.array([0., 0., 0., 2., 0., 0., 0.])
    nominal = data.ahead(NOW, z)
    data.add_speed_command(NOW-70_000_000, command)
    data.add_speed_command(NOW+1_000_000, 4.)  # unavailable at the observation time
    corrected = data.ahead(NOW, z)
    assert corrected[-1, 3] == pytest.approx(command+(z[3]-command)*exp(-.12/tau))
    assert corrected[0] == pytest.approx(z)
    data.add_speed_command(NOW+2_000_000, 0.)  # a stop invalidates moving-speed history
    assert data.ahead(NOW+2_000_000, z) == pytest.approx(nominal)
    data.add_speed_command(NOW-500_000_000, command)
    assert data.ahead(NOW, z) == pytest.approx(nominal)


def test_car_speed_command_at_launch_and_while_coasting():
    ctrl = Control(CAR, hardware=True)
    c, z = ctrl.cfg, np.zeros(7)

    def speed(v, u, last, cap=5.):
        z[3] = v
        return ctrl.issue(z, np.array([u, 0.]), cap, False, False, last, None)[0]
    assert speed(0., 2., None) > c['track_speed_lead']
    assert speed(0., 2., None, cap=.2) == .2                      # never above a path cap
    assert speed(.2, 2., .9) == pytest.approx(c['car_launch_speed'])
    assert speed(.8, 2., 2.) <= .8+c['car_speed_lead']+.05+1e-9
    assert 1. < speed(1., -.1, 1.2) < 1.2                         # mild: no jump
    assert speed(1., -2., 1.2) < 1.                               # braking: at once


@pytest.mark.parametrize('direction', [-1, 1])
def test_car_steering_command_and_feedback_at_pp_limit(direction):
    ctrl = Control(CAR, hardware=True)
    z = np.zeros(7)
    z[6] = direction * .52
    u = np.array([0., direction * 1.2])
    car_config = Path(__file__).resolve().parents[2] / 'stack_master/config/CAR/vehicle_config.yaml'
    params = yaml.safe_load(car_config.read_text())['vesc/**']['ros__parameters']
    data = HardwareState(CAR, params, .1)
    for i, recovering in enumerate((False, True)):
        _, angle, _ = ctrl.issue(z, u, 1., recovering, False, None, None)
        assert angle == direction * .53
        echo = data.gain * float(np.float32(angle)) + data.offset
        data.add('servo', Msg(data=echo), NOW+i)
        assert data.delta == pytest.approx(angle)

    with pytest.raises(ValueError, match='invalid servo command echo'):
        data.add('servo', Msg(data=data.gain * direction * .54 + data.offset), NOW+2)


def test_car_all_solvers_allow_pp_steering_step_after_full_reversal():
    ctrl = Control(CAR, hardware=True)
    arc = np.linspace(0., 8., 81)
    zero = np.zeros_like(arc)
    two = np.full_like(arc, 2.)
    path = np.column_stack((arc, zero, zero, two, zero, arc, two, two))
    z = np.array([0., 0., 0., .2, 0., 0., 0.])
    warm = np.zeros((len(ctrl.times), 3))
    warm[0, 1] = 40.  # larger than PP's 0.4 rad in a single CAR tick
    previous = np.array([0., -.4 / ctrl.times[0]])

    for solver in (ctrl.line_solver, ctrl.overtake_solver, ctrl.recovery_solver, ctrl.solver):
        _, states, *_ = solver.assess(z, path, previous, warm.ravel(), .1)
        assert states[1, 6] == pytest.approx(.4)

    _, steer, _ = ctrl.issue(z, warm[0, :2], 1., False, False, None, None)
    assert steer == pytest.approx(.4)
