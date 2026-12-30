"""Real input and command tests using synthetic messages only."""
from types import SimpleNamespace as Msg

import numpy as np
import pytest

from jsnd_mpc.control import Control
from jsnd_mpc.hardware import HardwareState
from jsnd_mpc.control import settings
from jsnd_mpc.vehicle import load_vehicle

CAR = load_vehicle('jsnd_car')
NOW = 42_000_000_000


def samples():
    def header(frame, ns=0):
        return Msg(frame_id=frame, stamp=Msg(sec=42, nanosec=ns))

    q = Msg(x=0., y=0., z=0., w=1.)
    pose = Msg(pose=Msg(position=Msg(x=1., y=2.), orientation=q))
    twist = Msg(twist=Msg(linear=Msg(x=.2), angular=Msg(z=.3)))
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
    assert data.latest[1] == pytest.approx([1.162, 2., 0., .2, .3*.162, .3, .1])
    with pytest.raises(ValueError, match='stale'):
        data.check(NOW+110_000_000)
    with pytest.raises(ValueError, match='non-increasing'):
        data.add('odom', samples()['odom'], NOW)
    data.clear()
    assert data.latest is None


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


def test_virtual_odom_and_servo_use_the_same_estimator():
    vehicle = load_vehicle('sim')
    value = HardwareState(vehicle, dict(steering_angle_to_servo_gain=-1.2,
                                        steering_angle_to_servo_offset=.5), .1,
                          auxiliary_channels=(), pose_to_cg=0.)
    data = samples()
    data['servo'].data = .38
    for channel in ('scan', 'servo', 'odom'):
        value.add(channel, data[channel], NOW)
    value.check(NOW)
    assert value.latest[1] == pytest.approx([1., 2., 0., .2, .3*vehicle.lr, .3, .1])


def test_delayed_steering_uses_only_received_commands():
    value = state()
    cfg = dict(settings(CAR), steering_response_delay_s=.070)
    for ms, angle in ((-90, 0.), (-50, .12), (-10, -.10), (0, -.08), (10, .2)):
        value.add('servo', Msg(data=value.offset+value.gain*angle), NOW+ms*1_000_000)
    z = np.array([1., 2., 0., 1.1, 0., 0., -.08])
    forecast = value.steering_forecast(NOW, z, NOW, cfg, .025)
    lag = cfg['steering_response_delay_s']
    assert forecast.end_ns == NOW+round(lag*1e9)
    assert forecast.intervals == pytest.approx([lag-.050, .040, .010])
    yaw_rate = 1.21*z[3]/CAR.wheelbase*np.tan([0., .12, -.10, -.08])+.035
    assert forecast.states[:, 5] == pytest.approx(yaw_rate)
    assert forecast.states[-1, 2] == pytest.approx(forecast.intervals @ yaw_rate[:-1])
    assert forecast.command(forecast.states[-1, 6]) == pytest.approx(-.08)
    assert forecast.states[0, :3] == pytest.approx(z[:3])


@pytest.mark.parametrize('invalid', ['gap', 'too_slow', 'stale', 'lock', 'reset'])
def test_steering_forecast_requires_fresh_in_range_history(invalid):
    value = state()
    cfg = dict(settings(CAR), steering_response_delay_s=.070)
    z = np.array([0., 0., 0., 1.1, 0., 0., 0.])
    angle = .33 if invalid == 'lock' else .1
    echoes = (-90, 0) if invalid == 'gap' else (-90, -60, -40, -20, 0)
    for ms in echoes:
        value.add('servo', Msg(data=value.offset+value.gain*angle), NOW+ms*1_000_000)
    if invalid == 'reset':
        value.clear()
    if invalid == 'too_slow':
        z[3] = .5
    t = NOW-26_000_000 if invalid == 'stale' else NOW
    assert value.steering_forecast(t, z, NOW, cfg, .025) is None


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
