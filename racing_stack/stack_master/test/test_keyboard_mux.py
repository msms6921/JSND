"""Exercise the real keyboard and mux callbacks entirely in memory."""
from collections import namedtuple
from pathlib import Path
import runpy
import sys
from types import SimpleNamespace as Obj
from unittest.mock import Mock
import pytest


def make_mux(monkeypatch, hardware=False, use_estop=False, game_controller_mapping=False):
    scripts = Path(__file__).resolve().parents[1] / 'scripts'
    if hardware:
        monkeypatch.syspath_prepend(str(scripts.parents[1] / 'jsnd_mpc'))
    high = '/vesc/high_level/ackermann_cmd'
    low = '/vesc/ackermann_cmd'
    output = []
    callbacks = {low: output.append}

    def command():
        return Obj(header=Obj(), drive=Obj(speed=0., steering_angle=0.))

    class FakeNode:
        def __init__(self, name):
            self.params = (dict(sim=not hardware, hardware_mpcc=hardware, use_estop=use_estop,
                                in_topic=high, out_topic=low)
                           if name == 'simple_mux' else {})
            if hardware and name == 'simple_mux':
                self.params['mpcc_vehicle_config'] = str(scripts.parent / 'config/CAR/vehicle_config.yaml')
            if name == 'simple_mux':
                self.params['game_controller_mapping'] = game_controller_mapping

        def declare_parameter(self, key, value):
            self.params.setdefault(key, value)

        def get_parameter(self, key):
            return Obj(value=self.params[key])

        def create_subscription(self, kind, topic, callback, depth):
            callbacks[topic] = callback

        def create_publisher(self, kind, topic, depth):
            return Obj(publish=callbacks[topic])

        def create_timer(self, period, callback):
            self.tick = callback

        def get_clock(self):
            return Obj(now=lambda: stamp)

        def get_logger(self):
            return Mock()

    class Stamp(int):
        def to_msg(self):
            return int(self)

        def __sub__(self, other):
            return Obj(nanoseconds=int(self) - other)

    stamp = Stamp(10_000_000_000)
    # Replace imports before evaluating either script. No DDS, pynput or
    # system keyboard hooks, even on a machine with ROS and a display.
    class Joy:
        def __init__(self):
            self.header = Obj(stamp=int(stamp))

    estop = Mock()
    estop.should_stop.side_effect = lambda scan, odom, cmd: command()
    estop_factory = Mock(return_value=estop)
    modules = {
        'rclpy': Obj(time=Obj(Time=Obj(from_msg=int))),
        'rclpy.executors': Obj(ExternalShutdownException=RuntimeError),
        'rclpy.node': Obj(Node=FakeNode),
        'rclpy.qos': Obj(qos_profile_sensor_data=None),
        'pynput': Obj(keyboard=Mock()),
        'controller.estop': Obj(EStop=estop_factory),
        'ackermann_msgs.msg': Obj(AckermannDriveStamped=command),
        'sensor_msgs.msg': Obj(Joy=Joy, LaserScan=None),
        'nav_msgs.msg': Obj(Odometry=None),
        'std_msgs.msg': Obj(Bool=Obj),
    }
    for module, fake in modules.items():
        monkeypatch.setitem(sys.modules, module, fake)
    mux = runpy.run_path(str(scripts / 'simple_mux_node.py'))['SimpleMuxNode']()
    keyboard = runpy.run_path(str(scripts / 'keyboard_joy_node.py'))['KeyboardJoyNode']()
    return Obj(mux=mux, keyboard=keyboard, callbacks=callbacks, output=output, command=command,
               high=high, stamp=stamp, Joy=Joy, estop_factory=estop_factory)


def test_keyboard_gate_auto_then_human_stop(monkeypatch):
    test = make_mux(monkeypatch)
    mux, keyboard, callbacks, output = test.mux, test.keyboard, test.callbacks, test.output
    Key = namedtuple('Key', 'char')

    def press(char):
        key = Key(char)
        keyboard._on_press(key)
        keyboard._on_release(key)
        keyboard.tick()
        mux.tick()

    incoming = test.command()
    incoming.drive.speed = 1.4
    incoming.header.stamp = test.stamp.to_msg()
    callbacks[test.high](incoming)
    press('A')
    assert not output and mux.current_host is None
    callbacks['/ego/use_keyboard'](Obj(data=True))
    press('H')
    assert mux.current_host == 'humandrive' and output[-1].drive.speed == 0.
    press('A')
    assert mux.current_host == 'autodrive' and output[-1].drive.speed == 1.4
    press('H')
    assert mux.current_host == 'humandrive' and output[-1].drive.speed == 0.


def test_sim_rb_toggles_once_per_press(monkeypatch):
    test = make_mux(monkeypatch)
    cmd = test.command()
    cmd.drive.speed = 1.4
    cmd.header.stamp = test.stamp.to_msg()
    test.mux._drive_cb(cmd)
    msg = test.Joy()
    msg.axes = [0.] * 4
    for rb in (0, 1, 1, 0, 1, 1, 0, 1):
        msg.buttons = [0, 0, 0, 0, 0, rb]
        test.mux._joy_cb(msg)
        test.mux.tick()
    assert [out.drive.speed for out in test.output] == [1.4, 1.4, 1.4, 0., 0., 0., 1.4]


def test_car_mpcc_toggle_and_rearm(monkeypatch):
    test = make_mux(monkeypatch, hardware=True, use_estop=True)
    test.estop_factory.assert_not_called()
    assert {'/scan', '/vesc/odom'}.isdisjoint(test.callbacks)
    mux = test.mux
    cmd = test.command()
    cmd.header.stamp = test.stamp.to_msg()
    cmd.drive.speed = 1.4
    mux._drive_cb(cmd)

    def pad(lb=0, rb=0, axis=0.):
        msg = test.Joy()
        msg.buttons = [0, 0, 0, 0, lb, rb]
        msg.axes = [axis]*4
        mux._joy_cb(msg)
        mux.tick()
        return test.output[-1].drive.speed if test.output else None

    def tap(**kw):
        pad(**kw)
        return pad()

    # Held at startup, or a disconnected pad, is not a new press.
    assert pad(rb=1) is None
    assert pad(axis=1.) is None
    assert pad(lb=1, axis=1.) is None
    assert pad() is None
    # RB: auto stays on after release, second press gives manual, third auto.
    assert tap(rb=1) == 1.4 and mux.current_host == 'autodrive'
    assert pad(rb=1) == 0. and mux.current_host == 'humandrive'
    assert pad(rb=1) == 0. and mux.current_host == 'humandrive'  # one toggle per press
    assert pad() == 0.
    assert pad(axis=.5) == .5
    assert pad(rb=1, axis=.5) == .5  # auto needs neutral sticks
    assert pad() == 0.
    assert tap(rb=1) == 1.4
    # LB takes over from auto and then goes idle. It never arms auto.
    assert tap(lb=1) == 0. and mux.current_host == 'humandrive'
    assert tap(lb=1) == 0. and mux.current_host == 'idle'
    assert pad(axis=.5) == 0.
    pad()
    # Stick, both buttons and the F710 disconnect reading stop auto.
    for bad in (dict(axis=.5), dict(lb=1, rb=1), dict(axis=1.)):
        assert tap(rb=1) == 1.4
        assert pad(**bad) == 0. and mux.current_host == 'idle'
        assert pad() == 0.
    # An MPC stop never resumes without a new press.
    for invalid in (0., float('nan'), float('inf'), -1., mux.auto_max_speed + .01):
        cmd.drive.speed = 1.4
        assert tap(rb=1) == 1.4
        cmd.drive.speed = invalid
        assert pad() == 0. and mux.current_host == 'idle'
        cmd.drive.speed = 1.4
        assert pad() == 0.
    # Stale pad, also with the button held through the dropout.
    assert tap(rb=1) == 1.4
    mux.pad.header.stamp -= 300_000_000
    mux.tick()
    assert test.output[-1].drive.speed == 0.
    assert pad(rb=1) == 0.
    assert pad() == 0.
    cmd.header.stamp -= 110_000_000
    assert pad(rb=1) == 0.


def test_estop_still_filters_other_mux_modes(monkeypatch):
    test = make_mux(monkeypatch, use_estop=True)
    test.estop_factory.assert_called_once_with(test.mux)
    assert {'/scan', '/vesc/odom'} <= test.callbacks.keys()
    incoming = test.command()
    incoming.header.stamp = test.stamp.to_msg()
    incoming.drive.speed = 1.4
    test.callbacks[test.high](incoming)
    test.mux.current_host = 'autodrive'
    test.mux.tick()
    assert test.output[-1].drive.speed == 0.


@pytest.mark.parametrize('hardware,full_speed', [(False, 4.), (True, 1.)])
def test_sdl_left_stick_drives_both_directions_and_dpad_does_not(monkeypatch, hardware, full_speed):
    test = make_mux(monkeypatch, hardware=hardware, game_controller_mapping=True)
    pad = test.Joy()
    pad.axes = [0.] * 6
    pad.buttons = [0] * 15
    test.mux._joy_cb(pad)
    pad.buttons[9] = 1
    test.mux._joy_cb(pad)
    pad.buttons[9] = 0
    pad.buttons[11] = 1  # D-pad up
    test.mux._joy_cb(pad)
    test.mux.tick()
    assert test.output[-1].drive.speed == 0.
    pad.buttons[11] = 0
    for direction in (1., -1.):
        pad.axes[1] = direction
        pad.axes[2] = .25
        test.mux._joy_cb(pad)
        test.mux.tick()
        assert test.output[-1].drive.speed == direction * full_speed
        assert test.output[-1].drive.steering_angle == pytest.approx(.25 * test.mux.max_steer)
def test_car_mpcc_waits_for_an_obstacle_but_not_after_a_fault(monkeypatch):
    test = make_mux(monkeypatch, hardware=True)
    mux, now = test.mux, int(test.stamp)
    mux.get_clock = lambda: Obj(now=lambda: type(test.stamp)(now))

    def drive(speed, frame='', lb=0, rb=0):
        cmd, msg = test.command(), test.Joy()
        cmd.header.stamp = msg.header.stamp = now
        cmd.header.frame_id, cmd.drive.speed = frame, speed
        msg.buttons, msg.axes = [0, 0, 0, 0, lb, rb], [0.]*4
        mux._drive_cb(cmd)
        mux._joy_cb(msg)
        mux.tick()
        return test.output[-1].drive.speed if test.output else None

    def arm(speed=1., frame=''):
        drive(speed, frame)
        drive(speed, frame, rb=1)
        return drive(speed, frame)

    wait = 'obstacle_wait'
    assert arm() == 1.
    for _ in range(90):
        now += 100_000_000
        assert drive(0., wait) == 0. and mux.current_host == 'autodrive'
    assert drive(1.) == 1.                      # starts again without RB
    assert drive(0., wait) == 0.
    now += 10_000_000_000                       # too long
    mux.pad.header.stamp = now
    assert drive(0., wait) == 0. and mux.current_host == 'idle'
    assert drive(1.) == 0.
    assert arm() == 1.
    assert drive(0.) == 0. and mux.current_host == 'idle'       # any other stop
    assert drive(1.) == 0.
    assert arm() == 1.
    drive(0., wait)
    assert drive(0., wait, lb=1) == 0. and mux.current_host == 'humandrive'
    drive(0., wait, lb=0)
    drive(0., wait, lb=1)
    assert mux.current_host == 'idle'
    # Pressing RB while the way is blocked does not arm a start by itself.
    arm(0., wait)
    assert mux.current_host == 'idle' and drive(1.) == 0.
