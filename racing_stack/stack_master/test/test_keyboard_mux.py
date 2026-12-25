"""Exercise the real keyboard and mux callbacks entirely in memory."""
from collections import namedtuple
from pathlib import Path
import runpy
import sys
from types import SimpleNamespace as Obj
from unittest.mock import Mock


def test_keyboard_gate_auto_then_human_stop(monkeypatch):
    scripts = Path(__file__).resolve().parents[1] / 'scripts'
    high = '/vesc/high_level/ackermann_cmd'
    low = '/vesc/ackermann_cmd'
    output = []
    callbacks = {low: output.append}

    def command():
        return Obj(header=Obj(), drive=Obj(speed=0., steering_angle=0.))

    class FakeNode:
        def __init__(self, name):
            self.params = (dict(sim=True, in_topic=high, out_topic=low)
                           if name == 'simple_mux' else {})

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
    modules = {
        'rclpy': Obj(time=Obj(Time=Obj(from_msg=int))),
        'rclpy.node': Obj(Node=FakeNode),
        'rclpy.qos': Obj(qos_profile_sensor_data=None),
        'pynput': Obj(keyboard=Mock()),
        'controller.estop': Obj(EStop=None),
        'ackermann_msgs.msg': Obj(AckermannDriveStamped=command),
        'sensor_msgs.msg': Obj(Joy=lambda: Obj(header=Obj()), LaserScan=None),
        'nav_msgs.msg': Obj(Odometry=None),
        'std_msgs.msg': Obj(Bool=Obj),
    }
    for module, fake in modules.items():
        monkeypatch.setitem(sys.modules, module, fake)
    mux = runpy.run_path(str(scripts / 'simple_mux_node.py'))['SimpleMuxNode']()
    keyboard = runpy.run_path(str(scripts / 'keyboard_joy_node.py'))['KeyboardJoyNode']()
    Key = namedtuple('Key', 'char')

    def press(char):
        key = Key(char)
        keyboard._on_press(key)
        keyboard._on_release(key)
        keyboard.tick()
        mux.tick()

    incoming = command()
    incoming.drive.speed = 1.4
    incoming.header.stamp = stamp.to_msg()
    callbacks[high](incoming)
    press('A')
    assert not output and mux.current_host is None
    callbacks['/ego/use_keyboard'](Obj(data=True))
    press('H')
    assert mux.current_host == 'humandrive' and output[-1].drive.speed == 0.
    press('A')
    assert mux.current_host == 'autodrive' and output[-1].drive.speed == 1.4
    press('H')
    assert mux.current_host == 'humandrive' and output[-1].drive.speed == 0.
