"""Loopback-only Jazzy integration test. No drivers, devices, or live command topics."""
from collections import deque
import importlib.util
import json
import os
import sys
import subprocess
import yaml
from time import monotonic

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from ackermann_msgs.msg import AckermannDriveStamped
from f110_msgs.msg import BehaviorStrategy, WpntArray, Wpnt
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import Imu, Joy, LaserScan
from std_msgs.msg import Float64, String
from vesc_msgs.msg import VescStateStamped

from .ros import ActivePaperNode, PaperNode
from .data import ROOT


def mux_node():
    path = ROOT/'install/stack_master/lib/stack_master/simple_mux_node.py'
    spec = importlib.util.spec_from_file_location('paper_fixture_mux', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.SimpleMuxNode()


def make_line():
    points = []
    for i in range(128):
        angle = i*2*np.pi/128
        points.append(Wpnt(id=i, s_m=float(3*angle), x_m=float(3*np.sin(angle)),
                           y_m=float(3*(1-np.cos(angle))), psi_rad=float(angle),
                           kappa_radpm=1./3, vx_mps=1.2, d_left=.85, d_right=.85))
    return points


class Fixture(Node):
    def __init__(self):
        super().__init__('paper_fixture')
        self.enabled = True
        self.block = self.fault = self.stop_path = False
        self.button = None
        self.send_pad = True
        self.vx = 0.
        self.diag = deque(maxlen=50)
        self.shadow = deque(maxlen=50)
        self.forwarded = deque(maxlen=50)
        self.commands = deque(maxlen=50)
        self.erpm, self.servo, self.brakes = [], [], []
        for topic, values in (('erpm', self.erpm), ('servo', self.servo), ('brake', self.brakes)):
            self.create_subscription(Float64, '/fixture/'+topic,
                                     lambda m, target=values: target.append(m.data), 10)
        self.create_subscription(String, '/mpc/diagnostics',
                                 lambda m: self.diag.append(json.loads(m.data)), 10)
        self.create_subscription(String, '/paper_shadow/mpc/diagnostics',
                                 lambda m: self.shadow.append(json.loads(m.data)), 10)
        self.create_subscription(AckermannDriveStamped, '/fixture/mux', lambda m: self.forwarded.append(m), 10)
        self.create_subscription(AckermannDriveStamped, '/fixture/high', lambda m: self.commands.append(m), 10)
        self.msg = {}
        for name, typ in [('/scan', LaserScan), ('/vesc/sensors/core', VescStateStamped),
                          ('/vesc/sensors/imu_corrected', Imu), ('/vesc/odom', Odometry),
                          ('/pf/pose/odom', Odometry), ('/car_state/odom', Odometry),
                          ('/vesc/sensors/servo_position_command', Float64),
                          ('/behavior_strategy', BehaviorStrategy), ('/fixture/joy', Joy)]:
            self.msg[name] = self.create_publisher(typ, name, 2), typ()
        scan = self.msg['/scan'][1]
        scan.header.frame_id = 'laser'
        scan.angle_min, scan.angle_max, scan.angle_increment = -1.8, 1.8, .01
        scan.range_min, scan.range_max = .02, 10.
        scan.ranges = [4.]*361
        self.msg['/vesc/sensors/imu_corrected'][1].header.frame_id = 'vesc_imu'
        self.msg['/vesc/sensors/servo_position_command'][1].data = .487
        for topic in ('/vesc/odom', '/pf/pose/odom', '/car_state/odom'):
            odom = self.msg[topic][1]
            odom.header.frame_id = 'odom' if topic == '/vesc/odom' else 'map'
            odom.child_frame_id = 'base_link'
            odom.pose.pose.position.x = -.162
            odom.pose.pose.orientation.w = 1.
        self.line = WpntArray(wpnts=make_line())
        self.line.header.frame_id = 'map'
        self.line_pub = self.create_publisher(WpntArray, '/global_waypoints_scaled', 1)
        strategy = self.msg['/behavior_strategy'][1]
        strategy.local_wpnts = make_line()[:32]
        strategy.header.frame_id = 'map'
        strategy.state = 'GB_TRACK'
        self.map_pub = self.create_publisher(OccupancyGrid, '/map',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.grid = OccupancyGrid()
        self.grid.header.frame_id = 'map'
        self.grid.info.width = self.grid.info.height = 200
        self.grid.info.resolution = .1
        self.grid.info.origin.position.x = self.grid.info.origin.position.y = -10.
        self.grid.info.origin.orientation.w = 1.
        self.grid.data = [0]*40000
        self.create_timer(.02, self.publish_samples)
        self.create_timer(.2, lambda: self.line_pub.publish(self.line))

    def publish_samples(self):
        ts = self.get_clock().now().to_msg()
        for topic, (pub, msg) in self.msg.items():
            if topic == '/fixture/joy':
                if not self.send_pad:
                    continue
                msg.axes = [0.]*4
                msg.buttons = [int(j == self.button) for j in range(6)]
            if topic == '/scan':
                if not self.enabled:
                    continue
                msg.ranges[180] = .18 if self.block else 4.
            if topic == '/vesc/sensors/core':
                msg.state.fault_code = int(self.fault)
            if topic == '/behavior_strategy':
                msg.local_wpnts[0].vx_mps = 0. if self.stop_path else 1.2
            if isinstance(msg, Odometry):
                msg.twist.twist.linear.x = self.vx
            if hasattr(msg, 'header'):
                msg.header.stamp = ts
            pub.publish(msg)


def exercise(executor, f, node, params):
    def spin(seconds):
        until = monotonic()+seconds
        while monotonic() < until:
            executor.spin_once(timeout_sec=.003)

    def check(condition, name, seconds=.8):
        until = monotonic()+seconds
        while monotonic() < until:
            executor.spin_once(timeout_sec=.003)
            if condition():
                print('PASS', name)
                return
        raise AssertionError((name, list(f.diag)[-1:], list(f.shadow)[-1:]))

    def ready():
        return f.diag and f.diag[-1]['status'] == 'feasible' and 0 < f.diag[-1]['speed'] <= 1.2

    def stopped(word):
        return (f.diag and f.diag[-1]['status'] == 'stop' and word in f.diag[-1]['reason']
                and f.commands and f.commands[-1].drive.speed == 0.)

    def arm():
        f.button = None
        spin(.08)
        f.button = 5
        check(lambda: f.forwarded and 0 < f.forwarded[-1].drive.speed <= 1.200001, 'RB -> mux')
        f.button = None

    f.map_pub.publish(f.grid)
    f.line_pub.publish(f.line)
    check(ready, 'stationary start and 40-stage solve', 2.)
    assert node.drive.topic_name == '/fixture/high'
    assert not f.forwarded
    print('PASS idle mux rejects unapproved output')
    check(lambda: f.count_publishers('/fixture/erpm') == 1, 'isolated VESC converter', 3.)
    arm()
    check(lambda: f.erpm and f.servo and f.erpm[-1] > 0., 'motor and servo output')
    assert any(np.isclose(f.erpm[-1], params['speed_to_erpm_gain']*m.drive.speed +
                          params['speed_to_erpm_offset']) for m in f.forwarded)
    assert any(np.isclose(f.servo[-1], params['steering_angle_to_servo_gain']*m.drive.steering_angle +
                          params['steering_angle_to_servo_offset']) for m in f.forwarded)
    print('PASS CAR calibration -> eRPM and servo conversion')
    f.vx = .65
    check(lambda: ready() and f.diag[-1]['previous_input_confirmed'] and f.diag[-1]['vx'] > .6,
          'matching mux echo + moving EKF')
    f.brakes.clear()
    f.button = 4
    check(lambda: f.forwarded[-1].drive.speed == 0., 'LB -> zero')
    check(lambda: f.brakes and 0 < f.brakes[-1] <= params['brake_max'], 'zero target -> brake request')
    f.button = None
    f.block = True
    check(lambda: stopped('obstacle'), 'laser veto')
    f.block = False
    check(ready, 'front clear')
    f.stop_path = True
    check(lambda: stopped('stop waypoint'), 'new path stop')
    f.stop_path = False
    check(ready, 'path restored')
    f.fault = True
    check(lambda: stopped('VESC fault'), 'VESC fault')
    f.fault = False
    check(ready, 'VESC recovered')
    arm()
    f.enabled = False
    check(lambda: stopped('scan') and f.forwarded[-1].drive.speed == 0., 'stale scan disarms mux')
    f.enabled = True
    check(ready, 'scan restored')
    spin(.10)
    assert f.forwarded[-1].drive.speed == 0.
    print('PASS no automatic rearm')
    arm()
    f.send_pad = False
    check(lambda: f.forwarded[-1].drive.speed == 0., 'pad dropout')
    f.send_pad = True
    f.button = None
    f.grid.data[100*200+100] = 100
    f.map_pub.publish(f.grid)
    check(lambda: stopped('footprint'), 'occupied map')
    f.grid.data[100*200+100] = 0
    f.map_pub.publish(f.grid)
    check(ready, 'map restored')
    node.job.timeout = .00001
    check(lambda: stopped('timeout'), 'deadline -> zero')
    node.job.timeout = .020
    check(ready, 'deadline recovery, fresh solve')


def main():
    if (os.environ.get('ROS_DOMAIN_ID') != '67' or 'lsh_test_' not in os.environ.get('CYCLONEDDS_URI', '')
            or os.environ.get('JSND_PAPER_MODE') != 'ros-test'):
        raise RuntimeError('use ./lsh paper-ros-test')
    sys.setswitchinterval(.0005)
    cfg = ROOT/'install/stack_master/share/stack_master/config/CAR/vehicle_config.yaml'
    rclpy.init(args=['--ros-args', '-p', 'virtual:=false', '-p', 'vehicle_profile:=jsnd_car',
                      '-r', '/vesc/high_level/ackermann_cmd:=/fixture/high',
                      '-r', '/vesc/ackermann_cmd:=/fixture/mux',
                      '-p', 'simple_mux:in_topic:=/fixture/high',
                      '-p', 'simple_mux:out_topic:=/fixture/mux',
                      '-p', 'simple_mux:joy_topic:=/fixture/joy',
                      '-p', 'simple_mux:hardware_mpcc:=true',
                      '-p', f'simple_mux:mpcc_vehicle_config:={cfg}'])
    executor = SingleThreadedExecutor()
    nodes = []
    # Only the pure message converter runs. All three output topics are private.
    converter = subprocess.Popen([
        str(ROOT/'install/vesc_ackermann/lib/vesc_ackermann/ackermann_to_vesc_node'),
        '--ros-args', '--params-file', str(cfg), '-r', '__ns:=/vesc',
        '-r', 'ackermann_cmd:=/fixture/mux', '-r', 'commands/motor/speed:=/fixture/erpm',
        '-r', 'commands/servo/position:=/fixture/servo', '-r', 'commands/motor/brake:=/fixture/brake'])
    try:
        f = Fixture()
        for node in (f, mux_node(), ActivePaperNode()):
            nodes.append(node)
            executor.add_node(node)
        exercise(executor, f, nodes[-1], yaml.safe_load(cfg.read_text())['vesc/**']['ros__parameters'])
        old = nodes.pop()
        executor.remove_node(old)
        old.pool.shutdown(wait=True)
        old.destroy_node()
        del old
        # Start the installed executable in a separate DDS participant. It
        # receives sensor messages, but never joins the actuator command path.
        shadow = subprocess.Popen([
            str(ROOT/'install/jsnd_mpc/lib/jsnd_mpc/paper_controller'),
            '--ros-args', '-p', 'vehicle_profile:=jsnd_car', '-p', 'virtual:=false',
            '-p', 'sim:=false'], env=dict(os.environ, JSND_PAPER_MODE='shadow'))
        try:
            f.map_pub.publish(f.grid)
            end = monotonic()+12.
            while monotonic() < end and not any(d['status'] == 'feasible' for d in f.shadow):
                if shadow.poll() is not None:
                    raise RuntimeError('installed paper_controller exited early')
                executor.spin_once(timeout_sec=.005)
            assert any(d['status'] == 'feasible' and d['shadow'] for d in f.shadow), list(f.shadow)[-1:]
            assert f.count_publishers('/paper_shadow/vesc/high_level/ackermann_cmd') == 1
            assert not f.count_publishers('/fixture/high')
            assert not f.count_publishers('/vesc/high_level/ackermann_cmd')
            assert not f.count_publishers('/vesc/ackermann_cmd')
            print('PASS installed shadow telemetry, no actuator publisher')
        finally:
            shadow.terminate()
            assert shadow.wait(timeout=5) == 0
    finally:
        converter.terminate()
        converter.wait(timeout=5)
        for node in reversed(nodes):
            if isinstance(node, PaperNode):
                node.pool.shutdown(wait=True)
            node.destroy_node()
        executor.shutdown()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
