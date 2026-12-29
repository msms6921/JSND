"""Jazzy interface for the JSND 1:10 car. Shadow is the standalone default."""
import os
import signal
import sys
from threading import Event

import rclpy
from rclpy.signals import SignalHandlerOptions
from pathlib import Path
import json

import future_fstrings
import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory

future_fstrings.register()
from jsnd_mpc.node import ControllerNode
from .car_control import PaperControl


class PaperNode(ControllerNode):
    control_class = PaperControl
    controller_name = 'L4acados JSND'
    shadow = True

    def __init__(self):
        self.stopping = Event()
        super().__init__()
        if self.sim or self.p.profile != 'jsnd_car':
            raise ValueError('CAR state required')
        self.scan = None
        config = Path(get_package_share_directory('stack_master'))/'config/CAR/static_transforms.yaml'
        tf = yaml.safe_load(config.read_text())['/**']['ros__parameters']['base_link_to_laser']
        if (tf['parent'] != 'base_link' or tf['child'] != 'laser' or any(tf['rpy'])
                or not np.isfinite(tf['xyz']).all()):
            raise ValueError('expected an axis-aligned CAR laser')
        self.laser_x, self.laser_y = tf['xyz'][:2]
        meta = json.loads(self.metadata)
        meta.update(fallback='stop', gp_mode='prior', training_rows=0, drive='Ackermann speed',
                    permitted_states=['GB_TRACK', 'START'])
        self.metadata = json.dumps(meta, allow_nan=False)
        if self.shadow and self.drive.topic_name != '/paper_shadow/vesc/high_level/ackermann_cmd':
            raise ValueError('shadow publisher remapped')
        self.get_logger().info('L4acados output: ' + self.drive.topic_name)

    def command(self, speed=0., steer=0.):
        if self.stopping.is_set():
            return super().command()
        return super().command(speed, steer)

    def sample(self, channel, msg):
        if channel == 'scan':
            self.scan = msg
        super().sample(channel, msg)

    def recover(self, reason, timed_out=True):
        # Never continue a previous plan or mix native and paper control.
        self.served = True
        self.stop(reason)

    def check(self, t, strategy):
        frenet = super().check(t, strategy)
        if strategy.state not in ('GB_TRACK', 'START'):
            raise ValueError('unsupported paper mode ' + strategy.state)
        return frenet

    def check_obstacles(self, states, intervals, recovering, replay=True):
        # Extra near-field veto for this backend only. It is not a certified
        # brake monitor. Convert laser points to rear-axle base_link first.
        scan = self.scan
        if scan is None:
            raise ValueError('missing laser scan')
        ranges = np.asarray(scan.ranges)
        angles = scan.angle_min + np.arange(len(ranges))*scan.angle_increment
        valid = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
        forward = abs(angles) <= .35
        if not forward.any() or valid[forward].mean() < .8:
            raise ValueError('insufficient forward scan coverage')
        x = ranges[valid]*np.cos(angles[valid]) + self.laser_x
        y = ranges[valid]*np.sin(angles[valid]) + self.laser_y
        v = max(self.c['car_launch_speed'], self.pair.latest[1][3], states[0, 3])
        front = self.p.lr + self.p.length/2 + self.c['margin']
        lookahead = front + v*(self.c['odom_age']+self.c['static_reaction_s']) + v*v/(2*self.c['braking'])
        if ((x >= 0) & (x <= lookahead) & (abs(y) <= self.p.width/2+self.c['margin'])).any():
            raise ValueError('obstacle in forward laser corridor')


class ActivePaperNode(PaperNode):
    shadow = False


def run():
    mode = os.environ.get('JSND_PAPER_MODE', 'shadow')
    if mode not in ('active', 'shadow'):
        raise RuntimeError('Unknown paper output mode')
    sys.setswitchinterval(.0005)
    # Leave DDS valid until the last zero command and worker shutdown.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = ActivePaperNode() if mode == 'active' else PaperNode()
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, lambda *_: node.stopping.set())
        while node.context.ok() and not node.stopping.is_set():
            rclpy.spin_once(node, timeout_sec=.02)
    finally:
        if node is not None:
            node.stopping.set()
            if node.context.ok():
                node.command()
            node.pool.shutdown(wait=True, cancel_futures=True)
            node.destroy_node()
        rclpy.try_shutdown()
