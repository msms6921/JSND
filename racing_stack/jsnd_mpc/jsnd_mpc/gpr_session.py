"""Record training and held-out MPCC laps after a one-lap warm-up."""
from datetime import datetime
from functools import partial
from pathlib import Path

from f110_msgs.msg import LapData
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.serialization import serialize_message
from rclpy.time import Time
import rosbag2_py
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import Header

from .safety import stamp
from .train_gpr import main as train_gpr


START = '/lap_analyser/lap_start'
LAP = '/lap_data'
WARMUP_LAPS = 1
TRAIN_END_LAP = 4
TOTAL_LAPS = 7
SNAPSHOTS = {'/mpc/parameters', '/map', '/global_waypoints_scaled'}


class GPRSession(Node):
    def __init__(self):
        super().__init__('mpc_gpr_session')
        sim = self.declare_parameter('sim', False).value
        track = self.declare_parameter('map', '1_2_1').value
        output = self.declare_parameter('output_dir', 'bags/gpr').value
        self.directory = (Path(output).expanduser().resolve() / Path(track).name
                          / datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
        self.writer = None
        self.snapshots = {}
        self.last_start_ns = None
        self.last_lap_ns = 0
        self.laps = 0
        self.complete = False
        self.topics = {
            LAP: 'f110_msgs/msg/LapData',
            '/mpc/parameters': 'std_msgs/msg/String',
            '/mpc/diagnostics': 'std_msgs/msg/String',
            '/vesc/ackermann_cmd': 'ackermann_msgs/msg/AckermannDriveStamped',
            '/car_state/odom': 'nav_msgs/msg/Odometry',
            '/map': 'nav_msgs/msg/OccupancyGrid',
            '/global_waypoints_scaled': 'f110_msgs/msg/WpntArray',
        }
        if sim:
            self.topics['/mpc/sim_state'] = 'sensor_msgs/msg/JointState'
        else:
            self.topics['/vesc/sensors/servo_position_command'] = 'std_msgs/msg/Float64'
        self.create_subscription(Header, START, self.start, 10)
        self.create_subscription(LapData, LAP, self.lap, 10)
        for topic, message_type in self.topics.items():
            if topic == LAP:
                continue
            qos = (QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
                   if topic == '/map' else qos_profile_sensor_data)
            self.create_subscription(get_message(message_type), topic,
                                     partial(self.record, topic), qos, raw=True)
        self.get_logger().info(f'Waiting for the first finish-line crossing. Session: {self.directory}')

    def open_bag(self, name):
        self.directory.mkdir(parents=True, exist_ok=True)
        writer = rosbag2_py.SequentialWriter()
        writer.open(rosbag2_py.StorageOptions(uri=str(self.directory / name), storage_id='mcap'),
                    rosbag2_py.ConverterOptions('', ''))
        self.writer = writer
        for index, (topic, message_type) in enumerate(self.topics.items()):
            writer.create_topic(rosbag2_py.TopicMetadata(index, topic, message_type, 'cdr'))
        now = self.get_clock().now().nanoseconds
        for topic, data in self.snapshots.items():
            writer.write(topic, data, now)

    def close_bag(self):
        if self.writer is not None:
            writer, self.writer = self.writer, None
            writer.close()

    def record(self, topic, data):
        if topic in SNAPSHOTS:
            self.snapshots[topic] = data
        if self.writer is not None:
            self.writer.write(topic, data, self.get_clock().now().nanoseconds)

    def start(self, msg):
        start_ns = Time.from_msg(msg.stamp).nanoseconds
        if self.last_start_ns is not None:
            if start_ns <= self.last_start_ns:
                return
            raise RuntimeError('Lap analyser restarted during the GPR session')
        self.last_start_ns = self.last_lap_ns = start_ns
        self.get_logger().info('Started the warm-up lap')

    def lap(self, msg):
        lap_ns = stamp(msg)
        if lap_ns <= self.last_lap_ns or self.complete:
            return
        if self.last_start_ns is None or msg.lap_count != self.laps + 1:
            raise RuntimeError(f'Expected the next GPR session lap after {self.laps}; '
                               f'received lap {msg.lap_count}')
        self.laps = msg.lap_count
        self.last_lap_ns = lap_ns
        self.record(LAP, serialize_message(msg))
        self.get_logger().info(f'Completed lap {self.laps}/{TOTAL_LAPS}')
        if self.laps == WARMUP_LAPS:
            self.open_bag('train')
            self.get_logger().info(f'Recording training laps {WARMUP_LAPS + 1}–{TRAIN_END_LAP}')
        elif self.laps == TRAIN_END_LAP:
            self.close_bag()
            self.open_bag('validation')
            self.get_logger().info(f'Recording held-out laps {TRAIN_END_LAP + 1}–{TOTAL_LAPS}')
        elif self.laps == TOTAL_LAPS:
            self.close_bag()
            self.complete = True
            self.get_logger().info('Bags closed. Starting offline training. Baseline MPC is still running.')


def main():
    rclpy.init()
    session = GPRSession()
    try:
        while rclpy.ok() and not session.complete:
            rclpy.spin_once(session)
    except (KeyboardInterrupt, ExternalShutdownException):
        return
    except (OSError, RuntimeError) as exc:
        session.get_logger().error(str(exc))
        raise SystemExit(1) from exc
    finally:
        session.close_bag()
        session.destroy_node()
        rclpy.try_shutdown()
    if session.complete:
        train_gpr([str(session.directory / 'train'), str(session.directory / 'validation'),
                   '-o', str(session.directory / 'gpr_model.json')])
