from dataclasses import asdict
import json
from math import cos, sin
from types import SimpleNamespace

from ackermann_msgs.msg import AckermannDriveStamped
from f110_msgs.msg import LapData
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.serialization import deserialize_message, serialize_message
from rclpy.time import Time
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Header, String

from jsnd_mpc.control import Control
from jsnd_mpc.gpr import ResidualGP
from jsnd_mpc.gpr_session import GPRSession
from jsnd_mpc.safety import stamp
from jsnd_mpc.train_gpr import main as train_gpr
from jsnd_mpc.vehicle import load_vehicle


@pytest.mark.parametrize('sim', [True, False])
def test_gpr_session_splits_laps_and_trains_from_both_bags(sim, monkeypatch, tmp_path):
    rclpy.init(args=['--ros-args', '-p', f'output_dir:={tmp_path}', '-p', f'sim:={str(sim).lower()}'],
               domain_id=137)
    session = GPRSession()
    t = 10_000_000_000
    monkeypatch.setattr(session, 'get_clock', lambda: SimpleNamespace(now=lambda: Time(nanoseconds=t)))
    vehicle = load_vehicle('sim' if sim else 'jsnd_car')
    control = Control(vehicle, hardware=not sim)

    def record(topic, msg):
        session.record(topic, serialize_message(msg))

    try:
        metadata = dict(vehicle=asdict(vehicle), config=control.cfg, gym_ground_truth=sim)
        publisher = session.create_publisher(String, '/mpc/parameters', 10)
        for _ in range(100):
            publisher.publish(String(data=json.dumps(metadata)))
            rclpy.spin_once(session, timeout_sec=.01)
            if '/mpc/parameters' in session.snapshots:
                break
        assert '/mpc/parameters' in session.snapshots
        assert not session.directory.exists()
        session.start(Header(stamp=Time(nanoseconds=t).to_msg()))
        for lap in range(1, 8):
            for tick in range(200):
                t += 5_000_000
                elapsed = (t - 10_000_000_000) * 1e-9
                header = Header(stamp=Time(nanoseconds=t).to_msg())
                vx, vy, yaw_rate = 2. + .2*sin(elapsed), .08*sin(3*elapsed), .1*cos(2*elapsed)
                delta = .05*cos(elapsed)
                odom = Odometry(header=header)
                odom.pose.pose.position.x = 2. * elapsed
                odom.pose.pose.orientation.w = 1.
                odom.twist.twist.linear.x = vx
                odom.twist.twist.linear.y = vy - vehicle.lr*yaw_rate
                odom.twist.twist.angular.z = yaw_rate
                record('/car_state/odom', odom)
                if sim:
                    record('/mpc/sim_state', JointState(header=header, name=['vx', 'vy', 'r', 'delta'],
                                                       position=[vx, vy, yaw_rate, delta]))
                else:
                    servo = control.cfg['steering_angle_to_servo_offset'] + delta * control.cfg[
                        'steering_angle_to_servo_gain']
                    record('/vesc/sensors/servo_position_command', Float64(data=servo))
                if tick % 5 == 0:
                    key = t - 1_000_000
                    command = AckermannDriveStamped(header=Header(stamp=Time(nanoseconds=key).to_msg()))
                    command.drive.speed = 2.
                    record('/vesc/ackermann_cmd', command)
                    info = dict(stamp_ns=key, status='feasible', state='GB_TRACK', speed=2., steer=0.,
                                u=[sin(4*elapsed), .1*cos(elapsed)])
                    record('/mpc/diagnostics', String(data=json.dumps(info)))
            if lap == 1:
                assert session.writer is None and not session.directory.exists()
            assert not session.complete
            session.lap(LapData(header=Header(stamp=Time(nanoseconds=t).to_msg()), lap_count=lap))
        assert session.complete and session.writer is None
    finally:
        session.close_bag()
        session.destroy_node()
        rclpy.try_shutdown()

    for name, expected_laps in [('train', [2, 3, 4]), ('validation', [5, 6, 7])]:
        reader = SequentialReader()
        reader.open(StorageOptions(uri=str(session.directory / name), storage_id='mcap'), ConverterOptions('', ''))
        laps = []
        commands = []
        while reader.has_next():
            topic, raw, _ = reader.read_next()
            if topic == '/lap_data':
                laps.append(deserialize_message(raw, LapData).lap_count)
            elif topic == '/vesc/ackermann_cmd':
                commands.append(stamp(deserialize_message(raw, AckermannDriveStamped)))
        assert laps == expected_laps
        assert len(commands) == 120
        assert (9 + expected_laps[0]) * 10**9 <= min(commands)
        assert max(commands) < (10 + expected_laps[-1]) * 10**9

    model = session.directory / 'gpr_model.json'
    train_gpr([str(session.directory / 'train'), str(session.directory / 'validation'), '-o', str(model)])
    Control(vehicle, hardware=not sim, gpr=ResidualGP.load(model))
