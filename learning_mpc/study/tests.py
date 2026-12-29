"""Deterministic bag regression and isolated rosbag2 CLI smoke test."""

from argparse import Namespace
import json
import math
import os
import signal
from pathlib import Path
import tempfile
import threading

import shutil
import rclpy
from rclpy.serialization import serialize_message
import rosbag2_py as rosbag
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from f110_msgs.msg import LapData
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64, String
from vesc_msgs.msg import VescStateStamped

from .__main__ import process, resolve
from .align import align
from .bag import read
from .fit import identify, split
from .steps import Preview, LEVELS, review
from .recorder import (
    ROOT,
    MUX,
    CORE,
    IMU,
    EKF,
    LAP,
    WHEEL,
    MOTOR,
    ECHO,
    BRAKE,
    DIAG,
    RES,
    SHADOW,
    parameters,
    record,
    save,
)


def fixture(base, name, start, storage='mcap'):
    path = base / 'raw' / name
    path.mkdir(parents=True, exist_ok=True)
    save(
        path / 'manifest.json',
        dict(
            label=name,
            status='complete',
            parameters=parameters(),
            notes='합성 시험 데이터 · 실제 주행 기록 아님',
            map='Synthetic',
        ),
    )
    writer = rosbag.SequentialWriter()
    writer.open(
        rosbag.StorageOptions(uri=str(path / 'bag'), storage_id=storage),
        rosbag.ConverterOptions('', ''),
    )
    messages = {
        LAP: LapData(),
        EKF: Odometry(),
        WHEEL: Odometry(),
        IMU: Imu(),
        CORE: VescStateStamped(),
        ECHO: Float64(),
        MUX: AckermannDriveStamped(),
        MOTOR: Float64(),
        BRAKE: Float64(),
        DIAG: String(),
        RES: String(),
        SHADOW + DIAG: String(),
        SHADOW + RES: String(),
    }
    for i, (topic, msg) in enumerate(messages.items()):
        typ = type(msg).__module__.split('.')[0] + '/msg/' + type(msg).__name__
        writer.create_topic(
            rosbag.TopicMetadata(id=i + 1, name=topic, type=typ, serialization_format='cdr')
        )
    v, r, x, y, yaw = 0.6, 0.0, 0.0, 0.0, 0.0
    commands = [0.6, 0.6]
    for i in range(960):
        ns = start + round(i * 1e9 / 30)
        t = i / 30
        target = [0.6, 1.15, 0.8, 1.05][(i // 30) % 4] if i < 915 else 0.0
        angle = 0.1 * math.sin(t * 1.5)
        commands.append(target)
        for topic, msg in messages.items():
            if hasattr(msg, 'header'):
                msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, 10**9)
            if topic == LAP:
                if i != 600:
                    continue
                msg.lap_count, msg.lap_time = 1, 20.0
            elif topic in (EKF, WHEEL):
                msg.header.frame_id = 'map' if topic == EKF else 'odom'
                msg.child_frame_id = 'base_link'
                msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
                msg.pose.pose.orientation.w = math.cos(yaw / 2)
                msg.pose.pose.orientation.z = math.sin(yaw / 2)
                msg.twist.twist.linear.x, msg.twist.twist.angular.z = v, r
            elif topic == CORE:
                msg.state.speed, msg.state.voltage_input = 4614.0 * v, 11.5
                msg.state.current_motor = 3.0 * target
                msg.state.fault_code = int(i == 360)
            elif topic == MUX:
                msg.drive.speed, msg.drive.steering_angle = target, angle
            elif topic == MOTOR:
                if not target:
                    continue
                msg.data = 4614.0 * target
            elif topic == BRAKE:
                if target:
                    continue
                msg.data = 9.0
            elif topic == ECHO:
                msg.data = 0.487 - 0.99 * angle
            elif topic == IMU:
                if 480 <= i < 495:
                    continue
                msg.header.frame_id = 'vesc_imu'
                msg.angular_velocity.z = r
            elif topic.endswith(DIAG):
                msg.data = json.dumps(
                    dict(
                        status='feasible',
                        stamp_ns=ns,
                        speed=target,
                        steer=angle,
                        cycle_ms=21.0 if i == 10 else 4.0,
                        lateral_m=0.01,
                    )
                )
                if i == 23:
                    msg.data = 'bad-json'
            elif topic.endswith(RES):
                msg.data = json.dumps(dict(command_ns=ns, velocity_residual=[0.01, 0.01, 0.02]))
            writer.write(topic, serialize_message(msg), ns)
        v += 0.18 * (commands[-3] - v)
        r += 0.16 * (v * math.tan(angle) / 0.324 - r)
        x += v * math.cos(yaw) / 30
        y += v * math.sin(yaw) / 30
        yaw += r / 30
    writer.close()
    return path


def smoke(base):
    assert os.environ['ROS_DOMAIN_ID'] == '68' and 'data_test_' in os.environ['CYCLONEDDS_URI']
    rclpy.init()
    node = rclpy.create_node('jsnd_offline_recorder_test')
    # No vehicle command publisher, even in the isolated domain.
    pub = node.create_publisher(Imu, IMU, 10)
    done = threading.Event()

    def send():
        msg = Imu()
        msg.header.frame_id = 'vesc_imu'
        while not done.wait(0.02):
            msg.header.stamp = node.get_clock().now().to_msg()
            pub.publish(msg)

    worker = threading.Thread(target=send)
    worker.start()
    try:
        path = record(Namespace(label='isolated', duration=3.0, map='', notes='synthetic'), base)
        assert json.loads((path / 'manifest.json').read_text())['reason'] == 'duration'
        interrupt = threading.Timer(2.5, os.kill, args=(os.getpid(), signal.SIGINT))
        interrupt.start()
        try:
            stopped = record(Namespace(label='ctrl_c', duration=8.0, map='', notes='synthetic'), base)
        finally:
            interrupt.cancel()
            interrupt.join()
        assert json.loads((stopped / 'manifest.json').read_text())['reason'] == 'SIGINT'
        assert read(stopped / 'bag')[2]['topics'][IMU]['n'] > 5
        print('PASS duration and Ctrl+C both finalized readable MCAP')
    finally:
        done.set()
        worker.join()
        node.destroy_node()
        rclpy.shutdown()
    s = process('analyze', path, base=base)
    assert s['topics'][IMU]['n'] > 5 and s['usable'] == 0 and MUX in s['missing']
    try:
        process('train', path, base=base)
    except ValueError as exc:
        assert '150' in str(exc)
    else:
        raise AssertionError('Missing data accepted')
    print('PASS isolated record, missing topics and refusal to train')


def test_speed_stages(work):
    import numpy as np
    pad = Preview()

    def step(lt=-1, steer=0, up=0, cancel=False):
        return pad.update(lt, steer, up, cancel)

    assert step(1) == (1, 0)  # Held at startup.
    for level, target in enumerate(LEVELS, 1):
        step()
        if level > 1:
            assert step(up=1) == step(up=1) == (level, 0)
            step()
        assert step(1) == (level, target)
        assert step(1, .7, -1) == (level, target)
        assert step(.25) == step(1) == (level, 0)
    step()
    assert step(up=-1) == (2, 0)
    step()
    assert step(1) == (2, 1.5)
    assert step(1, cancel=True) == step(1) == (2, 0)
    step()
    assert step(1, math.nan) == step(1) == (2, 0)
    u = np.repeat(LEVELS, 120)
    d = dict(time_s=np.arange(len(u))/30, use=np.ones(len(u)), target_mps=u,
             motor_mps=u.copy(), wheel_mps=u-.05)
    d['motor_mps'][:120] = .8   # A capped output cannot count as 1 m/s.
    rows = {CORE: [(6_000_000_000, 0, 0, 55)], BRAKE: [],
            MUX: [(ns, 0, v) for ns, v in [(9_980_000_000, 2), (10_000_000_000, 0),
                                          (10_020_000_000, 2)]]}
    r = review(rows, d, dict(start_ns=0), work)
    assert r['single_frame_zero_commands'] == r['raw_abs_current_ge_50A_samples'] == 1
    assert [x['samples'] for x in r['levels']] == [0, 89, 89]
    assert abs(r['levels'][2]['wheel_rmse_mps'] - .05) < 1e-6
    print('PASS virtual levels, release, cancel, physical cap mismatch, raw event exclusion')


def run():
    base = ROOT / 'build/study/demo'
    base.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=base) as tmp:
        work = Path(tmp)
        test_speed_stages(work)
        smoke(work)
        path = fixture(work, 'synthetic', 1700000000000000000)
        bag, meta, out = resolve(None, work)
        rows, _, s = read(bag)
        data = align(rows, s, meta['parameters'])
        assert not data['use'][360] and not data['use'][489] and not data['use'][918:].any()
        assert s['fault_messages'] == 1 and s['stops']
        train, test = split(data)
        assert test.min() - train.max() > 30
        before = identify(data, train)
        data['vx'][test] += 10.0
        assert identify(data, train) == before
        assert before['delay_ticks'] == 2 and abs(before['gain'] - 0.18) < 0.001
        assert s['laps'][0]['duration_s'] == 20.0
        print('PASS fault, sensor gap, brake, chronological split, delayed speed loop')
        s = process('train', path, base=work)
        assert s['controller']['mux_matched'] == 959 and s['shadow']['mux_matched'] == 0
        assert s['controller']['over_budget'] == 1 and s['topics'][DIAG]['invalid'] == 1
        assert s['gp']['points'] == 400 and s['gp']['split'] == 'holdout'
        assert (out / 'report.html').stat().st_size > 20000
        same = process('evaluate', path, base=work)
        assert s['gp'] == same['gp']
        assert (out / 'training.csv').read_text().count('\n') == 401
        assert (
            max(int(row.split(',')[0]) for row in (out / 'training.csv').read_text().splitlines()[1:])
            < int((out / 'evaluation.csv').read_text().splitlines()[1].split(',')[0]) - 10**9
        )
        other = fixture(work, 'second', 1700001000000000000, 'sqlite3')
        external = process('evaluate', other, out / 'gp.npz', work)
        assert external['gp']['split'] == 'independent'
        assert external['gp']['test_n'] == external['usable']
        info = json.loads((other / 'manifest.json').read_text())
        info['speed_plan'] = dict(role='validation', level=2, target_mps=1.5)
        save(other / 'manifest.json', info)
        assert process('step-report', other, base=work)['plan'] == info['speed_plan']
        try:
            process('train', other, base=work)
        except ValueError as exc:
            assert '검증용' in str(exc)
        else:
            raise AssertionError('validation data entered training')
        # Keep a self-contained demo under build only, outside the default recording search.
        shutil.copytree(path, base / 'synthetic', dirs_exist_ok=True)
        for f in out.iterdir():
            if f.is_file():
                shutil.copy2(f, base / f.name)
        same['bag'] = str(base / 'synthetic/bag')
        same['gp']['model'] = str(base / 'gp.npz')
        save(base / 'summary.json', same)
        print(
            'PASS MCAP, SQLite, controller and shadow separation, GP reload and independent evaluation'
        )
        print('합성 데이터 보고서', base / 'report.html')


if __name__ == '__main__':
    run()
