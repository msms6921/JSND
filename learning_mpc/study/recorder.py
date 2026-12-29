"""Passive recorder. No drive nodes or command publishers."""

from dataclasses import asdict
from datetime import datetime
import fcntl
import json
import math
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import time

import yaml
from jsnd_mpc.vehicle import load_vehicle

ROOT = Path(__file__).resolve().parents[2]
DATA = ROOT / 'data'
EKF = '/car_state/odom'
WHEEL = '/vesc/odom'
CORE = '/vesc/sensors/core'
IMU = '/vesc/sensors/imu_corrected'
ECHO = '/vesc/sensors/servo_position_command'
MUX = '/vesc/ackermann_cmd'
MOTOR = '/vesc/commands/motor/speed'
BRAKE = '/vesc/commands/motor/brake'
LAP = '/lap_data'
DIAG = '/mpc/diagnostics'
RES = '/mpc/residual'
SHADOW = '/paper_shadow'
REQUIRED = [EKF, WHEEL, CORE, IMU, ECHO, MUX, MOTOR]
TOPICS = (
    REQUIRED
    + [
        LAP,
        BRAKE,
        '/vesc/commands/servo/position',
        '/pf/pose/odom',
        '/scan',
        '/joy',
        '/diagnostics',
        '/vesc/sensors/imu',
        '/vesc/sensors/imu_vesc',
        '/tf',
        '/tf_static',
        '/car_state/odom_frenet',
        '/behavior_strategy',
        '/local_waypoints',
        '/global_waypoints',
        '/l1_distance',
        '/global_waypoints_scaled',
        '/map',
        '/pitwall/events',
        '/initialpose',
    ]
    + [
        prefix + topic
        for prefix in ('', SHADOW)
        for topic in (
            DIAG,
            RES,
            '/mpc/parameters',
            '/mpc/predicted_path',
            '/mpc/reference_path',
            '/vesc/high_level/ackermann_cmd',
        )
    ]
)


def parameters():
    car = ROOT / 'racing_stack/stack_master/config/CAR/vehicle_config.yaml'
    cfg = ROOT / 'racing_stack/jsnd_mpc/config/controller.yaml'
    vesc = yaml.safe_load(car.read_text())['vesc/**']['ros__parameters']
    return dict(
        vehicle=asdict(load_vehicle('jsnd_car')),
        vesc={k: v for k, v in vesc.items() if k.startswith(('speed_', 'steering_angle_'))},
        controller=yaml.safe_load(cfg.read_text()),
    )


def save(path, obj):
    tmp = path.with_suffix('.tmp')
    tmp.write_text(json.dumps(obj, allow_nan=False, indent=2, ensure_ascii=False) + '\n')
    tmp.replace(path)


def now():
    return datetime.now().astimezone()


def record(args, base=DATA, *, during=None):
    if not re.fullmatch(r'[\w-]{1,48}', args.label):
        raise ValueError('label은 한글, 영문, 숫자, 밑줄, 하이픈 1~48자')
    if args.duration is not None and not (math.isfinite(args.duration) and args.duration > 0):
        raise ValueError('duration은 양수(초)로 지정하세요.')
    raw = base / 'raw'
    raw.mkdir(parents=True, exist_ok=True)
    with (raw / '.record.lock').open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise ValueError('이미 이 작업공간에서 기록 중입니다.') from exc
        if shutil.disk_usage(raw).free < 2 * 1024**3:
            raise ValueError('기록 시작에는 2 GiB 이상 여유 공간이 필요합니다.')
        name = now().strftime('%Y%m%d_%H%M%S_%f_') + args.label
        path = raw / name
        path.mkdir()
        meta = dict(
            start=now().isoformat(),
            label=args.label,
            speed_plan=getattr(args, "speed_plan", None),
            map=args.map,
            notes=args.notes,
            domain=os.environ.get('ROS_DOMAIN_ID'),
            parameters=parameters(),
            git=subprocess.getoutput('git rev-parse HEAD'),
            dirty=bool(subprocess.getoutput('git status --porcelain')),
            topics=TOPICS,
            status='recording',
        )
        if getattr(args, 'run_config', None):
            meta['parameters']['vesc'].update(args.run_config)
        save(path / 'manifest.json', meta)
        print(f'저장 위치 {path}\n기록 종료는 Ctrl+C입니다. 차량 제어와 정지는 별도입니다.', flush=True)
        command = [
            'ros2',
            'bag',
            'record',
            '--disable-keyboard-controls',
            '-s',
            'mcap',
            '-o',
            str(path / 'bag'),
            '--max-cache-size',
            '33554432',
            '--topics',
            *TOPICS,
        ]
        reason = None

        def stop(sig, frame):
            nonlocal reason
            reason = signal.Signals(sig).name

        old = {s: signal.signal(s, stop) for s in (signal.SIGINT, signal.SIGTERM)}
        try:
            proc = subprocess.Popen(command, start_new_session=True)
            start = time.monotonic()
            try:
                if during is not None and not reason:
                    meta['manual'] = during(proc, path, lambda: reason)
                    reason = reason or 'manual_end'
                while proc.poll() is None and not reason:
                    if args.duration and time.monotonic() - start >= args.duration:
                        reason = 'duration'
                    elif shutil.disk_usage(raw).free < 1024**3:
                        reason = 'low_disk'
                    else:
                        time.sleep(0.2)
            finally:
                if proc.poll() is None:
                    proc.send_signal(signal.SIGINT)
                code = proc.wait()
                meta.update(end=now().isoformat(), returncode=code, reason=reason)
        finally:
            for s, handler in old.items():
                signal.signal(s, handler)
        info = path / 'bag/metadata.yaml'
        if info.exists():
            data = yaml.safe_load(info.read_text())['rosbag2_bagfile_information']
            meta['messages'] = data['message_count']
        ok = code == 0 and meta.get('messages', 0) > 0 and reason in ('SIGINT', 'SIGTERM', 'duration', 'manual_end')
        meta.update(status='complete' if ok else 'incomplete')
        save(path / 'manifest.json', meta)
        if not ok:
            raise ValueError(
                f'기록 불완전 (종료 {code}, {reason}, {meta.get("messages", 0)}건). '
                f'토픽 발행과 저장 공간을 확인하세요. 원본 보존 {path}'
            )
        return path
