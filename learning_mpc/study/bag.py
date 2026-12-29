"""ROS bag reader and controller diagnostics, no ROS graph connection."""

from collections import Counter, defaultdict
import json
import math
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from .recorder import BRAKE, CORE, DIAG, ECHO, EKF, IMU, LAP, MOTOR, MUX, RES, SHADOW, TOPICS, WHEEL


def stats(values):
    a = np.asarray(values, dtype=float)
    a = a[np.isfinite(a)]
    if not len(a):
        return {}
    return dict(
        n=len(a),
        mean=float(a.mean()),
        rms=float(np.sqrt(np.mean(a * a))),
        min=float(a.min()),
        p999=float(np.percentile(a, 99.9)),
        max=float(a.max()),
    )


def decode(topic, msg):
    if topic == LAP:
        return (
            msg.lap_count,
            msg.lap_time,
            msg.average_lateral_error_to_global_waypoints,
            msg.max_lateral_error_to_global_waypoints,
        )
    if topic == MUX:
        return msg.drive.speed, msg.drive.steering_angle
    if topic in (WHEEL, EKF):
        v, p = msg.twist.twist, msg.pose.pose
        q = p.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        ok = (
            msg.header.frame_id == ('map' if topic == EKF else 'odom')
            and msg.child_frame_id == 'base_link'
            and 0.99 <= math.hypot(q.x, q.y, q.z, q.w) <= 1.01
        )
        return v.linear.x, v.angular.z, p.position.x, p.position.y, yaw, float(ok)
    if topic == CORE:
        s = msg.state
        return s.speed, s.current_motor, s.voltage_input, s.duty_cycle, s.fault_code, s.avg_iq
    if topic == IMU:
        return (
            msg.angular_velocity.z,
            msg.linear_acceleration.x,
            float(msg.header.frame_id == 'vesc_imu'),
        )
    return (msg.data,)


def read(bag):
    reader = rosbag2_py.SequentialReader()
    if bag.is_dir():
        info = bag / 'metadata.yaml'
        if not info.exists():
            raise ValueError(f'ROS 2 metadata.yaml 없음. 녹화 종료 후 확인하세요. {bag}')
        storage = ''
    else:
        storage = {'.mcap': 'mcap', '.db3': 'sqlite3'}[bag.suffix]
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag), storage_id=storage), rosbag2_py.ConverterOptions('', '')
    )
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    selected = sorted(set(types).intersection(TOPICS))
    if not selected:
        raise ValueError('JSND 차량 토픽이 없습니다.')
    reader.set_filter(rosbag2_py.StorageFilter(topics=selected))
    numeric = (LAP, EKF, WHEEL, IMU, CORE, MUX, MOTOR, BRAKE, ECHO)
    diagnostics = (DIAG, RES, SHADOW + DIAG, SHADOW + RES)
    schema = {}
    for topic in selected:
        if topic in numeric + diagnostics:
            schema[topic] = get_message(types[topic])
    times, rows, messages = defaultdict(list), defaultdict(list), defaultdict(list)
    invalid, stale, backwards = Counter(), Counter(), Counter()
    last = {}
    while reader.has_next():
        topic, raw, ns = reader.read_next()[:3]
        times[topic].append(ns)
        if topic not in schema:
            continue
        try:
            msg = deserialize_message(raw, schema[topic])
            if topic in diagnostics:
                d = json.loads(msg.data)
                if not isinstance(d, dict):
                    raise ValueError('expected JSON object')
                messages[topic].append(d)
                continue
            stamp = ns
            if hasattr(msg, 'header'):
                s = msg.header.stamp
                stamp = s.sec * 10**9 + s.nanosec
                if not stamp or not -(10**7) <= ns - stamp <= 10**8:
                    stale[topic] += 1
                if stamp <= last.get(topic, -1):
                    backwards[topic] += 1
                last[topic] = stamp
            value = decode(topic, msg)
            if not np.isfinite(value).all():
                invalid[topic] += 1
            rows[topic].append((ns, stamp, *value))
        except (ValueError, RuntimeError, TypeError, AttributeError):
            invalid[topic] += 1
    if not times:
        raise ValueError('주행 메시지가 없습니다.')
    zero = min(min(ns) for ns in times.values())
    end = max(max(ns) for ns in times.values())
    rates = {}
    for topic, timestamps in times.items():
        dt = np.diff(timestamps) * 1e-9
        rates[topic] = dict(
            n=len(timestamps),
            hz=1 / float(dt.mean()) if dt.size and dt.mean() > 0 else None,
            gap_ms=float(dt.max() * 1000) if dt.size else None,
            invalid=invalid[topic],
            bad_stamp=stale[topic],
            nonincreasing=backwards[topic],
        )
    laps = [
        dict(lap=n, duration_s=dt, mean_lateral_m=avg, max_lateral_m=peak)
        for _, _, n, dt, avg, peak in rows[LAP]
        if dt > 0 and np.isfinite([dt, avg, peak]).all()
    ]
    return rows, messages, dict(start_ns=zero, duration_s=(end - zero) * 1e-9, topics=rates, laps=laps)


def controller(messages, mux, prefix, timeout):
    ds = messages[prefix + DIAG]

    def num(d, k):
        v = d.get(k)
        return v if type(v) in (int, float) and math.isfinite(v) else np.nan

    timing = {
        k: stats([num(d, k) for d in ds])
        for k in (
            'cycle_ms',
            'solver_ms',
            'lateral_m',
            'heading_rad',
            'speed_error_mps',
            'boundary_margin_m',
            'predicted_margin_m',
            'objective',
            'progress_rate_mps',
        )
    }
    confirmed = set()
    if not prefix:
        commands = {
            stamp: (v, angle)
            for ns, stamp, v, angle in mux
            if stamp > 0 and -(10**7) <= ns - stamp <= 10**8
        }
        for d in ds:
            stamp = num(d, 'stamp_ns')
            if stamp in commands and np.allclose(
                commands[stamp], (num(d, 'speed'), num(d, 'steer')), rtol=0, atol=1e-5
            ):
                confirmed.add(stamp)
    residuals = []
    for row in messages[prefix + RES]:
        err = row.get('velocity_residual')
        if (
            isinstance(err, list)
            and len(err) == 3
            and all(type(v) in (float, int) and math.isfinite(v) for v in err)
        ):
            residuals.append([num(row, 'command_ns'), int(num(row, 'command_ns') in confirmed), *err])
    matched = [r for r in residuals if r[1]]
    return dict(
        samples=len(ds),
        status=Counter(str(d.get('status')) for d in ds),
        reasons=Counter(str(d['reason']) for d in ds if d.get('reason')),
        metrics=timing,
        timeout_ms=timeout,
        over_budget=sum(num(d, 'cycle_ms') > timeout for d in ds),
        negative_margin=sum(num(d, 'boundary_margin_m') < 0 for d in ds),
        residuals=len(residuals),
        mux_matched=len(matched),
        matched_rmse=[stats([r[k] for r in matched]).get('rms') for k in (2, 3, 4)],
    ), residuals
