"""Estimate effective servo-command to yaw-response delay from a ROS bag."""
import argparse
import json
from pathlib import Path

import numpy as np
import yaml


SERVO = '/vesc/sensors/servo_position_command'
IMU = '/vesc/sensors/imu_corrected'
WHEEL = '/vesc/odom'
CAR = Path(__file__).resolve().parents[2] / 'stack_master/config/CAR/vehicle_config.yaml'


def load_samples(bag):
    from rclpy.serialization import deserialize_message
    from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
    from rosidl_runtime_py.utilities import get_message

    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(bag)), ConverterOptions('', ''))
    fields = {SERVO: lambda m: m.data, IMU: lambda m: m.angular_velocity.z,
              WHEEL: lambda m: m.twist.twist.linear.x}
    kinds = {m.name: get_message(m.type) for m in reader.get_all_topics_and_types()
             if m.name in fields}
    if set(kinds) != set(fields):
        raise ValueError('missing topics: ' + ', '.join(sorted(set(fields) - set(kinds))))
    reader.set_filter(StorageFilter(topics=list(fields)))
    rows = {topic: {} for topic in fields}
    while reader.has_next():
        topic, payload, receipt = reader.read_next()
        msg = deserialize_message(payload, kinds[topic])
        stamp = receipt
        if topic != SERVO:
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        value = fields[topic](msg)
        if stamp > 0 and np.isfinite(value):
            rows[topic][stamp] = value
    if any(len(samples) < 2 for samples in rows.values()):
        raise ValueError('insufficient servo, corrected gyro or wheel samples')
    origin = min(min(samples) for samples in rows.values())
    return {topic: np.array([((stamp-origin)*1e-9, value)
                            for stamp, value in sorted(samples.items())])
            for topic, samples in rows.items()}


def estimate(samples, gain, offset, wheelbase):
    st, command = samples[SERVO].T
    wt, speed = samples[WHEEL].T
    t, yaw_rate = samples[IMU].T
    lags = np.arange(0, .301, .005)
    # Compare the same samples at every lag. Never extrapolate across a stream gap.
    servo_time = t[:, None]-lags
    servo_index = np.searchsorted(st, servo_time)
    wheel_index = np.searchsorted(wt, t)
    wi = np.clip(wheel_index, 1, len(wt)-1)
    si = np.clip(servo_index, 1, len(st)-1)
    speed_at = np.interp(t, wt, speed)
    valid = ((servo_index == si).all(axis=1) &
             ((st[si]-st[si-1]) < .12).all(axis=1) &
             (wheel_index == wi) & (wt[wi]-wt[wi-1] < .12) &
             (speed_at >= .4) & (speed_at <= 1.5))
    if valid.sum() < 100:
        raise ValueError('insufficient synchronized forward-driving samples')
    t, yaw_rate, speed_at = t[valid], yaw_rate[valid], speed_at[valid]
    angles = (np.interp(servo_time[valid], st, command)-offset)/gain
    model = speed_at[:, None]*np.tan(angles)/wheelbase

    def score(x, y):
        x = x-x.mean(axis=0)
        y = y-y.mean()
        norms = np.linalg.norm(x, axis=0)*np.linalg.norm(y)
        return np.divide(y @ x, norms, out=np.zeros_like(norms), where=norms > 1e-10)

    scores = score(model, yaw_rate)
    best = int(scores.argmax())
    parts = [int(score(model[i], yaw_rate[i]).argmax())
             for i in np.array_split(np.arange(len(t)), 2)]
    reasons = []
    if np.std(angles[:, best]) < .045 or np.std(yaw_rate) < .10:
        reasons.append('insufficient steering variation')
    if not (angles[:, best].min() < -.05 and angles[:, best].max() > .05):
        reasons.append('missing left or right turns')
    if scores[best] < .7:
        reasons.append('low command-to-yaw agreement')
    if abs(lags[parts[0]]-lags[parts[1]]) > .035:
        reasons.append('delay differs between halves')
    if best in (0, len(lags)-1):
        reasons.append('estimate at the lag search boundary')
    close = lags[scores >= scores[best]-.0025]
    return dict(effective_delay_ms=round(1000*lags[best], 1),
                half_delay_ms=[round(1000*lags[k], 1) for k in parts],
                near_optimal_range_ms=[round(1000*close[0], 1), round(1000*close[-1], 1)],
                correlation=round(float(scores[best]), 3),
                imu_samples=len(t), interval_s=round(t[-1]-t[0], 2),
                qualified=not reasons, caveats=reasons)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path, help='rosbag2 directory or MCAP file')
    parser.add_argument('--vehicle-config', type=Path, default=CAR)
    args = parser.parse_args()
    params = yaml.safe_load(args.vehicle_config.read_text())
    vesc = params['vesc/**']['ros__parameters']
    wheelbase = params['/**']['ros__parameters']['wheelbase']
    try:
        report = estimate(load_samples(args.bag), vesc['steering_angle_to_servo_gain'],
                          vesc['steering_angle_to_servo_offset'], wheelbase)
    except ValueError as exc:
        parser.exit(2, str(exc)+'\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
