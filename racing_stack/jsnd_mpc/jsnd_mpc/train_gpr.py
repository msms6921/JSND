"""Train an MPCC velocity-residual GP from recorded, mux-confirmed drive commands."""
import argparse
from bisect import bisect_left, bisect_right
import json
from math import atan2, cos, sin
from pathlib import Path

import numpy as np
import yaml

from .gpr import CAR_SERVO_KEYS, CORRECTION_GAIN, MAX_POINTS, default_model_path, features, fit, signature
from .model import step
from .reference import wrap
from .safety import stamp
from .vehicle import Vehicle


def interpolate(times, states, t):
    i = int(np.searchsorted(times, t))
    if i < len(times) and times[i] == t:
        return states[i].copy()
    if not 0 < i < len(times) or not 0 < times[i] - times[i-1] <= 40_000_000:
        return None
    left, right = states[i-1], states[i]
    diff = right - left
    diff[2] = wrap(diff[2])
    if np.linalg.norm(diff[:2]) > .4 or abs(diff[2]) > .6:
        return None
    return left + diff * ((t - times[i-1]) / (times[i] - times[i-1]))


def transitions(metadata, diagnostics, commands, times, states):
    """Yield sample time, features, residual rate, and observation interval."""
    vehicle = Vehicle(**metadata['vehicle'])
    settings = signature(vehicle, metadata['config'], not metadata['gym_ground_truth'])
    observed_at = np.asarray(times, dtype=np.int64)
    forwarded_at = [item[0] for item in commands]
    # CAR plans from a state projected past the steering delay. Gym starts
    # from the measured state: speed acts immediately and steering is buffered.
    delay_ns = round(settings['steer_delay'] * 1e9) if settings['platform'] == 'car' else 0
    period_ns = round(settings['dt'] * 1e9)
    for i, (t, key, speed, steer) in enumerate(commands[:-1]):
        row = diagnostics.get(key)
        if (not row or row.get('status') != 'feasible' or row.get('violation')
                or row.get('recovering') or row.get('at_edge')
                or row.get('state') not in ('GB_TRACK', 'OVERTAKE') or speed <= 0
                or abs(row['speed'] - speed) > 1e-5 or abs(row['steer'] - steer) > 1e-5
                or not 0 <= t - key <= 100_000_000):
            continue
        # Coalesce repeated mux deliveries of one controller command.
        if i and commands[i-1][1:] == commands[i][1:]:
            continue
        end = bisect_right(forwarded_at, t + period_ns)
        for j in range(i+1, end):
            if commands[j][1:] != commands[i][1:]:
                end = j
                break
        end = min(end, len(commands)-1)
        held = min(period_ns, forwarded_at[end] - t)
        if held < .6 * period_ns:
            continue
        start = interpolate(observed_at, states, t + delay_ns)
        finish = interpolate(observed_at, states, t + delay_ns + held)
        if (start is None or finish is None or start[3] < vehicle.high or finish[3] < vehicle.high
                or np.linalg.norm(finish[:2] - start[:2]) > .4
                or abs(wrap(finish[2] - start[2])) > .6):
            continue
        if settings['platform'] == 'car':
            # The odometry stores a command echo. Use the preceding echo as
            # the steering state when the matched command starts taking effect.
            previous = bisect_left(observed_at, t) - 1
            if previous < 0 or t - observed_at[previous] > 40_000_000:
                continue
            start[6] = states[previous, 6]
        u = np.asarray(row['u'], dtype=float)
        if u.shape != (2,) or not np.isfinite(u).all():
            continue
        dt = held * 1e-9
        nominal = step(start, u, dt, vehicle, settings['max_step'])
        yield t, features(start, u, settings['dt']), (finish[3:6] - nominal[3:6]) / dt, dt


def bag_data(path, log, car_config):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    storage = 'mcap' if path.suffix == '.mcap' else ''
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=storage),
                rosbag2_py.ConverterOptions('', ''))
    required = {'/mpc/diagnostics', '/vesc/ackermann_cmd', '/car_state/odom'}
    allowed = required | {'/mpc/parameters', '/mpc/sim_state', '/vesc/sensors/servo_position_command'}
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types() if t.name in allowed}
    if missing := required - types.keys():
        raise ValueError(f'{path}: missing topics {", ".join(sorted(missing))}')
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
    metadata = None
    if log:
        with log.open(encoding='utf-8') as stream:
            row = next((line for line in stream if '"controller": "MPCC"' in line), None)
        if row is None:
            raise ValueError(f'{log}: MPC startup data missing')
        metadata = json.loads(row[row.index('{'):])
    diagnostics, odom, gym = {}, {}, {}
    commands, servo = [], []
    while reader.has_next():
        topic, raw, t = reader.read_next()
        msg = deserialize_message(raw, types[topic])
        if topic == '/mpc/parameters':
            row = json.loads(msg.data)
            if metadata is not None and signature(metadata['vehicle'], metadata['config'],
                                                  not metadata['gym_ground_truth']) != signature(
                        row['vehicle'], row['config'], not row['gym_ground_truth']):
                raise ValueError(f'{path}: multiple nominal vehicle signatures')
            metadata = row
        elif topic == '/mpc/diagnostics':
            row = json.loads(msg.data)
            if 'stamp_ns' in row:
                diagnostics[row['stamp_ns']] = row
        elif topic == '/vesc/ackermann_cmd':
            commands.append((t, stamp(msg), msg.drive.speed, msg.drive.steering_angle))
        elif topic == '/car_state/odom':
            pose = msg.pose.pose
            twist = msg.twist.twist
            q = pose.orientation
            yaw = atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
            odom[stamp(msg)] = (pose.position.x, pose.position.y, yaw, twist.linear.x,
                                twist.linear.y, twist.angular.z)
        elif topic == '/mpc/sim_state' and list(msg.name) == ['vx', 'vy', 'r', 'delta']:
            gym[stamp(msg)] = list(msg.position)
        elif topic == '/vesc/sensors/servo_position_command' and 0. <= msg.data <= 1.:
            servo.append((t, msg.data))
    if metadata is None:
        raise ValueError(f'{path}: record /mpc/parameters or supply --startup-log')
    sim = metadata['gym_ground_truth']
    if (sim and not gym) or (not sim and not servo):
        raise ValueError(f'{path}: missing Gym state or CAR servo observations')
    if not sim:
        config = metadata['config']
        if not all(key in config for key in CAR_SERVO_KEYS):
            params = yaml.safe_load(car_config.read_text())['vesc/**']['ros__parameters']
            config.update({key: params[key] for key in CAR_SERVO_KEYS})
        gain, offset = (config[key] for key in CAR_SERVO_KEYS)
        if not np.isfinite([gain, offset]).all() or abs(gain) < 1e-6:
            raise ValueError(f'{path}: invalid CAR servo calibration')
        lr = metadata['vehicle']['lr']
        servo.sort()
        servo_times = [s[0] for s in servo]
    times, states = [], []
    for t, (x, y, yaw, vx, vy, r) in sorted(odom.items()):
        if sim:
            if t not in gym or len(gym[t]) != 4:
                continue
            state = [x, y, yaw, *gym[t]]
        else:
            i = bisect_right(servo_times, t) - 1
            if i < 0 or t - servo_times[i] > 100_000_000:
                continue
            state = [x + lr*cos(yaw), y + lr*sin(yaw), yaw, vx, vy + lr*r, r,
                     (servo[i][1] - offset) / gain]
        if np.isfinite(state).all():
            times.append(t)
            states.append(state)
    return metadata, list(transitions(metadata, diagnostics, sorted(commands), times, np.asarray(states)))


def main(argv=None):
    from ament_index_python.packages import get_package_share_directory

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bags', type=Path, nargs='+', help='Last bag is held out if several are supplied')
    parser.add_argument('--startup-log', type=Path, action='append', default=[],
                        help='Supply one MPC startup log per bag if /mpc/parameters was not recorded')
    parser.add_argument('--car-config', type=Path, default=Path(get_package_share_directory('stack_master')) /
                        'config/CAR/vehicle_config.yaml', help='Servo mapping for legacy CAR recordings')
    parser.add_argument('--points', type=int, default=MAX_POINTS)
    parser.add_argument('-o', '--output', type=Path,
                        help='New model JSON file (default: ROS_HOME/jsnd_mpc/gpr/{sim,car}.json)')
    args = parser.parse_args(argv)
    if args.startup_log and len(args.startup_log) != len(args.bags):
        parser.error('supply one --startup-log per bag')
    try:
        groups = []
        key = None
        for i, path in enumerate(args.bags):
            meta, samples = bag_data(path, args.startup_log[i] if args.startup_log else None,
                                     args.car_config)
            current = signature(meta['vehicle'], meta['config'], not meta['gym_ground_truth'])
            if key is not None and key != current:
                raise ValueError('train CAR and SIM or different nominal calibrations separately')
            key = current
            print(f'{path}: {len(samples)} matched transitions', flush=True)
            groups.append(samples)
        if len(groups) > 1:
            train = [row for bag in groups[:-1] for row in bag]
            test = groups[-1]
        else:
            rows = groups[0]
            cut = int(len(rows) * .8)
            test = rows[cut:]
            train = [row for row in rows[:cut] if test and row[0] < test[0][0] - 250_000_000]
        if len(train) < 12 or len(test) < 6:
            raise ValueError('not enough held-out MPC transitions to train and evaluate')
        _, x, y, _ = zip(*train)
        model = fit(x, y, key, args.points)
        _, x, y, dt = zip(*test)
        mean, std = model.predict(x)
        error = np.asarray(y) - mean
        duration = np.asarray(dt)[:, None]
        def rmse(e):
            return np.sqrt(np.mean((e * duration) ** 2, axis=0)).round(6).tolist()

        print(json.dumps(dict(train=len(train), held_out=len(test), dictionary=len(model.points),
                              axes=['vx', 'vy', 'yaw_rate'], nominal_rmse=rmse(y),
                              corrected_rmse=rmse(np.asarray(y)-CORRECTION_GAIN*mean),
                              raw_gp_rmse=rmse(error),
                              within_2sigma=np.mean(np.abs(error) <= 2*std, axis=0).round(3).tolist())))
        output = args.output or default_model_path(key['platform'])
        if args.output is None:
            output.parent.mkdir(parents=True, exist_ok=True)
        model.save(output)
        print(f'Saved MPCC GPR model to {output.expanduser()}')
    except (OSError, ValueError, KeyError, RuntimeError) as exc:
        parser.exit(2, f'{exc}\n')


if __name__ == '__main__':
    main()
