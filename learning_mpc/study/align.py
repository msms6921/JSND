"""30 Hz measurement grid. Interpolate odometry, hold actuator commands causally."""

import numpy as np

from .bag import stats
from .recorder import BRAKE, CORE, ECHO, EKF, IMU, MOTOR, MUX, WHEEL

DT = 1 / 30
HISTORY = 6  # maximum fitted delay, ticks


def align(rows, summary, cfg):
    origin = summary['start_ns']
    duration = summary['duration_s']
    if duration > 24 * 3600:
        raise ValueError('24시간 초과 또는 시간 점프. 세션을 분리하세요.')
    # Quantize exactly once. Otherwise a command stamped 33,333,333.33 ns
    # can move to the next tick because its ROS stamp was rounded up.
    ticks = np.arange(max(1, round(duration / DT) + 1))
    grid_ns = np.rint(ticks * (1e9 / 30)).astype(np.int64)
    t = grid_ns * 1e-9
    data = dict(time_s=t)
    flags = {}
    calibration = cfg['vesc']
    state_source = EKF if rows[EKF] else WHEEL
    summary['state_source'] = state_source if rows[state_source] else None

    def series(topic, measured=False):
        samples = rows[topic]
        a = np.asarray(
            [((ns - origin) * 1e-9, (stamp - origin) * 1e-9, *x) for ns, stamp, *x in samples], float
        )
        stamp = a[:, int(measured)]
        order = np.argsort(stamp, kind='stable')
        valid = (a[:, 0] - a[:, 1] >= -0.01) & (a[:, 0] - a[:, 1] <= 0.1)
        if measured:
            valid[1:] &= np.diff(stamp) > 0
        return stamp[order], a[order, 2:], valid[order]

    def hold(topic, fields, measured=False, age=0.1):
        if not rows[topic]:
            data.update({key: np.full(t.shape, np.nan) for key in fields})
            flags[topic] = np.zeros(t.shape, bool)
            return
        ts, a, valid = series(topic, measured)
        i = np.searchsorted(ts, t, side='right') - 1
        ok = (i >= 0) & (t - ts[i] <= age) & valid[i] & np.isfinite(a[i]).all(axis=1)
        for key, values in zip(fields, a[i].T):
            data[key] = np.where(ok, values, np.nan)
        flags[topic] = ok

    hold(MUX, ['target_mps', 'steer_cmd_rad'])
    hold(CORE, ['erpm', 'current_A', 'voltage_V', 'duty', 'fault', 'iq_A'], True)
    hold(IMU, ['gyro_rad_s', 'imu_ax', 'imu_frame_ok'], True)
    hold(ECHO, ['servo'])
    hold(WHEEL, ['wheel_mps'], True)
    # Brake and speed share a motor. The newest command selects the active mode.
    rows['actuator'] = sorted(
        [(ns, s, v, 0.0) for ns, s, v in rows[MOTOR]] + [(ns, s, 0.0, v) for ns, s, v in rows[BRAKE]],
        key=lambda r: r[0],
    )
    hold('actuator', ['target_erpm', 'brake_A'])
    data['motor_mps'] = (data['target_erpm'] - calibration['speed_to_erpm_offset']) / calibration[
        'speed_to_erpm_gain'
    ]
    data['delta_rad'] = (data['servo'] - calibration['steering_angle_to_servo_offset']) / calibration[
        'steering_angle_to_servo_gain'
    ]
    keys = ['vx', 'r', 'x_m', 'y_m', 'yaw_rad']
    good = np.zeros(t.shape, bool)
    if rows[state_source]:
        ts, a, valid = series(state_source, True)
        valid &= (a[:, 5] == 1) & np.isfinite(a).all(axis=1)
        a[:, 4] = np.unwrap(np.nan_to_num(a[:, 4]))
        i = np.minimum(np.maximum(np.searchsorted(ts, t, side='right'), 1), len(ts) - 1)
        j = i - 1
        gap = ts[i] - ts[j]
        good = (
            valid[i]
            & valid[j]
            & (t >= ts[j])
            & (t <= ts[i])
            & (gap > 0)
            & (gap <= 0.06)
            & (np.linalg.norm(a[i, 2:4] - a[j, 2:4], axis=1) <= 0.4)
            & (abs(a[i, 4] - a[j, 4]) <= 0.6)
        )
        for k, key in enumerate(keys):
            data[key] = np.where(good, np.interp(t, ts, a[:, k]), np.nan)
        if state_source == WHEEL:
            data['r'] = data['gyro_rad_s'].copy()
    else:
        data.update({key: np.full(t.shape, np.nan) for key in keys})
    data['vy_proxy'] = cfg['vehicle']['lr'] * data['r']
    v = data['vx']
    data['ax_mps2'] = np.r_[np.diff(v) / DT, np.nan]
    data['stamp_ns'] = origin + grid_ns
    checks = dict(
        odometry=good & flags[WHEEL],
        imu=flags[IMU] & (data['imu_frame_ok'] == 1),
        core=flags[CORE] & (data['fault'] == 0),
        mux=flags[MUX],
        servo=flags[ECHO]
        & (abs(data['delta_rad']) <= cfg['vehicle']['steer_max'])
        & (abs(data['delta_rad'] - data['steer_cmd_rad']) <= 0.03),
        speed_mode=flags['actuator']
        & (data['brake_A'] == 0)
        & (data['motor_mps'] > 0)
        & (abs(data['motor_mps'] - data['target_mps']) <= 0.02),
        forward=(v >= 0.05) & (v <= cfg['vehicle']['v_max']) & (abs(data['r']) <= 10),
    )
    ok = np.logical_and.reduce(list(checks.values()))
    # Reject short brake/fault events even if they fell between two grid points.
    hazards = [ns for ns, _, *x in rows[CORE] if x[4] != 0] + [ns for ns, _, _ in rows[BRAKE]]
    if hazards:
        indexes = np.searchsorted(grid_ns, np.asarray(hazards) - origin, side='right') - 1
        ok[np.clip(indexes, 0, len(t) - 1)] = False
    window = ok.copy()
    for offset in range(1, HISTORY + 1):
        window[:offset] = False
        window[offset:] &= ok[:-offset]
    usable = window & np.r_[ok[1:], False] & (abs(data['ax_mps2']) <= 15)
    data['use'] = usable.astype(int)
    data['quality_mask'] = sum((~test).astype(int) << bit for bit, test in enumerate(checks.values()))
    summary['rejected_by_check'] = {k: int((~m).sum()) for k, m in checks.items()}
    summary['quality_bits'] = list(checks)
    summary['grid'] = len(t)
    summary['usable'] = int(usable.sum())
    summary['fault_messages'] = sum(x[6] != 0 for x in rows[CORE])
    summary['tracking'] = {
        key: stats(data[key])
        for key in ('vx', 'ax_mps2', 'r', 'gyro_rad_s', 'current_A', 'voltage_V', 'brake_A')
    }
    summary['tracking']['speed_error_mps'] = stats(v - data['target_mps'])
    summary['tracking']['steer_echo_error_rad'] = stats(data['delta_rad'] - data['steer_cmd_rad'])
    summary['tracking']['gyro_error_rad_s'] = stats(data['r'] - data['gyro_rad_s'])
    summary['stops'] = stops(t, v, data['brake_A'], data['target_mps'])
    return data


def stops(t, v, brake, target):
    result = []
    start = None
    for i in range(len(t)):
        if not np.isfinite(v[i]) or v[i] < -0.05 or target[i] > 0.05 or not np.isfinite(target[i]):
            start = None
        elif start is None and brake[i] > 0 and v[i] > 0.15:
            start = i
        elif start is not None and abs(v[i]) <= 0.05:
            dx = np.sum((v[start:i] + v[start + 1 : i + 1]) * 0.5 * DT)
            result.append(
                dict(
                    start_s=float(t[start]),
                    speed_mps=float(v[start]),
                    duration_s=float(t[i] - t[start]),
                    distance_m=float(dx),
                )
            )
            start = None
    return result
