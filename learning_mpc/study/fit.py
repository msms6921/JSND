"""Offline JSND speed-loop identification and one-step residual GP."""

import json

import numpy as np
from scipy.linalg import cholesky, cho_solve, solve_triangular
from scipy.spatial.distance import cdist

from ..model import Car, step_function
from .align import DT, HISTORY

OUTPUTS = ['vx', 'vy_proxy', 'r']
FEATURES = OUTPUTS + ['effort_proxy', 'delta_echo_delayed']
NOISE = 0.08  # variance relative to standardized residuals


def split(data):
    ids = np.flatnonzero(data['use'])
    if len(ids) < 150:
        raise ValueError('유효 전이 150개 미만입니다. 수집 상태와 센서 시각을 확인하세요.')
    cut = int(ids[int(0.8 * len(ids))])
    train = ids[ids < cut - 30]
    test = ids[ids >= cut]
    if len(train) < 80 or len(test) < 30:
        raise ValueError('시간 분리 후 학습 또는 평가 표본 부족')
    return train, test


def identify(data, train):
    v, u = data['vx'], data['motor_mps']
    if np.ptp(u[train]) < 0.2 or np.ptp(v[train]) < 0.15:
        raise ValueError('속도 명령 또는 응답의 변화가 작아 지연을 식별할 수 없습니다.')
    dv = v[train + 1] - v[train]
    fits = []
    for delay in range(HISTORY + 1):
        error = u[train - delay] - v[train]
        if error @ error < 0.01:
            continue
        gain = float(error @ dv / (error @ error))
        if 0 < gain < 1:
            fits.append((float(np.mean((dv - gain * error) ** 2)), delay, gain))
    if not fits:
        raise ValueError('안정한 1차 속도 응답을 찾지 못했습니다.')
    loss, delay, gain = min(fits)
    return dict(
        train_n=len(train),
        delay_ticks=delay,
        delay_s=delay * DT,
        gain=gain,
        tau_s=float(-DT / np.log1p(-gain)),
        train_rmse_mps=loss**0.5,
        speed_range_mps=[float(v[train].min()), float(v[train].max())],
        delay_search_edge=delay in (0, HISTORY),
    )


def examples(data, ids, motor, cfg):
    vehicle, ctrl = cfg['vehicle'], cfg['controller']
    scale = ctrl['accel_max']
    car = Car(
        m=vehicle['m'],
        iz=vehicle['iz'],
        lf=vehicle['lf'],
        lr=vehicle['lr'],
        width=vehicle['width'],
        front=tuple(vehicle[k] for k in ('bf', 'cf', 'df')),
        rear=tuple(vehicle[k] for k in ('br', 'cr', 'dr')),
        motor=(vehicle['m'] * scale, 0.0),
        drag=(0.0, 0.0, 0.0),
        split=1.0,
        low_speed=vehicle['high'],
        speed_interface=True,
        rk_steps=9,
    )
    step = step_function(car, DT)
    speed = data['motor_mps'][ids - motor['delay_ticks']]
    accel = motor['gain'] * (speed - data['vx'][ids]) / DT
    lag = round(ctrl['steer_delay'] / DT)
    if not 0 <= lag <= HISTORY:
        raise ValueError('조향 지연이 분석 범위를 벗어납니다.')
    x = np.zeros((9, len(ids)))
    x[3:6] = [data[k][ids] for k in OUTPUTS]
    x[6] = np.clip(accel, ctrl['accel_min'], scale) / scale
    x[7] = data['delta_rad'][ids - lag]
    # Zero input rates over one step. This is not the optimizer's planned dT/delta.
    pred = np.asarray(step(x, np.zeros((3, len(ids)))))[3:6].T
    observed = np.column_stack([data[k][ids + 1] for k in OUTPUTS])
    if not np.isfinite(pred).all() or not np.isfinite(observed).all():
        raise ValueError('비정상 모델 출력 또는 관측값')
    return x[3:8].T, observed - pred, pred


def kernel(a, b):
    return np.exp(-0.5 * cdist(a, b, 'sqeuclidean'))


def train_gp(x, y, dest, meta):
    if np.ptp(x[:, 4]) < 0.04 or np.ptp(x[:, 2]) < 0.1:
        raise ValueError('조향 또는 요레이트 변화 부족. 속도 식별 결과만 사용하세요.')
    # Fixed RNG seed for the paper's random offline subset. Never sample the holdout.
    med = np.median(y, axis=0)
    mad = np.median(abs(y - med), axis=0)
    selected = np.flatnonzero(
        np.all(abs(y - med) <= np.maximum(8 * 1.4826 * mad, [0.05, 0.03, 0.15]), axis=1)
    )
    if len(selected) < 80:
        raise ValueError('이상치 제거 후 학습 표본 부족')
    idx = np.sort(np.random.default_rng(42).choice(selected, min(400, len(selected)), replace=False))
    center = x[idx].mean(axis=0)
    scale = np.maximum(x[idx].std(axis=0), [0.1, 0.05, 0.25, 0.1, 0.05])
    # vy_proxy and r are perfectly correlated. Share their distance weight.
    scale[1:3] *= np.sqrt(2)
    z = (x[idx] - center) / scale
    out = np.maximum(y[idx].std(axis=0), 1e-6)
    L = cholesky(kernel(z, z) + NOISE * np.eye(len(idx)), lower=True)
    alpha = cho_solve((L, True), y[idx] / out)
    meta.update(
        n=len(idx),
        outliers=len(x) - len(selected),
        features=FEATURES,
        outputs=OUTPUTS,
        noise_variance=NOISE,
        dt_s=DT,
        format=1,
    )
    tmp = dest.with_suffix('.tmp')
    with tmp.open('wb') as f:
        np.savez_compressed(
            f,
            z=z,
            center=center,
            scale=scale,
            out=out,
            L=L,
            alpha=alpha,
            metadata=json.dumps(meta, allow_nan=False),
        )
    tmp.replace(dest)
    return idx


def load_gp(path):
    with np.load(path, allow_pickle=False) as f:
        meta = json.loads(str(f['metadata']))
        if (
            meta.get('format') != 1
            or meta.get('features') != FEATURES
            or meta.get('dt_s') != DT
            or meta.get('outputs') != OUTPUTS
            or not 1 <= meta['n'] <= 400
        ):
            raise ValueError('호환되지 않는 GP 모델')
        n = meta['n']
        weights = {}
        for key, shape in dict(
            z=(n, 5), center=(5,), scale=(5,), out=(3,), L=(n, n), alpha=(n, 3)
        ).items():
            a = f[key]
            if a.shape != shape or not np.isfinite(a).all():
                raise ValueError('GP 계수 오류')
            weights[key] = a
    return meta, weights


def evaluate(x, err, model):
    z = (x - model['center']) / model['scale']
    predictions, sd = [], []
    for start in range(0, len(z), 1024):
        k = kernel(z[start : start + 1024], model['z'])
        predictions.append((k @ model['alpha']) * model['out'])
        q = solve_triangular(model['L'], k.T, lower=True)
        sd.append(np.sqrt(np.maximum(1 + NOISE - np.sum(q * q, axis=0), 0))[:, None] * model['out'])
    delta, sigma = np.vstack(predictions), np.vstack(sd)
    result = {}
    for i, key in enumerate(OUTPUTS):
        before, after = err[:, i], err[:, i] - delta[:, i]
        a, b = [float(np.sqrt(np.mean(e * e))) for e in (before, after)]
        result[key] = dict(
            nominal_rmse=a,
            gp_rmse=b,
            improved=b < a,
            nominal_p95=float(np.percentile(abs(before), 95)),
            gp_p95=float(np.percentile(abs(after), 95)),
            within_1sigma=float(np.mean(abs(after) <= sigma[:, i])),
        )
    return result, delta, sigma
