"""Offline-only adapter. Neither the ROS controller nor the driver imports this module."""

from collections import Counter
import hashlib
import json
import time
from types import SimpleNamespace
import numpy as np
from PIL import Image
import yaml
from scipy.linalg import solve_triangular
from l4acados.models import ResidualModel
from jsnd_mpc.recovery_map import RecoveryMap
from jsnd_mpc.reference import RacingLine
from jsnd_mpc.vehicle import load_vehicle

from ..model import BD, N, step_function
from ..car_control import PaperControl
from .fit import FEATURES, OUTPUTS, evaluate, kernel, load_gp
from .recorder import ROOT, parameters, save
from .offline import OUT, write_csv
from .align import DT


class FittedGP(ResidualModel):
    """Use exactly the training kernel, normalization and noise convention in zoRO."""

    def __init__(self, path):
        self.meta, self.w = load_gp(path)
        if self.meta.get('experiment') != 'four_drives' or self.meta['n'] != 400:
            raise ValueError('Expected a 400-point JSND study GP')
        if self.meta['config'] != json.loads(json.dumps(parameters())):
            raise ValueError('Current JSND vehicle or controller differs from calibration')
        self.noise = self.meta['noise_variance'] * self.w['out'] ** 2
        self.coef = self.w['alpha'] * self.w['out']
        self.calls = 0

    def value_and_jacobian(self, y):
        w = self.w
        x = y[:, 3:8]
        z = (x - w['center']) / w['scale']
        k = kernel(z, w['z'])
        mean = k @ self.coef
        # dK/dx = K * (z_train - z_query)/scale. Stage-local derivatives.
        jac = np.zeros((3, *y.shape))
        for j in range(3):
            jac[j, :, 3:8] = ((k * self.coef[:, j]) @ w['z'] - mean[:, j, None] * z) / w['scale']
        v = solve_triangular(w['L'], k.T, lower=True, check_finite=False)
        self.current_variance = np.maximum(1 - (v * v).sum(axis=0), 0)[:, None] * w['out'] ** 2
        self.calls += 1
        return mean, jac

    def mean(self, x):
        return kernel((x - self.w['center']) / self.w['scale'], self.w['z']) @ self.coef


class BlendedGP(FittedGP):
    """Exploratory low-speed fallback. Keep the full uncertainty in zoRO."""

    def blend(self, x):
        edge = self.meta['config']['vehicle']['high']
        t = np.clip((x[:, 0] - edge) / edge, 0.0, 1.0)
        return (t * t * (3 - 2 * t))[:, None], (6 * t * (1 - t) / edge)[:, None]

    def mean(self, x):
        return self.blend(x)[0] * super().mean(x)

    def value_and_jacobian(self, y):
        mean, jac = super().value_and_jacobian(y)
        alpha, deriv = self.blend(y[:, 3:8])
        jac *= alpha[None, :, :]
        jac[:, :, 3] += (mean * deriv).T
        return mean * alpha, jac


def verify_gp(gp, out):
    data = np.genfromtxt(
        out / 'predictions.csv', names=True, delimiter=',', dtype=None, encoding='utf8'
    )
    ids = np.flatnonzero(data['split'] != 'train')
    x = np.column_stack([data[k][ids] for k in FEATURES])
    residual = np.column_stack([data['residual_' + k][ids] for k in OUTPUTS])
    _, expected, sd = evaluate(x, residual, gp.w)
    q = np.zeros((len(x), 12))
    q[:, 3:8] = x
    mean, j = gp.value_and_jacobian(q)
    if isinstance(gp, BlendedGP):
        expected *= gp.blend(x)[0]
    np.testing.assert_allclose(mean, gp.mean(x), atol=1e-11)
    np.testing.assert_allclose(mean, expected, atol=1e-11)
    np.testing.assert_allclose(gp.current_variance + gp.noise, sd**2, atol=1e-11)
    diff = []
    for k in range(12):
        h = np.eye(12)[k] * 1e-6
        a = gp.value_and_jacobian(q[::50] + h)[0]
        b = gp.value_and_jacobian(q[::50] - h)[0]
        diff.append(float(np.max(abs((a - b).T / 2e-6 - j[:, ::50, k]))))
    if max(diff) > 1e-6:
        raise ValueError('Residual derivative check failed')
    return dict(
        n=len(x), max_mean_error=float(np.max(abs(mean - expected))), max_jacobian_error=max(diff)
    )


class OfflinePaper(PaperControl):
    """Replace the prior of the compiled JSND solver only for this process."""

    def __init__(self, vehicle):
        super().__init__(vehicle, hardware=True)
        self.step = step_function(self.car, self.dt)

    def attach(self, gp):
        self.gp = gp
        self.paper.mpc.residual_model = gp
        # L4acados adds the GP posterior diagonal to this fixed noise diagonal.
        self.paper.mpc.zoro_input_W_diag = gp.noise
        self.rollout = self.corrected_rollout

    def run(self, *args, **kwargs):
        plan = super().run(*args, **kwargs)
        if isinstance(self.gp, FittedGP):
            plan['backend_metrics'].update(
                gp_mode=type(self.gp).__name__, gp_samples=self.gp.meta['n']
            )
        return plan

    def corrected_rollout(self, x, u):
        state = x.copy()
        result = np.empty((9, u.shape[1]))
        for t in range(u.shape[1]):
            extra = self.gp.mean(state[None, 3:8])[0]
            state = np.asarray(self.step(state, u[:, t])).reshape(-1) + BD @ extra
            result[:, t] = state
        return result


def rollouts(ctrl, out):
    """Open-loop forecasts. Use future recorded command streams, never future states."""
    data = np.load(out / 'aligned.npz')
    params = ctrl.gp.meta['motor']
    lag = params['steer_lag_ticks']
    delay = params['delay_ticks']
    gain = params['gain']
    cfg = ctrl.cfg
    result = {}
    for split in ('low_test', 'pp_test'):
        ok = data['eligible'] & (data['split'] == split)
        ids = np.flatnonzero(ok)
        start = np.column_stack([data[key][ids] for key in OUTPUTS])
        x = np.zeros((len(ids), 9))
        x[:, 3:6] = start
        baseline = x.copy()
        group = {}
        for i in range(40):
            if not len(ids):
                break
            now = ids + i
            for traj, correct in [(baseline, False), (x, True)]:
                accel = (data['motor_mps'][now - delay] - traj[:, 3]) * gain / DT
                traj[:, 6] = np.clip(accel, cfg['accel_min'], ctrl.scale) / ctrl.scale
                traj[:, 7] = data['delta_rad'][now - lag]
                delta = ctrl.gp.mean(traj[:, 3:8]) if correct else 0.0
                traj[:] = np.asarray(ctrl.step(traj.T, np.zeros((3, len(now))))).T
                traj[:, 3:6] += delta
                if not np.isfinite(traj).all():
                    raise ValueError('Non-finite open-loop prediction')
            if i + 1 in (1, 3, 6, 12, 30, 40):
                obs = np.column_stack([data[key][now + 1] for key in OUTPUTS])
                group[str(i + 1)] = {'n': len(ids)}
                for name, pred in [
                    ('nominal', baseline[:, 3:6]),
                    ('gp', x[:, 3:6]),
                    ('persistence', start),
                ]:
                    group[str(i + 1)][name] = dict(
                        zip(OUTPUTS, np.sqrt(np.mean((pred - obs) ** 2, axis=0)).tolist())
                    )
            mask = ok[now + 1]
            ids, start, x, baseline = ids[mask], start[mask], x[mask], baseline[mask]
        result[split] = group
    return result


def sweep(ctrl, out, mode):
    folder = ROOT / 'racing_stack/stack_master/maps/12_29_3'
    bounds = yaml.safe_load((folder / '12_29_3.yaml').read_text())
    pixels = np.asarray(Image.open(folder / '12_29_3.png').convert('L'))[::-1] / 255.0
    grid = RecoveryMap(
        np.asarray(bounds['origin'][:2]),
        bounds['resolution'],
        (pixels if bounds['negate'] else 1 - pixels) >= bounds['free_thresh'],
    )
    track = json.loads((folder / 'global_waypoints.json').read_text())['global_traj_wpnts_iqp'][
        'wpnts'
    ]
    points = [SimpleNamespace(**p) for p in track]
    line = RacingLine(points)
    points = points[: len(line.data)]
    stats = {}
    records = []
    for speed in (0.0, 0.65, 1.0, 1.2):
        reasons = Counter()
        times = []
        calls = getattr(ctrl.gp, 'calls', 0)
        for i, p in enumerate(points):
            r = speed * p.kappa_radpm
            steer = (
                np.clip(np.arctan(p.kappa_radpm * ctrl.p.wheelbase), -0.29, 0.29) if speed else 0.0
            )
            z = np.array([p.x_m, p.y_m, p.psi_rad, speed, r * ctrl.p.lr, r, steer])
            strategy = SimpleNamespace(state='GB_TRACK', local_wpnts=(points[i:] + points[:i])[:32])
            ctrl.reset()
            start = time.monotonic()
            reason = ''
            try:
                plan = ctrl.run(z, strategy, None, line.length, grid, line)
            except Exception as e:
                if not isinstance(
                    e, (ValueError, RuntimeError)
                ) and 'acados self.ocp_solver returned status' not in str(e):
                    raise
                reason = str(e)
                reasons[reason] += 1
            else:
                if not (
                    0 < plan['speed'] <= ctrl.target_max
                    and abs(plan['steer']) <= ctrl.cfg['steer_max']
                ):
                    raise ValueError('Invalid accepted plan')
            ms = (time.monotonic() - start) * 1e3
            times.append(ms)
            records.append((speed, i, ms, reason or 'accepted'))
        stats[str(speed)] = dict(
            poses=len(points),
            accepted=len(points) - sum(reasons.values()),
            rejected=dict(reasons),
            p50_ms=float(np.median(times)),
            p99_ms=float(np.percentile(times, 99)),
            deadline_misses=int(sum(np.array(times) > ctrl.cfg['timeout_ms'])),
            gp_calls=getattr(ctrl.gp, 'calls', 0) - calls,
        )
        print('map', speed, stats[str(speed)])
        if mode != 'prior' and ctrl.gp.calls - calls != len(points):
            raise RuntimeError('Expected one GP call per pose')
    write_csv(out / f'{mode}_map_checks.csv', ['vx', 'waypoint', 'elapsed_ms', 'result'], records)
    return stats


def run(out=OUT):
    summary = json.loads((out / 'summary.json').read_text())
    path = out / 'gp.npz'
    if hashlib.sha256(path.read_bytes()).hexdigest() != summary['model_sha256']:
        raise ValueError('GP differs from evaluation model')
    vehicle = load_vehicle('jsnd_car')
    result = dict(
        model_sha256=summary['model_sha256'],
        measurements='Independent static poses, not driven laps',
        horizon=N,
        dt=DT,
        blend_range=[vehicle.high, 2 * vehicle.high],
    )
    ctrl = OfflinePaper(vehicle)
    result.update(target_max=ctrl.target_max, deadline_ms=ctrl.cfg['timeout_ms'])
    result['prior'] = dict(map_checks=sweep(ctrl, out, 'prior'))
    for mode, model in [('raw', FittedGP), ('blend', BlendedGP)]:
        gp = model(path)
        verify = verify_gp(gp, out)
        print(mode, 'kernel check', verify)
        ctrl.attach(gp)
        forecast = rollouts(ctrl, out)
        for split, steps in forecast.items():
            for key in ('gp', 'nominal', 'persistence'):
                if mode == 'blend' and key == 'gp':
                    continue
                for var in OUTPUTS:
                    np.testing.assert_allclose(
                        steps['1'][key][var], summary['metrics'][split][key][var], atol=1e-10
                    )
            print(split, [(n, d['n'], round(d['gp']['r'], 4)) for n, d in steps.items()])
        save(out / ('rollouts.json' if mode == 'raw' else 'blend_rollouts.json'), forecast)
        result[mode] = dict(kernel=verify, map_checks=sweep(ctrl, out, mode))
    save(out / 'integration.json', result)
    from .offline_report import render

    render(out, summary, result)
