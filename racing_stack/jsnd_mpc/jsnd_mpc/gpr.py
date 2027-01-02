"""Bounded Gaussian-process correction of the three vehicle velocity states."""
from dataclasses import dataclass
import json
from os import environ
from pathlib import Path

import numpy as np


MAX_POINTS = 48
CORRECTION_GAIN = .25
FEATURES = ('vx', 'vy', 'yaw_rate', 'midpoint_steering', 'drive_acceleration')
PLANT = ('profile', 'lf', 'lr', 'm', 'iz', 'mu', 'bf', 'br', 'cf', 'cr',
         'df', 'dr', 'low', 'high')
CAR_SERVO_KEYS = ('steering_angle_to_servo_gain', 'steering_angle_to_servo_offset')


def default_model_path(platform):
    ros_home = Path(environ.get('ROS_HOME') or Path.home() / '.ros').expanduser()
    return ros_home / 'jsnd_mpc' / 'gpr' / f'{platform}.json'


def signature(vehicle, config, hardware):
    plant = vehicle if isinstance(vehicle, dict) else vars(vehicle)
    return dict(platform='car' if hardware else 'sim', dt=1. / config['hz'],
                max_step=config['max_step'],
                steer_delay=config['steer_delay'] if hardware else config.get('gym_steer_delay', .025),
                plant={key: plant[key] for key in PLANT},
                **{key: config[key] for key in CAR_SERVO_KEYS if hardware and key in config})


def features(z, u, dt):
    return np.r_[z[3:6], z[6] + .5 * dt * u[1], u[0]]


def kernel(x, y):
    return np.exp(-.5 * np.sum((x[:, None] - y[None, :]) ** 2, axis=2))


@dataclass(frozen=True)
class ResidualGP:
    signature: dict
    center: np.ndarray
    scale: np.ndarray
    points: np.ndarray
    weights: np.ndarray
    clip: np.ndarray
    cholesky: np.ndarray
    output_scale: np.ndarray

    @classmethod
    def load(cls, path):
        with Path(path).expanduser().open(encoding='utf-8') as stream:
            obj = json.load(stream)
        if obj.get('version') != 1 or obj.get('features') != list(FEATURES):
            raise ValueError('unsupported MPCC residual model format')
        names = ('center', 'scale', 'points', 'weights', 'clip', 'cholesky', 'output_scale')
        arrays = [np.asarray(obj[name], dtype=float) for name in names]
        model = cls(obj['signature'], *arrays)
        n = len(model.points) if model.points.ndim == 2 else 0
        if (not 1 <= n <= MAX_POINTS or [a.shape for a in arrays] !=
                [(5,), (5,), (n, 5), (n, 3), (3,), (n, n), (3,)]
                or any(not np.isfinite(a).all() for a in arrays)
                or any(np.any(a <= 0) for a in (model.scale, model.clip, model.output_scale,
                                                np.diag(model.cholesky)))
                or not .005 <= model.signature['dt'] <= .1):
            raise ValueError('invalid MPCC residual model arrays')
        return model

    def save(self, path):
        arrays = {key: value.tolist() for key, value in vars(self).items()
                  if isinstance(value, np.ndarray)}
        with Path(path).expanduser().open('x', encoding='utf-8') as stream:
            json.dump(dict(version=1, features=FEATURES, signature=self.signature, **arrays),
                      stream, allow_nan=False)
            stream.write('\n')

    def native(self):
        return dict(dt=self.signature['dt'], center=self.center, scale=self.scale,
                    points=self.points, weights=self.weights, clip=self.clip, gain=CORRECTION_GAIN)

    def predict(self, x):
        similarity = kernel((np.atleast_2d(x) - self.center) / self.scale, self.points)
        # Smoothly fade the mean correction in regions unsupported by the data.
        weight = np.clip((similarity.max(axis=1) - .1) / .4, 0., 1.)
        mean = np.clip(similarity @ self.weights, -self.clip, self.clip)
        mean *= (weight ** 2 * (3 - 2 * weight))[:, None]
        projected = np.linalg.solve(self.cholesky, similarity.T)
        std = np.sqrt(np.maximum(0., 1. - np.sum(projected ** 2, axis=0)))[:, None]
        return mean, std * self.output_scale


def fit(x, y, plant_signature, points=MAX_POINTS):
    """Offline shared RBF kernel and three independent output coefficients."""
    x, y = np.asarray(x, dtype=float), np.asarray(y, dtype=float)
    if (x.ndim != 2 or x.shape[1] != 5 or y.shape != (len(x), 3) or len(x) < 12
            or not 4 <= points <= MAX_POINTS or not np.isfinite(x).all() or not np.isfinite(y).all()):
        raise ValueError('insufficient or invalid MPCC GP training data')
    median = np.median(y, axis=0)
    mad = np.median(np.abs(y - median), axis=0)
    keep = np.all(np.abs(y - median) <= 8 * np.maximum(1.4826 * mad, .1), axis=1)
    x, y = x[keep], y[keep]
    if len(x) < 12:
        raise ValueError('insufficient MPCC transitions after outlier filtering')
    center = x.mean(axis=0)
    scale = np.maximum(x.std(axis=0), [.1, .05, .05, .02, .1])
    normalized = (x - center) / scale
    # Keep diverse locations in feature space, including turns with fewer samples.
    far = np.full(len(x), np.inf)
    indices = [int(np.argmin(np.sum(normalized ** 2, axis=1)))]
    while len(indices) < min(points, len(x)):
        far = np.minimum(far, np.sum((normalized - normalized[indices[-1]]) ** 2, axis=1))
        pick = int(np.argmax(far))
        if far[pick] < 1e-8:
            break
        indices.append(pick)
    points = normalized[indices]
    if len(points) < 4:
        raise ValueError('insufficient excitation for MPCC GP training')
    output_scale = np.maximum(np.sqrt(np.mean(y ** 2, axis=0)), .05)
    target = y[indices] / output_scale
    best = None
    for length in (.5, 1., 2., 4.):
        gram = kernel(points / length, points / length)
        for noise in (.03, .12, .35, .8):
            chol = np.linalg.cholesky(gram + noise ** 2 * np.eye(len(points)))
            white = np.linalg.solve(chol, target)
            cost = .5 * np.sum(white ** 2) + 3 * np.log(np.diag(chol)).sum()
            if best is None or cost < best[0]:
                best = cost, length, chol, np.linalg.solve(chol.T, white) * output_scale
    _, length, chol, weights = best
    clip = np.maximum(np.quantile(np.abs(y), .99, axis=0), .05)
    return ResidualGP(plant_signature, center, scale * length, points / length,
                      weights, clip, chol, output_scale)
