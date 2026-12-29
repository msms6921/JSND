"""Independent exact RBF GPs with analytic mean sensitivities for L4acados."""
import numpy as np
from scipy.linalg import cholesky, cho_solve, solve_triangular
from scipy.spatial.distance import cdist
from l4acados.models import ResidualModel

# CRS mpcc_controller_rospy.yaml, in physical coordinates.
SCALE = np.array([[13.1498, 16.3301, 15.1622, 7.5505, 16.8039],
                  [15.0484, 15.6341, 13.2193, 14.2469, 7.6535],
                  [15.5188, 16.2151, 9.1628, 14.2396, 7.5373]])
POWER = np.array([.0598, .0596, .1997])
NOISE = np.array([.0001, .0001, .0783])


class VelocityGP(ResidualModel):
    def __init__(self):
        self.fit(np.empty((0, 5)), np.empty((0, 3)))

    def fit(self, features, residuals):
        self.features = np.asarray(features, dtype=float)
        self.targets = np.asarray(residuals, dtype=float)
        n = len(self.features)
        if (self.features.shape != (n, 5) or self.targets.shape != (n, 3)
                or not np.isfinite(self.features).all() or not np.isfinite(self.targets).all()):
            raise ValueError('Expected finite [vx, vy, r, T, delta] and three velocity residuals')
        self.factors = []
        if not n:
            return
        for j, scale in enumerate(SCALE):
            z = self.features/scale
            k = POWER[j]*np.exp(-.5*cdist(z, z, 'sqeuclidean'))
            k.flat[::n+1] += NOISE[j]
            l = cholesky(k, lower=True)
            self.factors.append((z, l, cho_solve((l, True), self.targets[:, j])))

    def append(self, features, target):
        # Exact sliding window. Re-factorization avoids accumulated downdate errors.
        self.fit(np.vstack([self.features[-99:], features]), np.vstack([self.targets[-99:], target]))

    def value_and_jacobian(self, y):
        x = y[:, 3:8]
        mean = np.zeros((len(y), 3))
        jac = np.zeros((3, *y.shape))
        self.current_variance = np.tile(POWER, (len(y), 1))
        if len(self.features):
            for j, (z, l, alpha) in enumerate(self.factors):
                k = POWER[j]*np.exp(-.5*cdist(x/SCALE[j], z, 'sqeuclidean'))
                mean[:, j] = k @ alpha
                jac[j, :, 3:8] = ((k*alpha) @ self.features - mean[:, j, None]*x)/SCALE[j]**2
                v = solve_triangular(l, k.T, lower=True, check_finite=False)
                self.current_variance[:, j] = np.maximum(POWER[j] - (v*v).sum(axis=0), 0.)
        return mean, jac
