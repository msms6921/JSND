"""Independent nominal model for validation and timestamp-aligned residuals.

State [map x,y,yaw, body vx,vy, yaw rate, steering], input [Fx/m, steering rate].
SI throughout. The optimization kernel in src/model.hpp is checked against this.
"""
from math import atan, atan2, cos, sin, tan, ceil
import numpy as np

BD = np.eye(7)[:, 3:6]


def blend(vx, p):
    t = min(1., max(0., (vx-p.low)/(p.high-p.low)))
    return t*t*(3-2*t)


def slip_angles(forward, vy, r, delta, p):
    """Front and rear axle slip angles [rad] from CG velocity at forward speed."""
    af = delta - atan2(vy + p.lf*r, forward)
    ar = -atan2(vy - p.lr*r, forward)
    return af, ar


def tire_forces(z, p):
    """Return raw slip angles [rad] and axle lateral forces [N] before blending."""
    _, _, _, vx, vy, r, delta = z
    af, ar = slip_angles(max(vx, p.low), vy, r, delta, p)
    return af, ar, p.df*sin(p.cf*atan(p.bf*af)), p.dr*sin(p.cr*atan(p.br*ar))


def dynamics(z, u, p):
    _, _, yaw, vx, vy, r, delta = z
    acc, omega = u
    w = blend(vx, p)
    _, _, front, rear = tire_forces(z, p)
    # CG kinematics: vy = lr*r. Relax the two redundant states near rest.
    rk = vx*tan(delta)/p.wheelbase
    lateral = w*vy + (1-w)*p.lr*rk
    return np.array([
        vx*cos(yaw)-lateral*sin(yaw), vx*sin(yaw)+lateral*cos(yaw),
        w*r+(1-w)*rk,
        acc+w*(r*vy-front*sin(delta)/p.m),
        w*((front*cos(delta)+rear)/p.m-r*vx)+(1-w)*(p.lr*rk-vy)/0.04,
        w*(p.lf*front*cos(delta)-p.lr*rear)/p.iz+(1-w)*(rk-r)/0.04,
        omega])


def step(z, u, dt, p, max_step=0.004):
    """RK4 nominal transition. Future correction point: next_z + BD @ residual."""
    if dt <= 0 or max_step <= 0:
        raise ValueError('positive time steps required')
    x = np.asarray(z, dtype=float)
    n = ceil(dt/max_step)
    h = dt/n
    for _ in range(n):
        a = dynamics(x, u, p)
        b = dynamics(x+h*a/2, u, p)
        c = dynamics(x+h*b/2, u, p)
        d = dynamics(x+h*c, u, p)
        x = x+h/6*(a+2*b+2*c+d)
    return x
