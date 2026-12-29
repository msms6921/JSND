"""IV-D, Eq. (20). T denotes normalized motor demand, not N m."""
from dataclasses import dataclass, replace

import casadi as ca
import numpy as np

N = 40
NX = 9
NU = 3
BD = np.eye(NX)[:, 3:6].copy()
STATES = ('x', 'y', 'yaw', 'vx', 'vy', 'r', 'T', 'delta', 'theta')
INPUTS = ('dT', 'ddelta', 'dtheta')


@dataclass(frozen=True)
class Car:
    # ETH CRS dynamic_models/car/pacejka_model/config/model_params.yaml
    m: float = .242
    iz: float = .00165671
    lf: float = .04448988
    lr: float = .04866242
    front: tuple = (5.19600518, 1.484958, .6145578)
    rear: tuple = (8.49942885, 1.44614978, .98898878)
    motor: tuple = (.9751147, .02578073)
    drag: tuple = (.02477582, .03031928, .08473512)
    split: float = .5
    width: float = .12
    low_speed: float = .2
    speed_interface: bool = False
    rk_steps: int = 3

    def nominal(self):
        # Paper specifies overestimated grip but does not specify its magnitude.
        def higher(tire):
            b, c, d = tire
            return b, c, 1.10*d
        return replace(self, split=1., front=higher(self.front), rear=higher(self.rear))


def dynamics(x, u, car):
    _, _, yaw, vx, vy, r, torque, delta, _ = ca.vertsplit(x)
    s, c = ca.sin(delta), ca.cos(delta)

    def slip(w):
        # CRS low-speed cubic continuation of atan2(w,vx).
        e = car.low_speed
        a = ca.atan(w/e)
        b = w / (w*w + e*e)
        low = .5*vx*(b + 3*a/e - (vx/e)**2*(a/e + b))
        return ca.if_else(vx < e, low, ca.atan2(w, ca.fmax(vx, e)))

    def tire(alpha, params):
        b, k, d = params
        return d * ca.sin(k * ca.atan(b * alpha))

    # The speed-controlled JSND platform must also support a stopped launch.
    # Fade the steer contribution to zero at rest (no lateral force at vx=0).
    angle = delta*ca.fmin(1., ca.fmax(0., vx/car.low_speed)) if car.speed_interface else delta
    fyf = tire(angle + slip(-vy-car.lf*r), car.front)
    fyr = tire(slip(-vy+car.lr*r), car.rear)
    cm1, cm2 = car.motor
    cd0, cd1, cd2 = car.drag
    motor = (cm1-cm2*vx)*torque
    drag = -ca.sign(vx)*(cd0 + cd1*vx + cd2*vx**2)
    fxf = (1-car.split)*motor + drag
    fxr = car.split*motor
    lateral = fxf*s + fyf*c
    return ca.vertcat(vx*ca.cos(yaw)-vy*ca.sin(yaw), vx*ca.sin(yaw)+vy*ca.cos(yaw),
                      r, (fxr+fxf*c-fyf*s)/car.m+vy*r, (fyr+lateral)/car.m-vx*r,
                      (car.lf*lateral-car.lr*fyr)/car.iz, u)


def step_function(car, dt):
    x, u = ca.SX.sym('x', NX), ca.SX.sym('u', NU)
    f = ca.Function('rhs', [x, u], [dynamics(x, u, car)])
    z = x
    h = dt/car.rk_steps
    for _ in range(car.rk_steps):
        a = f(z, u)
        b = f(z + h*a/2, u)
        c = f(z + h*b/2, u)
        d = f(z + h*c, u)
        z = z + (h/6)*(a + 2*b + 2*c + d)
    return ca.Function('rk4', [x, u], [z])


def errors(x, ref):
    # Tangent evaluated at the previous solution's progress (IV-D.2).
    xr, yr, phi, base = ca.vertsplit(ref)
    c, s = ca.cos(phi), ca.sin(phi)
    dx, dy = x[0]-xr, x[1]-yr
    return s*dx-c*dy, -c*dx-s*dy+x[8]-base


def weights():
    w = np.diag([1., 200., .1, .3, .2, 0.])
    q = 2.5
    w[4, 5] = w[5, 4] = -q/2
    w[5, 5] = q*q/(4*w[4, 4]) + .1
    return w
