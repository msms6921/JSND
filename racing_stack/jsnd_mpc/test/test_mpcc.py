"""Pure Python reference equations vs the compiled nonlinear shooting kernel."""
from dataclasses import replace
from types import SimpleNamespace as Msg

import numpy as np
import pytest

from jsnd_mpc.control import Control, gym_command, reachable_steer
from jsnd_mpc.model import BD, blend, dynamics, step, tire_forces
from jsnd_mpc.recovery_map import RecoveryMap
from jsnd_mpc.vehicle import load_vehicle

P = load_vehicle()


def straight():
    pts = [Msg(x_m=i*.1, y_m=0., s_m=i*.1, psi_rad=0., vx_mps=2., kappa_radpm=0.,
               d_left=1.5, d_right=1.5, ax_mps2=0.) for i in range(40)]
    return Msg(state='GB_TRACK', local_wpnts=pts, trailing_targets=[])


@pytest.mark.parametrize('y', [-1., -.75, -.50, .50, .75, 1.])
@pytest.mark.parametrize('speed', [0., 1.5])
def test_reentry_solves_toward_line_and_never_raises_cap(y, speed):
    ctrl = Control(P)
    grid = RecoveryMap(np.array([-2., -2.]), .05, np.zeros((90, 130), dtype=bool))
    z = np.array([0., y, 0., speed, 0., 0., 0.])
    result = ctrl.run(z, straight(), recovery_map=grid)
    assert result['recovering']
    assert result['offset_m'] == pytest.approx(abs(y))
    assert result['recovery_end_m'] < abs(y)
    assert 0. < result['speed'] <= ctrl.cfg['recovery_speed']
    assert result['steer'] * y < 0
    assert max(abs(result['inputs'][:, 1])) <= ctrl.cfg['recovery_rate'] + 1.e-8
    assert max(abs(result['states'][:, 6])) <= ctrl.cfg['recovery_steer'] + 1.e-8


def test_reset_preserves_reentry_cap_while_away_from_line():
    ctrl = Control(P)
    z = np.array([0., .75, 0., 1.5, 0., 0., 0.])
    ctrl.ref.build(straight(), z, ctrl.times, ctrl.cfg['speed_max'])
    ctrl.reset(keep_recovery=True)
    z[1] = .3
    grid = RecoveryMap(np.array([-2., -2.]), .05, np.zeros((90, 130), dtype=bool))
    with pytest.raises(ValueError, match='braking'):
        ctrl.run(z, straight(), recovery_map=grid)
    z[3] = 0.
    z[6] = .12
    with pytest.raises(ValueError, match='braking'):
        ctrl.run(z, straight(), recovery_map=grid)
    z[6] = 0.
    result = ctrl.run(z, straight(), recovery_map=grid)
    assert result['recovering']
    assert result['reference'][:, 3].max() == pytest.approx(ctrl.cfg['recovery_speed'])
    ctrl.reset()
    assert not ctrl.run(z, straight())['recovering']


def test_reentry_needs_clear_map_and_valid_local_path():
    ctrl = Control(P)
    z = np.array([0., -.75, 0., 0., 0., 0., 0.])
    with pytest.raises(ValueError, match='missing recovery map'):
        ctrl.run(z, straight())
    grid = RecoveryMap(np.array([-2., -2.]), .05, np.ones((90, 130), dtype=bool))
    with pytest.raises(ValueError, match='occupied'):
        ctrl.run(z, straight(), recovery_map=grid)
    msg = straight()
    msg.local_wpnts[0].vx_mps = 0.
    with pytest.raises(ValueError, match='stop waypoint'):
        ctrl.run(z, msg, recovery_map=grid)
    msg.state = 'TRAILING'
    with pytest.raises(ValueError, match='trailing target'):
        ctrl.run(z, msg, recovery_map=grid)


def corner(sign=1, speed=1.6):
    t = np.arange(40)*0.05
    pts = [Msg(x_m=2*np.sin(a), y_m=sign*2*(1-np.cos(a)), s_m=2*a,
               psi_rad=sign*a, vx_mps=speed, kappa_radpm=sign/2,
               d_left=1., d_right=1., ax_mps2=0.) for a in t]
    return Msg(state='GB_TRACK', local_wpnts=pts, trailing_targets=[])


def test_static_straight_and_residual_placement():
    assert np.all(step(np.zeros(7), [0, 0], 0.05, P) == 0)
    assert step([0,0,0,1,0,0,0], [1,0], 0.05, P) == pytest.approx(
        [.05125, 0, 0, 1.05, 0, 0, 0])
    assert BD @ [1, 2, 3] == pytest.approx([0, 0, 0, 1, 2, 3, 0])


def test_tires():
    z = np.array([0,0,0,1.,0,0,1e-6])
    assert tire_forces(z, P)[2]/z[6] == pytest.approx(P.bf*P.cf*P.df)
    z[4] = -1e-6
    assert tire_forces(z, P)[3]/1e-6 == pytest.approx(P.br*P.cr*P.dr)
    for vy in np.linspace(-4,4,81):
        z[4] = vy
        _, _, f, r = tire_forces(z, P)
        assert abs(f) <= P.df and abs(r) <= P.dr
    z[4], z[6] = 0., 0.1
    dx = dynamics(z,[0,0],P)
    assert dx[3] < 0 < dx[4] and dx[5] > 0


@pytest.mark.parametrize('v', [0., .299999, .3, .300001, .49, .5, .6, .69999, .7, .70001, 1.65])
def test_transition_and_subdivision(v):
    z = np.array([1.,0.,0.,v,0.,0.,0.12])
    # Mirror about x. The corner radius is not prescribed by kinematics.
    mirror = np.array([1,-1,-1,1,-1,-1,-1])
    y = step(z,[0.3,0.2], .05,P)
    np.testing.assert_allclose(y, mirror*step(z*mirror,[.3,-.2],.05,P), atol=1e-9)
    np.testing.assert_allclose(y, step(z,[.3,.2],.05,P,.002), atol=1e-4)
    assert 0 <= blend(v, P) <= 1
    z[0] = 0.
    out = Control(P).run(z,corner())
    assert out['u'][0] <= 1+1e-9
    assert abs(out['steer']-z[6]) <= 1.2*.02+1e-9
    assert out['circle_ratio'] <= 1
    assert np.all(np.isfinite(out['states']))


@pytest.mark.parametrize('threshold', [P.low, P.high])
def test_continuity(threshold):
    results = []
    for v in (threshold-1e-7, threshold+1e-7):
        z = [0,0,0,v,.02,.2,.1]
        results.append(np.r_[dynamics(z,[.1,-.2],P), tire_forces(z,P),
                             Control(P).run(np.array(z),corner())['steer']])
    np.testing.assert_allclose(*results, atol=1e-4)


@pytest.mark.parametrize('profile', ['sim','jsnd_car'])
def test_every_integrated_transition_and_limits(profile):
    p = load_vehicle(profile)
    control = Control(p)
    z = np.array([0,0,0,1.5,.03,.4,.11])
    out = control.run(z,corner())
    assert out['accepted'] > 0
    assert out['states'][0] == pytest.approx(z)
    for i, (u, h) in enumerate(zip(out['inputs'], control.times)):
        x = out['states'][i]
        assert out['states'][i+1] == pytest.approx(step(x,u,h,p),abs=1e-10)
        assert -3 <= u[0] <= 2 and abs(u[1]) <= 3.2
        _, _, f, r = tire_forces(x,p)
        assert np.hypot(u[0], (abs(f)+abs(r))/p.m) <= p.mu*9.81+1e-6
    assert np.max(abs(out['states'][:,6])) <= .34+1e-9
    assert np.max(out['states'][:,3]) <= 2+1e-7
    nxt = control.run(out['states'][1],corner(-1))
    assert np.all(np.abs(nxt['u']-out['u']) <= [1.000001, 1.200001])


def test_dynamic_corner_sensitivity():
    z = np.array([0,0,0,1.6,.03,.25,.08])
    baseline = Control(P).run(z, corner())
    assert baseline['states'][-1,1] > 0.1
    assert baseline['states'][-1,5] > 0.2
    for p in [replace(P, iz=P.iz*2), replace(P, bf=P.bf*0.5)]:
        # Fixed actuation separates model sensitivity from feedback effects.
        assert abs(step(z,[0,0],.02,p)[5]-step(z,[0,0],.02,P)[5]) > .01
        other = Control(p).run(z, corner())
        assert np.max(abs(other['states'][:,1]-baseline['states'][:,1])) > 1e-5
        assert abs(other['u'][1]-baseline['u'][1]) > 1e-4
    for index in [4,5]:
        changed = z.copy()
        changed[index] += .05
        assert abs(Control(P).run(changed,corner())['u'][1]-baseline['u'][1]) > 1e-5


def test_left_right_dynamic_solutions():
    z = np.array([0,0,0,1.6,0,0,0])
    left, right = [Control(P).run(z,corner(i)) for i in (1,-1)]
    assert left['steer'] > 0 > right['steer']
    np.testing.assert_allclose(left['states'][-1],right['states'][-1]*[1,-1,-1,1,-1,-1,-1],
                               atol=1e-4)


def test_limits_and_timeout():
    z = np.array([0,0,0,1.6,0.,0.,0.])
    control = Control(P)
    with pytest.raises(RuntimeError, match='timeout'):
        control.solver.solve(z,np.zeros((16,5)),control.last,control.warm,0.)
    with pytest.raises(ValueError, match='bounds'):
        control.run(z+[0,0,0,P.v_max,0,0,0],corner())
    with pytest.raises(RuntimeError, match='infeasible'):
        Control(replace(P, mu=.01)).run(z+[0,0,0,0,0,0,.1],corner())


def test_no_extra_sim_cap_and_lower_waypoint_still_wins():
    control = Control(P)
    assert control.cfg['speed_max'] == P.v_max
    msg = straight()
    for w in msg.local_wpnts:
        w.vx_mps = 3.
    z = np.array([0., 0., 0., 2.4, 0., 0., 0.])
    solution = control.run(z, msg)
    assert 2. < solution['speed'] <= 3.
    assert solution['states'][1, 3] > 2.
    msg.local_wpnts[0].vx_mps = 1.7
    assert control.run(z, msg)['speed'] <= 1.7 + 1.e-8
    with pytest.raises(ValueError, match='bounds'):
        Control(P, speed_cap=2.).run(z, msg)


@pytest.mark.parametrize('v,a', [(0,1),(.7,1.7),(1.5,-2.8)])
def test_gym_pid_inverse(v,a):
    z = [0,0,0,v,0,0,.1]
    target, delta = gym_command(z,[a,-.5],.02,2.,.34,P)
    kp = (10 if v>0 else 2)*9.51/(20 if target>v else 5)
    assert (target-v)*kp == pytest.approx(a)
    assert delta == pytest.approx(.09)
    assert gym_command(z,[2,1],.02,.01,.34,P)[0] <= .01


@pytest.mark.parametrize('sign', [-1, 1])
def test_gym_steering_preserves_sub_tick_demand_and_limits(sign):
    ctrl = Control(P)
    assert ctrl.steer_tick == pytest.approx(.04)
    measured = sign*.007
    accumulated = None
    angles = []
    for _ in range(5):
        _, target = gym_command([0, 0, 0, 1, 0, 0, measured], [0., sign*.4], .02,
                                2., .34, P, accumulated=accumulated)
        accumulated, angle = reachable_steer(measured, target, ctrl.steer_tick, .34)
        angles.append(angle)
    assert angles == pytest.approx([measured]*2 + [measured+sign*.04]*3)
    # A delayed wheel cannot wind up the demand, or step past the hard limit.
    assert reachable_steer(0., sign*.34, .04, .34) == pytest.approx([sign*.04]*2)
    assert reachable_steer(sign*.32, sign*.34, .04, .34)[1] == pytest.approx(sign*.32)
    assert reachable_steer(0., sign*.34, .04, .34, 3) == pytest.approx([sign*.12]*2)
    assert reachable_steer(sign*.24, sign*.34, .04, .34, 3)[1] == pytest.approx(sign*.32)
    ctrl.steer_target = .24
    ctrl.reset()
    assert ctrl.steer_target is None


def test_mpcc_progress_is_optimized_on_nonuniform_grid():
    c = Control(P)
    assert c.times == pytest.approx([.025]+[.05]*9+[.10]*10)
    assert sum(c.times) == pytest.approx(1.475)
    output = c.run(np.zeros(7), straight())
    arc, rate = output['progress'], output['progress_rate']
    assert len(arc) == 21 and arc[0] == 0 and (rate >= 0).all()
    assert np.diff(arc) == pytest.approx(rate*c.times)
    assert output['reference'][:, 0] == pytest.approx(arc)
    assert 0 < arc[1] < .02  # a fixed 2 m/s time reference would start at .05 m
    assert arc[-1] > 1.
    assert c.warm[2] == pytest.approx(rate[1])
    shift = c.times[0] / c.times[9]
    assert c.warm[3*9+2] == pytest.approx((1-shift)*rate[9]+shift*rate[10])
    c.reset()
    assert not c.warm.any()


def test_progress_reward_changes_optimal_virtual_speed():
    from _jsnd_mpcc import Solver
    c = Control(P)
    z = np.zeros(7)
    z[3] = 1.
    c.ref.build(straight(), z, c.times, 2.)
    rates = []
    for reward in (.05, 2.):
        solver = Solver(P, dict(c.cfg, progress=reward), c.times)
        out = solver.solve(z, c.ref.spatial, c.last, c.warm, .1)
        rates.append(out[4][-1])
    assert rates[1] > rates[0]


@pytest.mark.parametrize('edge_return', [True, False])
def test_track_boundary_overrides_recovery_even_with_free_map(edge_return):
    c = Control(P)
    c.edge_return = edge_return
    grid = RecoveryMap(np.array([-2., -2.]), .05, np.zeros((90, 130), dtype=bool))
    strategy = straight()
    for w in strategy.local_wpnts:
        # Too deep for the bounded return from the track edge (EDGE_MAX).
        w.d_left = .8 if edge_return else 1.
    with pytest.raises(RuntimeError, match='initial track boundary'):
        c.run(np.array([0., 1., 0., 0., 0., 0., 0.]), strategy, recovery_map=grid)
    for w in strategy.local_wpnts:
        w.d_left = 0.
    with pytest.raises(ValueError, match='track bounds'):
        Control(P).run(np.zeros(7), strategy, recovery_map=grid)


@pytest.mark.parametrize('mode', ['START', 'OVERTAKE', 'TRAILING', 'RECOVERY'])
def test_mpcc_uses_open_planner_path_and_caps(mode):
    strategy = straight()
    strategy.state = mode
    for w in strategy.local_wpnts:
        w.y_m = .08
        if w.s_m >= 2.:
            w.vx_mps = 0.
    if mode == 'TRAILING':
        strategy.trailing_targets = [Msg(is_visible=True, is_static=True, vs=0., s_center=3.)]
    c = Control(P)
    result = c.run(np.zeros(7), strategy, (0., 0.), 20.)
    assert np.max(result['progress']) <= 2.0
    assert result['reference'][:, 1] == pytest.approx(.08)
    if mode == 'TRAILING':
        assert result['reference'][:, 3].max() <= .75+1.e-10
    if mode == 'OVERTAKE':
        assert max(abs(result['inputs'][:, 1])) <= c.cfg['overtake_rate'] + 1e-8


def test_hardware_uses_continuous_servo_and_bounded_speed():
    with pytest.raises(ValueError, match='CAR'):
        Control(P, hardware=True)
    ctrl = Control(load_vehicle('jsnd_car'), hardware=True)
    z = np.zeros(7)
    speeds = []
    for _ in range(16):
        result = ctrl.run(z, straight())
        speeds.append(result['speed'])
    # Skip the speeds at which the motor stalls, then ramp to the launch speed.
    assert speeds[0] == pytest.approx(ctrl.cfg['track_speed_lead']+ctrl.cfg['accel_max']*ctrl.times[0], abs=.03)
    assert np.all(np.diff(speeds) <= ctrl.cfg['accel_max']*ctrl.times[0]+1e-8)
    assert speeds[-1] == pytest.approx(ctrl.cfg['car_launch_speed'])
    assert max(speeds) <= ctrl.cfg['car_launch_speed']+1e-8
    slow = straight()
    for wp in slow.local_wpnts:
        wp.vx_mps = .1
    assert ctrl.run(z, slow)['speed'] <= .1 + 1e-8
    ctrl.reset()
    assert ctrl.run(z, straight())['speed'] == pytest.approx(speeds[0])
    ctrl.reset()
    z[3] = .49
    out = ctrl.run(z, corner())
    assert .5 < out['speed'] <= z[3] + ctrl.cfg['accel_max']*ctrl.times[0]
    assert out['steer'] == pytest.approx(ctrl.times[0]*out['u'][1])
    # The CAR cap limits the target. Measured overshoot must brake, not fault.
    assert out['reference'][:, 3].max() <= ctrl.cfg['car_speed_max']+1e-8
    ctrl.reset()
    z[3] = ctrl.cfg['car_speed_max']
    fast = straight()
    for wp in fast.local_wpnts:
        wp.vx_mps = z[3]+1.
    out = ctrl.run(z, fast)
    assert out['reference'][:, 3].max() == pytest.approx(ctrl.cfg['car_speed_max'])
    ctrl.reset()
    z[3] = ctrl.cfg['car_speed_max']+.2
    assert 0. < ctrl.run(z, straight())['speed'] <= ctrl.cfg['car_speed_max']


def test_car_target_uses_driver_limit(tmp_path):
    car = tmp_path / 'CAR'
    car.mkdir()
    config = car / 'vehicle_config.yaml'
    config.write_text('vesc/**:\n  ros__parameters:\n    speed_max: 2100.0\n'
                      '    speed_to_erpm_gain: 4000.0\n    speed_to_erpm_offset: 100.0\n')
    ctrl = Control(load_vehicle('jsnd_car'), stack_config=tmp_path, hardware=True)
    assert ctrl.target_max == pytest.approx(.5)
    z = np.zeros(7)
    z[3] = .49
    result = ctrl.run(z, straight())
    assert result['speed'] <= .5
    assert result['reference'][:, 3].max() == pytest.approx(.5)
    config.write_text(config.read_text().replace('4000.0', '0.0'))
    with pytest.raises(ValueError, match='VESC'):
        Control(load_vehicle('jsnd_car'), stack_config=tmp_path, hardware=True)
