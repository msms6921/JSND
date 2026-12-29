"""Run with ./lsh paper test. Requires no ROS nodes or ETH downloads."""
import unittest

import future_fstrings
import casadi as ca
import numpy as np
from numpy.testing import assert_allclose

future_fstrings.register()
from .data import Track
from .gp import POWER, VelocityGP
from .model import Car, BD, N, dynamics, errors, step_function, weights
from .solver import Controller, problem


class Formulation(unittest.TestCase):
    def test_dimensions_and_horizon(self):
        ocp = problem(Car(), .033, .16)
        self.assertEqual((ocp.dims.nx, ocp.dims.nu, ocp.dims.N), (9, 3, 40))
        self.assertEqual(ocp.dims.ny_e, 0)
        self.assertAlmostEqual(ocp.solver_options.tf, 1.32)
        self.assertEqual(ocp.solver_options.nlp_solver_type, 'SQP_RTI')
        self.assertTrue((ocp.solver_options.sim_method_num_steps == 3).all())
        self.assertTrue((ocp.solver_options.sim_method_num_stages == 4).all())
        self.assertEqual(ocp.zoro_description.idx_lbx_t, list(range(9)))
        self.assertEqual(ocp.zoro_description.idx_uh_t, [0])

    def test_cost(self):
        state = ca.DM([2., 1., .1, 1., .2, .3, .5, .1, 2.4])
        ec, el = errors(state, ca.DM([1., .5, 0., 1.]))
        assert_allclose([float(ec), float(el)], [-.5, .4])
        reg = np.array([float(ec), float(el), .3, .4, 2., 1.])
        expected = .5**2 + 200*.4**2 + .1*.3**2 + .3*.4**2 + .2*4 - 2.5*2 + 7.9125
        self.assertAlmostEqual(reg @ weights() @ reg, expected)
        self.assertGreater(np.linalg.eigvalsh(weights()).min(), 0)

    def test_torque_balance(self):
        car = Car()
        state = ca.DM([0., 0., 0., 1., 0., 0., .5, 0., 0.])
        dx = np.array(dynamics(state, ca.DM.zeros(3), car)).ravel()
        expected = ((car.motor[0]-car.motor[1])*.5-sum(car.drag))/car.m
        assert_allclose(dx, [1., 0., 0., expected, 0., 0., 0., 0., 0.])

    def test_track_wrap_and_lap(self):
        track = Track('12_29_3', .12)
        points = track.reference(np.linspace(0., track.length, 500))
        assert_allclose(points[0, :3], points[-1, :3])
        d, laps = track.measure(points)
        self.assertLess(max(d), .001)
        self.assertAlmostEqual(laps, 1.)

    def test_zero_data_and_feature_mapping(self):
        gp = VelocityGP()
        mean, jac = gp.value_and_jacobian(np.ones((40, 12)))
        assert_allclose(mean, 0)
        assert_allclose(jac, 0)
        assert_allclose(gp.current_variance, np.tile(POWER, (40, 1)))
        assert_allclose(BD @ np.arange(1., 4.), [0., 0., 0., 1., 2., 3., 0., 0., 0.])

    def test_gp_jacobian_and_variance(self):
        rng = np.random.default_rng(42)
        gp = VelocityGP()
        gp.fit(rng.normal(size=(40, 5)), rng.normal(size=(40, 3))*.02)
        y = rng.normal(size=(2, 12))
        _, jac = gp.value_and_jacobian(y)
        self.assertTrue(((gp.current_variance >= 0) & (gp.current_variance < POWER)).all())
        for k in range(12):
            h = np.eye(12)[k]*1e-5
            a = gp.value_and_jacobian(y+h)[0]
            b = gp.value_and_jacobian(y-h)[0]
            assert_allclose((a-b).T/2e-5, jac[:, :, k], atol=1e-7)

    def test_online_window(self):
        gp = VelocityGP()
        for i in range(103):
            gp.append(np.full(5, i), np.full(3, .1))
        self.assertEqual(gp.features.shape, (100, 5))
        self.assertEqual(gp.features[0, 0], 3)

    def test_rti_and_erk(self):
        track = Track('12_29_3', .12)
        car = Car().nominal()
        ctrl = Controller(car, .033, track, VelocityGP())
        x = np.r_[track.reference(np.array([0.]))[0, :3], .5, 0., 0., .5, 0., 0.]
        u = ctrl.solve(x)
        self.assertTrue((u >= [-.70001, -4.00001, -.00001]).all())
        self.assertTrue((u <= [.70001, 4.00001, 10.00001]).all())
        cov = ctrl.mpc.covariances_array.reshape(N+1, 9, 9)
        self.assertGreater(cov[1, 3, 3], POWER[0])
        self.assertLess(ctrl.solver.constraints_get(2, 'uh')[0], track.limit)
        nxt = step_function(car, .033)
        action = np.array([.2, -.1, 1.2])
        simul = ctrl.mpc.sim_solver.simulate(x=x, u=action, p=np.zeros(4))
        expected = np.asarray(nxt(x, action)).ravel()
        assert_allclose(simul, expected, atol=1e-10)
        assert_allclose(expected[6:], x[6:] + .033*action)
