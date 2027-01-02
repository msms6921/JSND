import json

import numpy as np
import pytest

from jsnd_mpc.control import Control
from jsnd_mpc.gpr import CORRECTION_GAIN, ResidualGP, features, fit, signature
from jsnd_mpc.model import step
from jsnd_mpc.train_gpr import interpolate, transitions
from jsnd_mpc.vehicle import load_vehicle


@pytest.mark.parametrize('hardware', [False, True])
def test_residual_model_round_trip_and_native_rollout(hardware, tmp_path):
    vehicle = load_vehicle('jsnd_car' if hardware else 'sim')
    base = Control(vehicle, hardware=hardware)
    key = signature(vehicle, base.cfg, hardware)
    rng = np.random.default_rng(6)
    x = rng.normal([2., 0., 0., 0., 0.], [.4, .15, .1, .06, .3], (144, 5))
    y = np.column_stack((.04*x[:, 4], .05*x[:, 3], .15 + .2*x[:, 3]))
    model = fit(x[:120], y[:120], key)
    mean, std = model.predict(x[120:])
    assert std.shape == mean.shape and np.all(std >= 0)
    assert np.linalg.norm(y[120:] - mean) < np.linalg.norm(y[120:])
    assert not model.predict(np.full(5, 1000.))[0].any()
    artifact = tmp_path/'model.json'
    model.save(artifact)
    with pytest.raises(FileExistsError):
        model.save(artifact)
    loaded = ResidualGP.load(artifact)
    ctrl = Control(vehicle, hardware=hardware, gpr=loaded)

    z = np.array([0., 0., 0., 2., 0., 0., 0.])
    arc = np.arange(0., 10., .1)
    zero = np.zeros_like(arc)
    path = np.column_stack((arc, zero, zero, zero+4., zero, arc, zero+2., zero+2.))
    inputs = np.zeros((len(ctrl.times), 3)).ravel()
    controls, states, *_ = ctrl.solver.assess(z, path, np.zeros(2), inputs, .1)
    for i in (0, len(ctrl.times)-1):
        dt = ctrl.times[i]
        initial, u = states[i], controls[2*i:2*i+2]
        expected = step(initial, u, dt, vehicle)
        period = ctrl.times[0]
        mean, _ = loaded.predict(features(initial, u, period))
        expected[3:6] += CORRECTION_GAIN * min(dt, period) * mean[0]
        np.testing.assert_allclose(states[i+1], expected, atol=1e-10)
    assert states[1, 5] > 0.
    # Exercise the same GP in SQP, where the discrete Jacobian is also evaluated.
    _, solved, *_ = ctrl.solver.solve(z, path, np.zeros(2), inputs, .1)
    assert np.isfinite(solved).all()

    payload = json.loads(artifact.read_text())
    payload['signature']['dt'] = .05
    artifact.write_text(json.dumps(payload))
    with pytest.raises(ValueError, match='different platform, timing, or vehicle'):
        Control(vehicle, hardware=hardware, gpr=ResidualGP.load(artifact))


@pytest.mark.parametrize('hardware', [False, True])
def test_training_uses_observed_states_and_only_mux_confirmed_intervals(hardware):
    from dataclasses import asdict

    vehicle = load_vehicle('jsnd_car' if hardware else 'sim')
    control = Control(vehicle, hardware=hardware)
    meta = dict(vehicle=asdict(vehicle), config=control.cfg, gym_ground_truth=not hardware)
    base = 2_000_000_000
    period = 25_000_000
    delay = round(control.cfg['steer_delay'] * 1e9) if hardware else 0
    commands = [(base+i*period, base+i*period-1_000_000, 2., .08) for i in range(4)]
    diagnostics = {key: dict(status='feasible', state='GB_TRACK', speed=2., steer=.08, u=[0., 0.])
                   for _, key, *_ in commands}
    diagnostics[commands[1][1]]['steer'] = .09  # mismatch with lower-level command
    diagnostics[commands[2][1]]['at_edge'] = True
    times = np.arange(base-10_000_000, base+3*period+delay, 5_000_000)
    states = np.tile([0., 0., 0., 1.5, 0., 0., .07], (len(times), 1))
    states[:, 5] = (times-base)*1e-9
    row, = transitions(meta, diagnostics, commands, times, states)
    t, x, y, dt = row
    start = interpolate(times, states, t+delay)
    end = interpolate(times, states, t+delay+period)
    assert t == base and dt == .025
    assert x == pytest.approx(features(start, [0., 0.], dt))
    assert y == pytest.approx((end - step(start, [0., 0.], dt, vehicle))[3:6]/dt)
