"""Closed-loop, no ROS publishing and no real-time scheduling."""
import argparse
import json
from time import perf_counter

import future_fstrings
import numpy as np

future_fstrings.register()  # acados v0.5.1 source encoding, isolated pip --target.
from .data import ROOT, Track, train
from .gp import VelocityGP
from .model import Car, N, STATES, INPUTS, step_function
from .solver import Controller


def simulate(args):
    dt = .033 if args.clock == 'paper' else .033333
    plant = Car()
    car = plant if args.mode == 'exact' else plant.nominal()
    track = Track(args.track, plant.width)
    gp = None if args.mode in ('exact', 'nominal') else VelocityGP()
    nominal_step = step_function(car, dt)
    plant_step = step_function(plant, dt)
    validation = train(gp, nominal_step, dt) if args.mode == 'offline' else None
    if validation:
        print(validation, flush=True)
    ctrl = Controller(car, dt, track, gp, args.vx_max)
    states = np.zeros((args.steps+1, 9))
    states[0, :3] = track.reference(np.array([0.]))[0, :3]
    states[0, [3, 6]] = .5
    actions = np.empty((args.steps, 3))
    ms = np.empty(args.steps)
    # CRS initializes the trajectory before timing the single-iteration RTI loop.
    init_start = perf_counter()
    for _ in range(200):
        ctrl.solve(states[0])
    init_s = perf_counter()-init_start
    for i in range(args.steps):
        x = states[i]
        start = perf_counter()
        try:
            u = ctrl.solve(x)
        except Exception as exc:
            raise RuntimeError(f'{args.mode} failed at step {i}, state={x}') from exc
        elapsed = perf_counter()-start
        actions[i] = u
        states[i+1] = np.asarray(plant_step(x, u)).ravel()
        if not np.isfinite(states[i+1]).all():
            raise RuntimeError(f'Non-finite plant state at step {i}')
        if args.mode == 'online':
            start = perf_counter()
            observed = states[i+1, 3:6] - np.asarray(nominal_step(x, u)).ravel()[3:6]
            gp.append(x[3:8], observed)
            elapsed += perf_counter()-start
        ms[i] = 1.e3*elapsed
        if i % 300 == 299:
            print(f'{i+1} steps, vx={states[i+1,3]:.3f}, theta={states[i+1,8]:.2f}')
    distances, laps = track.measure(states)
    distances = distances[1:]
    if gp is not None:
        cov = ctrl.mpc.covariances_array.reshape(N+1, 9, 9)
        if not np.isfinite(cov).all() or cov[1, 3, 3] <= 0:
            raise RuntimeError('Invalid zoRO covariance propagation')
    result = dict(mode=args.mode, track=args.track, vehicle='CRS 1:24', steps=args.steps,
                  dt=dt, horizon_s=dt*N, clock=args.clock, init_s=init_s, simulation_s=dt*args.steps,
                  vx_max=args.vx_max,
                  data_points=len(gp.features) if gp else 0, validation=validation,
                  laps=float(laps), track_length_m=float(track.length),
                  mean_vx=float(states[:, 3].mean()), max_error_m=float(distances.max()),
                  soft_limit_m=float(track.limit), clearance_m=float(track.clearance),
                  soft_exceedances=int((distances>track.limit).sum()),
                  clearance_exceedances=int((distances>track.clearance).sum()),
                  median_ms=float(np.median(ms)), p99_ms=float(np.percentile(ms, 99)),
                  max_ms=float(ms.max()), over_budget=int((ms > dt*1000).sum()))
    out = ROOT/'log/paper'
    out.mkdir(exist_ok=True)
    path = out/f'{args.track}_{args.mode}_{args.clock}_{args.steps}'
    if args.vx_max != 3.2:
        path = path.with_name(path.name + '_vx' + str(args.vx_max).replace('.', 'p'))
    np.savetxt(path.with_suffix('.csv'), np.column_stack((states[1:], actions, distances, ms)),
               header=','.join((*STATES, *INPUTS, 'distance_m', 'controller_ms')), delimiter=',', comments='')
    summary = json.dumps(result, indent=2, allow_nan=False)
    path.with_suffix('.json').write_text(summary+'\n')
    print(summary)
    print(path.with_suffix('.csv'))
    if result['clearance_exceedances']:
        print('WARNING: simulated center exceeded the width-adjusted track limit.')
    return result


def main():
    parser = argparse.ArgumentParser(prog='./lsh paper', description='L4acados offline closed-loop experiment')
    parser.add_argument('--track', choices=['eth', '12_29_3'], default='eth')
    parser.add_argument('--steps', type=int, default=3000)
    parser.add_argument('--mode', choices=['nominal', 'exact', 'prior', 'offline', 'online'], default='online')
    parser.add_argument('--clock', choices=['paper', 'crs'], default='paper')
    parser.add_argument('--vx-max', type=float, help='Soft vx bound in m/s (ETH 3.2, 12_29_3 1.6)')
    args = parser.parse_args()
    if args.vx_max is None:
        args.vx_max = 3.2 if args.track == 'eth' else 1.6
    if not .5 <= args.vx_max <= 3.2:
        parser.error('vx-max must be between 0.5 and 3.2')
    if not 1 <= args.steps <= 3000:
        parser.error('steps must be between 1 and 3000')
    simulate(args)


if __name__ == '__main__':
    main()
