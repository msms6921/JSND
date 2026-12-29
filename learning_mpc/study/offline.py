"""Frozen JSND four-drive experiment. Reads completed MCAPs, no live ROS graph."""

import csv
import hashlib
import json
import numpy as np

from .align import align, HISTORY, DT
from .bag import read
from .fit import FEATURES, OUTPUTS, evaluate, examples, identify, train_gp, load_gp
from .recorder import CORE, DATA, EKF, LAP, MUX, REQUIRED, save

RUNS = {
    'low_test': '20261230_004151_729473_manual_low',
    'steering': '20261230_004843_303003_variable_low',
    'variation': '20261230_005217_429539_speed_variation',
    'pp': '20261230_011429_221547_pp_12_29_3',
}
OUT = DATA / 'reports/jsnd_offline_20261230'
TESTS = ('low_test', 'pp_test')
PAD_NS = 500_000_000


def write_csv(path, names, rows):
    with path.open('w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(names)
        writer.writerows(rows)


def lap_splits(stamp, records):
    # Work in integer time. Only the first lap start must be inferred.
    items = records[:30]
    if [r[2] for r in items] != list(range(1, 31)):
        raise ValueError('Need consecutive lap markers 1..30')
    bounds = np.array(
        [items[0][0] - round(items[0][3] * 1e9)] + [r[0] for r in items], dtype=np.int64
    )
    if (np.diff(bounds) <= 0).any():
        raise ValueError('Nonmonotone lap markers')
    lap = np.searchsorted(bounds, stamp)
    # Include neither the lag history nor the next state across a split.
    train = (stamp > bounds[0] + PAD_NS) & (stamp < bounds[24] - PAD_NS)
    test = (stamp > bounds[24] + PAD_NS) & (stamp < bounds[30] - PAD_NS)
    return lap, train, test


def near_events(stamp, rows):
    # Look at unresampled VESC and mux streams: a 20 ms glitch can evade a 30 Hz grid.
    events = [ns for ns, _, _, amps, *_ in rows[CORE] if abs(amps) >= 50]
    mux = rows[MUX]
    events += [
        mid[0]
        for a, mid, b in zip(mux, mux[1:], mux[2:])
        if a[2] > 0.3 and mid[2] == 0 and b[2] > 0.3 and 0 < b[0] - a[0] < 100_000_000
    ]
    times = np.sort(np.array(events, dtype=np.int64))
    return np.searchsorted(times, stamp - PAD_NS) < np.searchsorted(
        times, stamp + PAD_NS, side='right'
    )


def prepare(out):
    chunks, sources = [], {}
    cfg = None
    for key, name in RUNS.items():
        p = DATA / 'raw' / name
        manifest = json.loads((p / 'manifest.json').read_text())
        if manifest['status'] != 'complete' or manifest['map'] != '12_29_3':
            raise ValueError(f'Invalid capture: {name}')
        if cfg is None:
            cfg = manifest['parameters']
        if cfg != manifest['parameters']:
            raise ValueError('Changed car configuration')
        rows, _, s = read(p / 'bag')
        if (
            any(not rows[k] for k in REQUIRED)
            or sum(a['n'] for a in s['topics'].values()) != manifest['messages']
        ):
            raise ValueError(f'Incomplete signals: {name}')
        d = align(rows, s, cfg)
        if s['state_source'] != EKF:
            raise ValueError('All four sessions require EKF state')
        stamp = d['stamp_ns']
        good = d['use'].astype(bool)
        lap = np.zeros(len(stamp), int)
        split = np.full(len(stamp), 'train', dtype='<U10')
        if key == 'pp':
            lap, tr, te = lap_splits(stamp, rows[LAP])
            good &= (lap >= 1) & (lap <= 30)
            split[te] = 'pp_test'
            bounded = tr | te
        else:
            bounded = np.ones_like(good)
            if key == 'low_test':
                split[:] = key
        unsafe = near_events(stamp, rows)
        ids = np.flatnonzero(good & bounded & ~unsafe)
        if not len(ids) or ids[0] < HISTORY or ids[-1] + 1 >= len(stamp):
            raise ValueError('Invalid history or next-state window')
        d.update(
            source=np.full(len(stamp), key), lap=lap, split=split, eligible=good & bounded & ~unsafe
        )
        chunks.append(d)
        files = {}
        for raw in sorted((p / 'bag').glob('*.mcap')):
            with raw.open('rb') as f:
                files[raw.name] = hashlib.file_digest(f, 'sha256').hexdigest()
        sources[key] = dict(
            name=name,
            sha256=files,
            messages=manifest['messages'],
            start_ns=s['start_ns'],
            end_ns=int(stamp[-1]),
            grid=s['grid'],
            rejections=s['rejected_by_check'],
            base=int(good.sum()),
            boundary_removed=int(sum(good & ~bounded)),
            events_removed=int(sum(unsafe & good & bounded)),
            kept=len(ids),
            train_n=int(sum(split[ids] == 'train')),
            test_n=int(sum(split[ids] != 'train')),
            fault_messages=s['fault_messages'],
            notes=manifest['notes'],
        )
        print(key, sources[key]['base'], '->', len(ids), 'train', sources[key]['train_n'])
    d = {k: np.concatenate([c[k] for c in chunks]) for k in chunks[0]}
    idx = np.flatnonzero(d['eligible'])
    if np.any(np.diff(d['stamp_ns']) <= 0) or np.any(
        d['source'][idx - HISTORY] != d['source'][idx + 1]
    ):
        raise ValueError('Sessions overlap or a transition crosses sessions')
    tr = idx[d['split'][idx] == 'train']
    te = idx[d['split'][idx] != 'train']
    if np.intersect1d(
        (tr[:, None] + np.arange(-HISTORY, 2)), (te[:, None] + np.arange(-HISTORY, 2))
    ).size:
        raise ValueError('Shared history or labels')
    save(out / 'sources.json', sources)
    np.savez_compressed(out / 'aligned.npz', **d)
    return d, idx, cfg, sources


def calibrate(d, tr, cfg):
    motor = identify(d, tr)
    # Choose effective echo lag by nominal yaw prediction on training data only.
    ctrl = cfg['controller']
    scores = []
    for ticks in range(HISTORY + 1):
        local = dict(cfg, controller=dict(ctrl, steer_delay=ticks * DT))
        _, res, _ = examples(d, tr, motor, local)
        scores.append(float(np.sqrt(np.mean(res[:, 2] ** 2))))
    best = int(np.argmin(scores))
    motor.update(
        steer_lag_ticks=best,
        steer_lag_s=best * DT,
        steer_grid_rmse=scores,
        steer_search_edge=best in (0, HISTORY),
    )
    return motor


def rmse(a):
    return np.sqrt(np.mean(np.square(a), axis=0))


def score(err, delta, observed, x, mask):
    vals = {}
    for k, e in [('persistence', observed - x[:, :3]), ('nominal', err), ('gp', err - delta)]:
        vals[k] = dict(zip(OUTPUTS, rmse(e[mask]).tolist()))
    return dict(n=int(sum(mask)), **vals)


def breakdown(d, idx, x, observed, err, delta):
    src = d['split'][idx]
    metrics = {}
    groups = []
    for name in (*TESTS, 'pooled'):
        mask = (src != 'train') if name == 'pooled' else (src == name)
        if not mask.any():
            raise ValueError('Empty evaluation set')
        metrics[name] = score(err, delta, observed, x, mask)
        print(name, metrics[name])
        if name == 'pooled':
            continue
        for label, cond in [
            ('all', np.ones(len(x), bool)),
            ('straight', abs(x[:, 4]) < 0.04),
            ('positive', x[:, 4] > 0.1),
            ('negative', x[:, 4] < -0.1),
            ('turn_transition', abs(d['delta_rad'][idx] - d['delta_rad'][idx - 3]) > 0.06),
            ('effort_clipped', abs(x[:, 3] - 1) < 1e-6),
            ('speed_0_1', x[:, 0] < 1),
            ('speed_1_2', (x[:, 0] >= 1) & (x[:, 0] < 2)),
            ('speed_2_3', (x[:, 0] >= 2) & (x[:, 0] < 3)),
            ('speed_3_4', (x[:, 0] >= 3) & (x[:, 0] < 4)),
            ('speed_4_plus', x[:, 0] >= 4),
        ]:
            ids = mask & cond
            if ids.any():
                vals = score(err, delta, observed, x, ids)
                groups.append(
                    [
                        name,
                        label,
                        vals['n'],
                        *[vals[k][y] for k in ('persistence', 'nominal', 'gp') for y in OUTPUTS],
                    ]
                )
    return metrics, groups


def train(out=OUT):
    out.mkdir(parents=True, exist_ok=True)
    d, idx, cfg, sources = prepare(out)
    tr = d['split'][idx] == 'train'
    motor = calibrate(d, idx[tr], cfg)
    print('speed and steering', motor)
    save(out / 'motor.json', motor)
    calibrated = dict(cfg, controller=dict(cfg['controller'], steer_delay=motor['steer_lag_s']))
    x, err, pred = examples(d, idx, motor, calibrated)
    observed = pred + err
    model = out / 'gp.npz'
    meta = dict(
        session=out.name,
        config=cfg,
        motor=motor,
        state_source=EKF,
        start_ns=int(d['stamp_ns'][0]),
        end_ns=int(d['stamp_ns'][-1]),
        experiment='four_drives',
        seed=42,
        train_n=int(sum(tr)),
        training_sources=[RUNS[k] for k in ['steering', 'variation', 'pp']],
        pp_train_laps=[1, 24],
    )
    selected = train_gp(x[tr], err[tr], model, meta)
    keep = np.flatnonzero(tr)[selected]
    if len(np.unique(keep)) != 400 or not tr[keep].all():
        raise ValueError('Expected 400 distinct training samples')
    save(out / 'model_metadata.json', meta)
    meta, w = load_gp(model)
    _, delta, sigma = evaluate(x, err, w)
    metrics, groups = breakdown(d, idx, x, observed, err, delta)
    take = np.zeros(len(idx), int)
    take[keep] = 1
    cols = ['source', 'lap', 'stamp_ns', 'split']
    prefix = [d[k][idx] for k in cols]
    write_csv(
        out / 'training.csv',
        cols + FEATURES + ['dvx', 'dvy_proxy', 'dr'],
        zip(*(a[keep] for a in prefix), *x[keep].T, *err[keep].T),
    )
    names = (
        cols
        + ['selected']
        + FEATURES
        + [p + '_' + k for p in ('next', 'nominal', 'residual', 'gp', 'sigma') for k in OUTPUTS]
    )
    write_csv(
        out / 'predictions.csv',
        names,
        zip(*prefix, take, *x.T, *observed.T, *pred.T, *err.T, *(pred + delta).T, *sigma.T),
    )
    write_csv(
        out / 'groups.csv',
        ['split', 'group', 'n']
        + [a + '_' + b for a in ('persistence', 'nominal', 'gp') for b in OUTPUTS],
        groups,
    )
    bands = [0, 0.7, 0.9, 1.2, 1.4, 2, 3, 4, 5]
    coverage = {'edges': bands}
    for key, mask in [('train', tr), ('selected', take == 1), ('test', ~tr)]:
        coverage[key] = np.histogram(x[mask, 0], bins=bands)[0].tolist()
    summary = dict(
        coverage=coverage,
        sources=sources,
        motor=motor,
        metrics=metrics,
        selected={k: int(sum(d['source'][idx[keep]] == k)) for k in RUNS},
        outliers=meta['outliers'],
        train_n=int(sum(tr)),
        test_n=int(sum(~tr)),
        samples=len(keep),
        model_sha256=hashlib.sha256(model.read_bytes()).hexdigest(),
    )
    save(out / 'summary.json', summary)
    print('saved', out)
    return summary


if __name__ == '__main__':
    train()
