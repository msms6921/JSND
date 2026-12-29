"""Entry points for ./lsh record, analyze, identify, train and evaluate."""

import argparse
import csv
import hashlib
import json
import os
from pathlib import Path
import sys

from .steps import LEVELS, ROLES, preview, review
from .recorder import DATA, SHADOW, MUX, REQUIRED, parameters, record, save


def resolve(name, base):
    raw = base / 'raw'
    if name:
        path = Path(name).expanduser()
        if not path.exists() and path.name == name:
            path = raw / name
        path = path.resolve()
    else:
        choices = sorted(raw.glob('*/manifest.json'), reverse=True)
        path = next(
            (p.parent for p in choices if json.loads(p.read_text()).get('status') == 'complete'), None
        )
        if path is None:
            raise ValueError('완료된 기록이 없습니다. 세션 또는 ROS 2 bag 경로를 지정하세요.')
    if path.is_file() and path.name == 'metadata.yaml':
        path = path.parent
    bag = path / 'bag' if (path / 'bag').is_dir() else path
    if not (bag.is_dir() or (bag.is_file() and bag.suffix in ('.mcap', '.db3'))):
        raise ValueError(f'세션 또는 ROS 2 bag을 찾을 수 없습니다. {path}')
    manifest = bag.parent / 'manifest.json'
    meta = json.loads(manifest.read_text()) if bag.name == 'bag' and manifest.exists() else {}
    if meta.get('status') == 'recording':
        raise ValueError('녹화가 끝나지 않았습니다.')
    tag = bag.parent.name if meta else bag.stem
    if bag.parent.parent != raw or not meta:
        tag += '-' + hashlib.sha256(str(bag).encode()).hexdigest()[:10]
    return bag, meta, base / 'reports' / tag


def csvfile(file, keys, rows):
    with file.open('w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(keys)
        writer.writerows(rows)


def fit(mode, data, summary, cfg, out, source):
    import numpy as np
    from .fit import FEATURES, OUTPUTS, evaluate, examples, identify, load_gp, split, train_gp

    ids = np.flatnonzero(data['use'])
    start = summary['start_ns']
    end = start + round(summary['duration_s'] * 1e9)
    model = Path(source) if source else out / 'gp.npz'
    if mode in ('identify', 'train'):
        tr, te = split(data)
        motor = identify(data, tr)
        pred = data['vx'][te] + motor['gain'] * (
            data['motor_mps'][te - motor['delay_ticks']] - data['vx'][te]
        )
        result = dict(**motor, holdout_rmse_mps=float(np.mean((pred - data['vx'][te + 1]) ** 2) ** 0.5))
        summary['motor'] = result
        save(out / 'motor.json', result)
        if mode == 'identify':
            return
        x, y, _ = examples(data, tr, motor, cfg)
        idx = train_gp(
            x,
            y,
            model,
            dict(
                motor=result,
                config=cfg,
                start_ns=start,
                end_ns=end,
                test_start_ns=int(data['stamp_ns'][te[0]]),
                state_source=summary['state_source'],
                session=summary['session'],
            ),
        )
        csvfile(
            out / 'training.csv',
            ['stamp_ns', *FEATURES, 'dvx', 'dvy_proxy', 'dr'],
            zip(data['stamp_ns'][tr[idx]], *x[idx].T, *y[idx].T),
        )
    if not model.is_file():
        raise ValueError('저장된 모델이 없습니다. ./lsh train 또는 --model 경로를 사용하세요.')
    meta, weights = load_gp(model)
    if cfg != meta['config'] or summary['state_source'] != meta['state_source']:
        raise ValueError('모델의 차량 설정 또는 상태 출처와 평가 세션이 다릅니다.')
    if start == meta['start_ns'] and end == meta['end_ns']:
        te = ids[data['stamp_ns'][ids] >= meta['test_start_ns']]
        kind = 'holdout'
    elif end < meta['start_ns'] or start > meta['end_ns']:
        te = ids
        kind = 'independent'
    else:
        raise ValueError('학습 기록과 일부 시간이 겹쳐 독립 평가에서 제외했습니다.')
    if len(te) < 30:
        raise ValueError('평가할 유효 전이 30개 미만')
    motor = meta['motor']
    pred_v = data['vx'][te] + motor['gain'] * (
        data['motor_mps'][te - motor['delay_ticks']] - data['vx'][te]
    )
    summary['motor'] = dict(
        motor, evaluation_rmse_mps=float(np.mean((pred_v - data['vx'][te + 1]) ** 2) ** 0.5)
    )
    x, y, pred = examples(data, te, meta['motor'], meta['config'])
    metrics, delta, sigma = evaluate(x, y, weights)
    summary['gp'] = dict(
        model=str(model),
        source=meta['session'],
        points=meta['n'],
        excluded=meta['outliers'],
        test_n=len(te),
        split=kind,
        metrics=metrics,
    )
    table = [
        data['stamp_ns'][te],
        data['time_s'][te],
        *x.T,
        *(pred + y).T,
        *pred.T,
        *y.T,
        *(pred + delta).T,
        *sigma.T,
    ]
    names = ['stamp_ns', 'time_s', *meta['features']] + [
        label + '_' + k for label in ('next', 'nominal', 'residual', 'gp', 'sigma') for k in OUTPUTS
    ]
    csvfile(out / 'evaluation.csv', names, zip(*table))


def process(mode, name=None, model=None, base=DATA):
    from .align import align
    from .bag import read, controller
    from .report import render

    bag, meta, out = resolve(name, base)
    if mode in ('identify', 'train') and (meta.get('speed_plan') or {}).get('role') == 'validation':
        raise ValueError('검증용 주행은 식별이나 학습에 사용하지 않습니다.')
    if model:
        out = out / ('evaluate-' + hashlib.sha256(Path(model).read_bytes()).hexdigest()[:10])
    out.mkdir(exist_ok=True, parents=True)
    rows, messages, summary = read(bag)
    cfg = meta.get('parameters') or parameters()
    summary.update(
        session=bag.parent.name if meta else bag.name,
        bag=str(bag),
        stage=mode,
        metadata={k: meta.get(k) for k in ('label', 'notes', 'map', 'git', 'dirty', 'status')},
        config_source='manifest' if meta.get('parameters') else 'current workspace',
        missing=[k for k in REQUIRED if not rows[k]],
    )
    for label, prefix in (('controller', ''), ('shadow', SHADOW)):
        summary[label], errors = controller(
            messages, rows[MUX], prefix, cfg['controller']['timeout_ms']
        )
        csvfile(
            out / (label + '_residuals.csv'), ['command_ns', 'mux_match', 'dvx', 'dvy', 'dr'], errors
        )
    data = align(rows, summary, cfg)
    if mode == 'step-report' or meta.get('speed_plan'):
        result = review(rows, data, summary, out, meta.get('speed_plan'))
        if mode == 'step-report':
            return result
        summary['speed_steps'] = result
    csvfile(out / 'aligned.csv', data.keys(), zip(*data.values()))
    error = None
    if mode != 'analyze':
        try:
            if meta.get('status') == 'incomplete':
                raise ValueError('불완전한 세션은 분석만 가능합니다.')
            fit(mode, data, summary, cfg, out, model)
        except (ValueError, OSError, KeyError) as exc:
            error = str(exc)
            summary['error'] = error
    save(out / 'summary.json', summary)
    render(out, summary, data)
    print(f'{summary["duration_s"]:.1f}초, 유효 전이 {summary["usable"]}/{summary["grid"]}')
    if summary['missing']:
        print('누락', ', '.join(summary['missing']))
    if 'motor' in summary:
        m = summary['motor']
        print(f'속도 응답 지연 {m["delay_s"]:.3f} s, 시정수 {m["tau_s"]:.3f} s')
    if 'gp' in summary:
        for k, v in summary['gp']['metrics'].items():
            print(f'{k} RMSE  {v["nominal_rmse"]:.6f} → {v["gp_rmse"]:.6f}')
        print('모델', summary['gp']['model'])
    print('보고서', out / 'report.html')
    if error:
        raise ValueError(error)
    return summary


def main():
    parser = argparse.ArgumentParser(prog='./lsh')
    sub = parser.add_subparsers(dest='mode', required=True)
    rec = sub.add_parser('record', help='MCAP 기록 후 자동 분석')
    rec.add_argument('--duration', type=float, help='기록 시간(초), 생략 시 Ctrl+C까지')
    rec.add_argument('--label', default='run')
    rec.add_argument('--map', default='', help='기록용 지도 이름')
    rec.add_argument('--notes', default='')
    rec.add_argument('--no-analyze', action='store_true', help='종료 직후 분석 생략')
    rec.add_argument('--level', type=int, choices=range(1, len(LEVELS)+1), help='기록용 단계')
    rec.add_argument('--role', choices=ROLES, help='분석용 또는 검증용')
    pad = sub.add_parser('step-preview', help='F710 입력만 확인')
    pad.add_argument('--duration', type=float, default=60.)
    for name in ('step-report', 'analyze', 'identify', 'train', 'evaluate'):
        cmd = sub.add_parser(name)
        cmd.add_argument(
            'session', nargs='?', help='세션 이름 또는 ROS 2 bag 경로. 기본은 최근 완료 세션'
        )
        if name == 'evaluate':
            cmd.add_argument('--model', help='다른 주행 세션에서 학습한 gp.npz')
    args = parser.parse_args()
    if args.mode == 'step-preview':
        preview(args.duration)
        return
    if args.mode == 'record':
        if (args.level is None) != (args.role is None):
            parser.error('--level과 --role을 함께 지정하세요.')
        if args.level is not None:
            args.speed_plan = dict(level=args.level, target_mps=LEVELS[args.level-1], role=args.role)
            if args.label == 'run':
                args.label = f'step{args.level}_{args.role}'
            print('기록용 분류입니다. 차량 속도는 바뀌지 않습니다.', args.speed_plan)
        path = record(args)
        if not args.no_analyze:
            os.nice(10)
            process('analyze', path)
    else:
        process(args.mode, args.session, getattr(args, 'model', None))


if __name__ == '__main__':
    try:
        main()
    except (ValueError, RuntimeError, OSError, KeyError) as exc:
        print('처리 실패', exc, file=sys.stderr)
        sys.exit(1)
