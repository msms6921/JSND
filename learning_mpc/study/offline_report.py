"""Report for the frozen four-drive experiment, rendered locally."""

import csv
import json
from .report import table

SPLITS = {'low_test': '수동 저속 전체', 'pp_test': 'PP 25~30랩', 'pooled': '검증 전체'}
MODES = {'prior': '기존 제어기', 'raw': 'GP 전체 적용', 'blend': '저속 보정 제한'}


def render(out, s, integration):
    def get(name):
        return json.loads((out / name).read_text())

    raw, blend = get('rollouts.json'), get('blend_rollouts.json')
    motor = s['motor']
    parts = [
        """<!doctype html><html lang="ko"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>JSND · 400표본 GP 검증</title>
<style>
body{font:16px/1.65 system-ui,sans-serif;color:#172f41;background:#f3f7f8;max-width:1100px;margin:auto;padding:3vw}
h1,h2{line-height:1.3;letter-spacing:-.04em}h2{margin-top:2em}
header{background:#103950;color:white;padding:2em;border-radius:14px}header b{color:#7ae3c8}
div{overflow:auto;border-radius:8px}table{width:100%;background:white;font-variant-numeric:tabular-nums;border-collapse:collapse}
td,th{padding:.55em .8em;text-align:right;white-space:nowrap;border-bottom:1px solid #dae6e9}
td:first-child,th:first-child{text-align:left}th{background:#d8e9ed}a{color:#096474}
aside{padding:1em;background:#fff1db;border-left:4px solid #bd5809;margin:1em 0}
small{overflow-wrap:anywhere}li{margin:.5em 0}
</style><header><b>JSND_lsh &nbsp; / &nbsp; 12_29_3 &nbsp; / &nbsp; 2026.12.30</b>
<h1>400개 표본으로 학습한 GP가 차량 예측을 개선했는가?</h1>
PP 후반부의 40단계 예측은 개선됐다. 저속 수동 구간에서는 GP를 그대로 쓰면 회전 예측이 악화됐다.</header>
<aside><strong>오프라인 실험 전용</strong> · 저속 보정 제한은 첫 검증 결과를 본 뒤 추가한 가설이다.
별도의 주행으로 재검증해야 한다. 실제 주행 제어기에는 적용하지 않았다.</aside>
<h2>1. 기록과 검증 구간</h2>
<p>완료된 주행 기록 4개를 30 Hz에 맞췄다. 정지 및 위치 설정 기록 7개는 제외했다.
EKF 상태는 보간하고 명령은 해당 시점까지 수신한 값만 사용했다. 결측·제동·고장·명령 불일치 등을 검사하고
이전 6틱과 다음 1틱이 유효한 전진 구간을 남겼다. 표의 후보는 이 검사와 30랩 제한을 적용한 뒤의 수다.</p>"""
    ]
    rows = []
    for key, d in s['sources'].items():
        rows.append(
            [
                d['name'].split('_', 3)[-1],
                d['grid'],
                d['base'],
                d['events_removed'],
                d['boundary_removed'],
                d['train_n'],
                d['test_n'],
                s['selected'][key],
            ]
        )
    parts.append(
        table(
            ['기록', '전체 틱', '후보', '이벤트 제외', '경계 제외', '학습 후보', '검증', 'GP 표본'],
            rows,
        )
    )
    parts.append(f"""<p>전류 절댓값 50 A 이상과 전진 명령 중 한 프레임 0 명령의 전후 0.5초를 제외했다.
PP 1~24랩을 학습에, 25~30랩을 검증에 썼다. 첫 랩 시작은 종료 시각과 랩 소요 시간으로 추산했다.
분할 경계 양쪽 0.5초를 비웠다. 첫 저속 주행 전체는 별도 검증용이다.
학습 후보 {s['train_n']:,}개로만 지연과 속도 응답을 맞췄고, 잔차 이상치 {s['outliers']}개를 제외한 후
시드 42로 {s['samples']}개를 중복 없이 뽑아 RBF GP를 학습했다.</p>
<p>속도 응답 이득은 틱당 {motor['gain']:.5f}, 시정수는 {motor['tau_s']:.3f}초다.
속도 지연이 탐색 하한인 0틱에 걸려 실제 지연은 미확정이다.
조향 명령 에코의 유효 지연은 {motor['steer_lag_s'] * 1000:.0f} ms다.
질량·관성·타이어는 차량 설정을 유지했다. 실제 토크와 바퀴 조향각은 미측정이며,
횡속도는 뒤축 거리 × 요레이트로 추정해 독립 검증이 불가능하다.</p>
<h2>2. 한 단계 예측</h2><p>약 33 ms 뒤 EKF 추정값과의 RMSE다. 단위는 종속도 m/s, 요레이트 rad/s이며 작을수록 좋다.
유지는 직전 측정값을 그대로 예측에 쓴 경우다. 검증 전체는 각 전이에 같은 가중치를 준다.</p>""")
    rows = []
    for split, name in SPLITS.items():
        m = s['metrics'][split]
        rows.append(
            [
                name,
                m['n'],
                *[m[k][v] for v in ('vx', 'r') for k in ('persistence', 'nominal', 'gp')],
            ]
        )
    parts.append(
        table(['검증', '표본', '속도 유지', '기본', 'GP', '회전 유지', '기본', 'GP'], rows)
    )
    parts.append("""<p>전체 요레이트에서 유지 예측이 GP보다 정확하다. 한 단계 개선율만으로 제어 성능을 판단하기 어렵다.</p>
<h2>3. 연속 예측에서의 오차 누적</h2>
<p>각 시작점에서만 관측 상태를 주고 이후에는 기록된 속도 명령과 지연된 서보 에코를 넣었다.
각 단계에서 예측 속도로 구동 요구량을 다시 계산했다. 유효한 연속 기록만 비교하므로 긴 예측일수록 표본 수가 줄어든다.
구간이 서로 겹쳐 독립 시행 횟수로 해석할 수 없다. MPCC가 새로 생성하는 명령을 검증하는 시험과도 구별해야 한다.</p>""")
    rows = []
    for split in raw:
        for n, d in raw[split].items():
            b = blend[split][n]['gp']
            rows.append(
                [
                    SPLITS[split],
                    n,
                    d['n'],
                    *[val for v in ('vx', 'r') for val in (d['nominal'][v], d['gp'][v], b[v])],
                ]
            )
    parts.append(
        table(['검증', '단계', '표본', '속도 기본', 'GP', '제한', '회전 기본', 'GP', '제한'], rows)
    )
    lo, hi = integration['blend_range']
    parts.append(f"""<h2>4. L4acados GP-MPCC 지도 검사</h2>
<p>12_29_3 경로의 각 지점에서 별도로 초기화해 40단계 계획을 한 번 계산했다.
제한 버전은 차량 모델의 저속 기준 {lo:g} m/s 이하에서 GP 평균을 0으로 두고 {hi:g} m/s까지 매끄럽게 늘렸다.
GP 분산과 안전 검사는 유지했다. 보정 평균과 미분을 솔버에 전달하고 최적화 결과를 비선형 모델로 다시 적분했다.
구동 입력은 계획된 순가속도와 조향 상태여서 기록에서 추정한 입력과 차이가 있다.
기존 제어기는 원래 불확실성 설정을 사용한다.</p>""")
    rows = []
    for mode, label in MODES.items():
        for speed, r in integration[mode]['map_checks'].items():
            rows.append(
                [
                    label,
                    speed,
                    f'{r["accepted"]} / {r["poses"]}',
                    round(r['p50_ms'], 2),
                    round(r['p99_ms'], 2),
                    r['deadline_misses'],
                    ' · '.join(f'{reason} ({count})' for reason, count in r['rejected'].items())
                    or '—',
                ]
            )
    parts.append(
        table(
            [
                '방식',
                '초기 m/s',
                '통과',
                '중앙 ms',
                '99% ms',
                f'{integration["deadline_ms"]:g} ms 초과',
                '거부 사유',
            ],
            rows,
        )
    )
    parts.append("""<p>마감 초과 횟수는 거부 사유와 중복될 수 있다. 센서 지연과 연속 제어가 없는 정적 시험이며, 랩 완주와 실제 주행 안전성은 미검증이다.</p>
<h2>5. 다음에 필요한 데이터</h2><p>구간은 하한을 포함하고 상한을 제외한다.</p>""")
    c = s['coverage']
    parts.append(
        table(
            ['실측 속도 구간 (m/s)', '학습 후보', 'GP 표본', '검증'],
            [
                [f'{a:g} ~ {b:g}', *values]
                for a, b, *values in zip(
                    c['edges'], c['edges'][1:], c['train'], c['selected'], c['test']
                )
            ],
        )
    )
    with (out / 'groups.csv').open() as f:
        groups = [g for g in csv.DictReader(f) if g['split'] == 'pp_test']
    parts.append(
        '<p>PP 검증 구간의 한 단계 요레이트 오차가 큰 조건이다. 조건은 서로 겹칠 수 있다.</p>'
    )
    labels = {
        'turn_transition': '조향 변화 0.1초에 0.06 rad 초과',
        'speed_1_2': '1~2 m/s',
        'negative': '음의 조향 −0.1 rad 미만',
        'positive': '양의 조향 0.1 rad 초과',
    }
    parts.append(
        table(
            ['조건', '표본', '기본 rad/s', 'GP rad/s'],
            [
                [labels[g['group']], g['n'], float(g['nominal_r']), float(g['gp_r'])]
                for g in sorted(groups, key=lambda g: -float(g['gp_r']))
                if g['group'] in labels
            ],
        )
    )
    parts.append("""<ol><li>0.9~1.2 m/s 부근의 속도 유지와 가감속을 별도 기록으로 확보한다. 속도 명령·eRPM·전류·제동·EKF 시각을 함께 대조한다.</li>
<li>같은 속도에서 양방향 조향 전환과 코너 진입·탈출을 비교한다. 특히 음의 조향 표본을 보완한다.</li>
<li>제동·전류 급증 구간의 원인을 먼저 확인한다. 가능하면 실제 조향각과 외부 기준 위치·속도를 동기화한다.
새 검증 주행은 재학습에 섞지 않는다.</li></ol><h2>결과 파일</h2>""")
    files = [
        'summary.json',
        'sources.json',
        'motor.json',
        'model_metadata.json',
        'training.csv',
        'predictions.csv',
        'groups.csv',
        'gp.npz',
        'aligned.npz',
        'rollouts.json',
        'blend_rollouts.json',
        'integration.json',
        *[k + '_map_checks.csv' for k in MODES],
    ]
    parts.append(' &nbsp; '.join(f'<a href="{f}">{f}</a>' for f in files))
    parts.append(f'<p><small>GP SHA256 · {s["model_sha256"]}</small></p></html>')
    (out / 'report.html').write_text('\n'.join(parts), encoding='utf-8')
