"""Self-contained Korean report, no network or JavaScript required."""

import base64
from html import escape
from io import BytesIO
import numpy as np


def fmt(x):
    if x is None:
        return '—'
    if isinstance(x, float):
        return f'{x:.5g}'
    return escape(str(x))


def table(labels, rows):
    head = ''.join(f'<th>{fmt(h)}</th>' for h in labels)
    body = ''.join('<tr>' + ''.join(f'<td>{fmt(v)}</td>' for v in row) + '</tr>' for row in rows)
    return f'<div><table><thead><tr>{head}</tr></thead><tbody>{body}</tbody></table></div>'


def plot(d):
    from matplotlib.figure import Figure

    fig = Figure(figsize=(11, 7), layout='constrained')
    grid = fig.add_gridspec(4, 3)
    stride = max(1, len(d['vx']) // 6000)
    t = d['time_s'][::stride]
    traj = fig.add_subplot(grid[:3, 0])
    traj.plot(d['x_m'][::stride], d['y_m'][::stride], lw=1.2, color='#106c70')
    traj.set_aspect('equal', adjustable='datalim')
    traj.set(xlabel='x [m]', ylabel='y [m]', title='Estimated trajectory')
    panels = [
        ('speed [m/s]', ('target_mps', 'vx', 'wheel_mps')),
        ('steer [rad]', ('steer_cmd_rad', 'delta_rad')),
        ('yaw [rad/s]', ('gyro_rad_s', 'r')),
        ('current [A]', ('current_A', 'brake_A')),
    ]
    for i, (unit, fields) in enumerate(panels):
        axis = fig.add_subplot(grid[i, 1:] if i < 3 else grid[i, :])
        for k, color in zip(fields, ['#cb560c', '#006a77', '#8291bb']):
            axis.plot(t, d[k][::stride], label=k, lw=1.25, color=color)
        axis.set_ylabel(unit)
        axis.legend(loc='upper right', fontsize=8, ncol=len(fields), framealpha=0.85)
        axis.grid(color='#e5eded')
        axis.margins(x=0.01)
        if i == 3:
            axis.set_xlabel('time [s]')
    buf = BytesIO()
    fig.savefig(buf, format='png', dpi=115)
    return base64.b64encode(buf.getvalue()).decode('ascii')


def render(out, s, d):
    html = [
        """<!doctype html><html lang="ko"><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>JSND 주행 분석</title><style>
body{margin:auto;padding:30px 4%;max-width:1080px;font:15px/1.6 system-ui;color:#193441;background:#f6f8f8}
h1{font-size:28px;overflow-wrap:anywhere}h2{margin-top:34px;font-size:20px}small{color:#006a77;font-weight:bold;letter-spacing:2px}
div{overflow:auto}img,table{width:100%;border-collapse:collapse;background:white}
td,th{padding:8px 12px;border-bottom:1px solid #dce6e6;text-align:right;white-space:nowrap;font-variant-numeric:tabular-nums}
th{color:white;background:#155361}th:first-child,td:first-child{text-align:left}
aside{background:#fff2db;padding:10px 14px;margin:12px 0;color:#864300}b{color:#006a77}
p{overflow-wrap:anywhere}a{color:#006a77}</style><body><small>JSND　/　VEHICLE DATA</small>""",
        f'<h1>{fmt(s["session"])}</h1>',
    ]
    add = html.append
    meta = s['metadata']
    add(f'<p>{fmt(meta["map"])}　{fmt(meta["notes"])}　설정 출처 {fmt(s["config_source"])}</p>')
    add(
        table(
            ['기록 시간 (s)', '30 Hz 표본', '학습 가능 전이', 'VESC 오류 메시지', '상태 출처'],
            [[s['duration_s'], s['grid'], s['usable'], s['fault_messages'], s['state_source']]],
        )
    )
    if s['missing']:
        add('<aside>누락 토픽　' + fmt(', '.join(s['missing'])) + '</aside>')
    if s['state_source'] == '/vesc/odom':
        add(
            '<aside>EKF가 없어 휠 속도와 IMU 요레이트를 사용합니다. 위치 오차가 누적될 수 있습니다.</aside>'
        )
    if not s['usable'] or s['fault_messages']:
        add('<aside>학습용 데이터와 VESC 상태를 확인하세요.</aside>')
    if s.get('error'):
        add('<aside>' + fmt(s['error']) + '</aside>')
    add(
        '<p>조향은 서보 명령의 환산값입니다. 횡속도는 후륜 무슬립 가정으로 추정한 값입니다. '
        '이 보고서는 실차 안전 또는 주행 성능을 인증하지 않습니다.</p>'
    )
    if s['usable'] and s['usable'] < 150:
        add('<aside>유효 전이 150개 미만입니다. 식별 및 학습에는 추가 데이터가 필요합니다.</aside>')
    if 'motor' in s:
        m = s['motor']
        add('<h2>속도 응답 식별</h2>')
        add(
            table(
                [
                    '학습 전이',
                    '지연 (s)',
                    '시정수 (s)',
                    '이득 / tick',
                    '학습 RMSE (m/s)',
                    '평가 RMSE (m/s)',
                ],
                [
                    [m[k] for k in ['train_n', 'delay_s', 'tau_s', 'gain', 'train_rmse_mps']]
                    + [m.get('evaluation_rmse_mps', m.get('holdout_rmse_mps'))]
                ],
            )
        )
        if m['delay_search_edge']:
            add('<aside>지연 추정치가 탐색 범위 끝에 있습니다. 다른 주행으로 재확인하세요.</aside>')
    if 'gp' in s:
        gp = s['gp']
        split = '별도 주행' if gp['split'] == 'independent' else '시간순 보류 구간'
        add(
            f'<h2>GP 한 단계 예측　/　{split}</h2><p>학습 {gp["points"]}개 · 이상치 제외 {gp["excluded"]}개 · 평가 {gp["test_n"]}개</p>'
        )
        add(
            table(
                [
                    '항목',
                    '기본 RMSE',
                    'GP RMSE',
                    '기본 |오차| P95',
                    'GP |오차| P95',
                    '1σ 이내 비율',
                    'RMSE',
                ],
                [
                    [
                        k,
                        *[
                            v[q]
                            for q in [
                                'nominal_rmse',
                                'gp_rmse',
                                'nominal_p95',
                                'gp_p95',
                                'within_1sigma',
                            ]
                        ],
                        '감소' if v['improved'] else '개선 없음',
                    ]
                    for k, v in gp['metrics'].items()
                ],
            )
        )
        if any(m['gp_p95'] > m['nominal_p95'] or not m['improved'] for m in gp['metrics'].values()):
            add(
                '<aside>GP 보정 후 RMSE가 줄지 않았거나 큰 오차(P95)가 증가한 항목이 있습니다. 항목별로 비교하세요.</aside>'
            )
        add(
            '<p>속도 단위는 m/s, 요레이트는 rad/s입니다. 기본 모델은 식별된 속도 응답과 JSND RK4 모델을 사용합니다.</p>'
        )
    if np.isfinite(d['vx']).any():
        add(
            f'<h2>경로와 응답</h2><img alt="Trajectory and signals" src="data:image/png;base64,{plot(d)}">'
        )
    add('<h2>관측값과 추종 오차</h2>')
    add(
        table(
            ['항목', '개수', '평균', 'RMS', '최소', '최대'],
            [
                [k, *[v.get(q) for q in ['n', 'mean', 'rms', 'min', 'max']]]
                for k, v in s['tracking'].items()
            ],
        )
    )
    if s['laps']:
        add('<h2>랩별 기록</h2>')
        add(
            table(
                ['랩', '시간 (s)', '평균 횡오차 (m)', '최대 횡오차 (m)'],
                [list(row.values()) for row in s['laps']],
            )
        )
    add('<h2>정지 관측</h2>')
    if s['stops']:
        add(
            table(
                ['시작 (s)', '초기 속도 (m/s)', '소요 시간 (s)', '적분 거리 (m)'],
                [list(row.values()) for row in s['stops']],
            )
        )
        add(
            '<p>속도 0 요청과 제동 전류 명령이 함께 관측된 시점부터 추정 속도 0.05 m/s 이하까지의 적분값입니다.</p>'
        )
    else:
        add('<p>완전한 제동 및 정지 구간이 관측되지 않았습니다.</p>')
    for key, label in [('controller', '제어기'), ('shadow', '섀도 제어기')]:
        c = s[key]
        add(f'<h2>{label}　/　{c["samples"]}건</h2>')
        if not c['samples']:
            continue
        add(f'<p>상태 {fmt(dict(c["status"]))}　사유 {fmt(dict(c["reasons"]))}</p>')
        add(
            f'<p>시간 예산 {fmt(c["timeout_ms"])} ms 초과 {c["over_budget"]}건 · 음수 경계 여유 {c["negative_margin"]}건 · '
            f'잔차 {c["residuals"]}건 · mux 일치 {c["mux_matched"]}건</p>'
        )
        add(
            table(
                ['항목', '평균', 'RMS', '최소', 'P99.9', '최대'],
                [
                    [k, *[v.get(q) for q in ['mean', 'rms', 'min', 'p999', 'max']]]
                    for k, v in c['metrics'].items()
                    if v
                ],
            )
        )
    add(
        '<h2>데이터 품질</h2><p>조건별 제외는 중복될 수 있습니다. 학습에는 전후 유효 구간도 필요합니다.</p>'
    )
    add(table(['검사 항목', '불충족 표본'], s['rejected_by_check'].items()))
    add(
        table(
            ['토픽', '메시지', '평균 Hz', '최대 간격 (ms)', '파싱 / 값 이상', '시각 이상', '비증가'],
            [
                [k, *[v[q] for q in ['n', 'hz', 'gap_ms', 'invalid', 'bad_stamp', 'nonincreasing']]]
                for k, v in sorted(s['topics'].items())
            ],
        )
    )
    add('<p><a href="summary.json">JSON</a>　<a href="aligned.csv">정렬 CSV</a></p></body></html>')
    (out / 'report.html').write_text('\n'.join(html))
