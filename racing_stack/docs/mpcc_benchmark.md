# test0에서 PP와 MPCC 초기 비교

이 표는 조향 어댑터 변경 전 기록이다. [현재 설정의 3랩 계측, 복귀 및 장애물 시험](mpcc_iterations.md)을 함께 참고한다.

[측정 결과 JSON](mpcc_test0.json) · [설정 및 실행](mpcc.md) · [제어기 비교 도구](../jsnd_mpc/tools/gym_compare.py)

## 단독 주행

기존 F1TENTH Gym에서 같은 IQP 출발점에 정지 상태로 배치한 뒤 각 조건별로 3랩을 연속 주행했다. 랩타임은 출발 가속을 포함한 총 시뮬레이션 시간을 3으로 나눴다. MPCC는 낮은 상한부터 검증했다. 기본 설정은 2 m/s로 유지한다.

| 제어기 | 속도 상한 | 평균 랩타임 | 횡오차 RMS | 최소 IQP 여유 추정 | 연산 p99 | 최대 연산 |
|---|---:|---:|---:|---:|---:|---:|
| PP | 2 m/s | 20.363 s | 90.65 mm | 3.18 cm | 0.54 ms | 71.95 ms |
| MPCC | 2 m/s | 21.004 s | 3.26 mm | 23.50 cm | 4.67 ms | 5.95 ms |
| MPCC | 3 m/s | 14.554 s | 7.39 mm | 24.26 cm | 6.12 ms | 8.20 ms |
| MPCC | 4 m/s | 12.254 s | 13.51 mm | 24.57 cm | 8.33 ms | 9.39 ms |

- 전 조건에서 충돌은 없었다. MPCC는 7,174회 판단에서 제어 실패와 16 ms 초과가 없었다. PP에는 이 시간 제한이 없고 20 ms를 넘긴 표본이 한 번 있었다.
- 같은 2 m/s 상한에서 PP의 랩타임이 0.642초 짧았다. MPCC는 횡오차가 작았지만 3랩 조향 명령 총변화량은 46.78 rad로 PP의 16.44 rad보다 컸다. 목표 조향의 잦은 변화와 Gym 조향 지연은 추가 튜닝 대상이다.
- 최소 IQP 여유는 매 제어 시점에 가까운 경로점의 접선과 차체 외곽으로 추정한 값이다. MPCC가 별도로 수행하는 점유 지도 통과 검사와 Gym의 충돌 판정은 서로 다른 지표다.
- AMD Ryzen 5 7500F에서 측정했다. Gym 80 Hz, 제어 50 Hz를 시뮬레이션 시간으로 적용했다. 매 제어 계산의 경과 시간은 실제 CPU 환경에서 측정했다. ROS 스케줄링, 전송 지연, RViz, 다른 노드의 부하, Jetson 성능은 포함하지 않았다.
- 오프라인 도구가 IQP와 속도 상한을 바탕으로 단독 주행 전략을 생성한다. 실시간 섹터 조정과 장애물 추월은 이 랩타임 시험에 포함하지 않았다.

## 저속 복귀

[복귀 시험](../jsnd_mpc/tools/gym_recovery.py)에서 각 조건을 6초간 실행했다. 표의 시간은 이후 0.5초 이상 오차가 0.10 m 이내로 유지되고 일반 추종으로 복귀했을 때의 진입 시점이다.

| 초기 위치 | 정지 출발 | 1.5 m/s 출발 |
|---|---:|---:|
| SIM YAML 출발점 | 3.01 s | 3.08 s |
| IQP 0 오른쪽 0.50 m | 2.68 s | 2.81 s |
| IQP 0 오른쪽 0.75 m | 3.30 s | 3.41 s |
| IQP 0 오른쪽 1.00 m | 3.88 s | 3.89 s |
| IQP 0 오른쪽 1.19 m | 4.21 s | 미시험 |
| IQP 63 오른쪽 0.50 m | 2.11 s | 1.96 s |
| IQP 63 왼쪽 0.50 m | 2.09 s | 정지 후 미복귀 |

IQP 63 왼쪽에서 1.5 m/s로 시작하면 42회 복귀 명령 후 acados가 유효한 해를 내지 못했다. 정지 명령이 적용됐고 6초 안에 복귀하지 못했다. 정지 출발 시험에서 IQP 0 왼쪽 0.50 m는 시작 차체가 경계 조건을 위반했다. 오른쪽 1.20 m와 1.50 m는 복귀 거리 제한에 걸렸다. 세 조건 모두 주행을 거부했다.

## 재현

`~/JSND`에서 빌드한 뒤 소스 디렉터리에서 실행한다. 이 도구는 ROS 노드와 mux를 실행하지 않는다.

```bash
cd ~/JSND/racing_stack
source jsnd_mpc/scripts/sim_env.bash
/usr/bin/python3 jsnd_mpc/tools/gym_compare.py --controller both --speed-cap 2 --laps 3
/usr/bin/python3 jsnd_mpc/tools/gym_compare.py --controller mpc --speed-cap 3 --laps 3
/usr/bin/python3 jsnd_mpc/tools/gym_compare.py --controller mpc --speed-cap 4 --laps 3
/usr/bin/python3 jsnd_mpc/tools/gym_recovery.py
/usr/bin/python3 jsnd_mpc/tools/gym_recovery.py --initial-speed 1.5
```
