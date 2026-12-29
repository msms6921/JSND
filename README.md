# ksh 브랜치: 실차 MPC

`main`(`faf9c96`)을 기준으로, 시뮬 전용이던 MPC(`jsnd_mpc`)를 실차에서도 실행할 수 있게 수정한 브랜치다.
2026-12-29 작업 내용 기준이며, **실차 주행 성능과 제동거리는 검증 전**이다.

- 전체 빌드와 스택 설명: [racing_stack/README.md](racing_stack/README.md)
- MPC 상세 문서: [racing_stack/docs/mpcc.md](racing_stack/docs/mpcc.md)

## 실행

`ksh_run`은 NUC의 `~/.bashrc`에 있는 함수다. ksh 코드가 맞는지, 다른 launch가 켜져 있지 않은지 확인한 뒤 MPC를 실행한다.

```bash
ksh_run sim:=true          # 시뮬 (기본 맵 12_29_3)
ksh_run map:=12_29_3       # 실차. sim:=true를 빼면 실차 모드다
```

`ksh_run`이 없는 환경에서는 다음과 같이 실행한다.

```bash
source ~/ksh/install/local_setup.bash
ros2 pkg prefix jsnd_mpc   # ~/ksh/install/jsnd_mpc 인지 확인
ros2 launch stack_master race.launch.xml controller:=mpc map:=12_29_3
```

`source` 없이 `ros2 launch`를 실행하면 `.bashrc` 설정에 따라 `~/JSND` 코드가 실행된다.

### 시뮬

1. RViz의 pitwall에서 `MPCC ready`를 확인한다.
2. **Ego control → Keyboard**를 선택한다.
3. **A**로 자율주행을 시작한다. 방향키를 놓고 **H**를 누르면 수동으로 바뀌며 멈춘다.

### 실차

터미널 1에서 주행 스택을 실행한다. NUC의 IP는 NUC에서 `hostname -I`로 확인한다.

```bash
ssh jsnd@<NUC_IP>
ksh_run map:=<현재 트랙 맵>
```

실차 launch는 RViz를 띄우지 않는다. 터미널 2(노트북 또는 모니터가 연결된 NUC)에서 따로 실행한다.
노트북 설치 방법은 [READMEforlaptop.md](racing_stack/READMEforlaptop.md)를 참고한다.

```bash
ros2 launch stack_master pitwall.launch.xml race:=true
```

1. 첫 시험은 구동 바퀴를 바닥에서 띄우고 한다.
2. 스캔과 지도가 맞는지 확인한다. 어긋나면 **2D Pose Estimate**로 위치와 방향을 지정한다.
3. 스틱을 중립에 두고 `MPCC ready`를 확인한 뒤 **RB**를 한 번 누른다.
4. 멈출 때는 **LB**를 누르고 스틱을 중립에 둔다. 차가 멈춘 뒤 터미널 1에서 `Ctrl+C`를 누른다.

| 패드 조작 | 동작 |
|---|---|
| RB | 자율주행/수동 전환. 손을 떼도 계속 달린다 |
| LB | 수동 전환. **급할 때는 이 버튼**. 수동에서 다시 누르면 대기 |
| 자율주행 중 스틱 조작, RB+LB 동시 입력 | 정지 후 대기 |

> **주의**
> - 실차 MPC에는 LiDAR 자동 비상정지(TTC E-Stop)가 연결되지 않는다. 운전자가 항상 LB를 누를 수 있어야 한다.
> - 정지로 자율주행이 풀린 뒤 RB를 누르면 다시 출발한다.
> - SSH가 끊겼을 때 차가 멈추는지는 확인하지 않았다. 비상 정지를 SSH의 `Ctrl+C`에 맡기지 않는다.

### 문제 해결

| 증상 | 조치 |
|---|---|
| `missing or stale servo` | 스틱 중립에서 LB를 짧게 눌렀다 놓는다. 조향이 움직일 수 있다 |
| `MPCC stop` | 실차에서는 `ros2 topic echo /mpc/diagnostics`로 원인을 확인한다 |
| `중단: 다른 launch가 이미 켜져 있습니다` | 먼저 실행한 launch를 `Ctrl+C`로 종료한다 |

## main에서 바뀐 내용

### MPC 제어기 (`racing_stack/jsnd_mpc`)

- **실차 지원** (`hardware.py`, `node.py`): LiDAR, VESC, IMU, 휠 오도메트리, PF, 서보 입력을 확인한다. 0.1초 넘게 갱신되지 않은 입력이 있으면 정지한다. `localization:=pf`, `virtual:=false`, `jsnd_car` 프로필만 지원한다.
- **계산 실패 대응** (`fallback.py`, `fallback.yaml`): 직전 계획을 다시 검사하며 최대 0.2초 이어 쓴다. 이후 최대 0.2초 감속하고 정지 명령을 낸다.
- **트랙 가장자리 복귀** (`control.py`): 벽 여유가 부족하면 감속하며 라인으로 돌아온다.
- **전략 변경 시 재계산** (`node.py`): 계산 중 주행 상태, 속도 제한, 경로가 바뀌면 남은 시간 안에서 한 번 다시 계산한다.

| 설정 | main | ksh |
|---|---|---|
| 제어 주기 `hz` | 50 Hz | 40 Hz |
| 예측 구간 `horizon` | 25개 (1.97초) | 20개 (1.475초) |
| 계산 제한 시간 `timeout_ms` | 16 ms | 20 ms |
| 실차 목표 속도 상한 `car_speed_max` | 없음 | 1.2 m/s |
| 회피 경로 벽 여유 `boundary_margin` | 0.24 m | 0.32 m |
| 실차 조향 지연 보정 `steer_delay` | 없음 | 0.12초 |
| 실차 레이스라인 조향 속도 벌점 `car_steer_rate` | 0.045 | 2.0 |
| 실차 출발 속도 명령 `car_launch_speed` | 0.5 m/s | 0.9 m/s |

`boundary_margin`은 [avoidance.yaml](racing_stack/jsnd_mpc/config/avoidance.yaml), 나머지는 [controller.yaml](racing_stack/jsnd_mpc/config/controller.yaml)에서 바꾼다.
표의 마지막 세 항목은 시뮬에서만 확인했고 실차 검증 전이다.

### 패드 (`simple_mux_node.py`)

- 실차 MPC 전용 RB/LB 토글을 추가했다. 물리 패드로만 자율주행을 켤 수 있다.
- 패드 신호가 0.25초 끊기거나 정지 명령이 나오면 자율주행이 풀린다. 다시 출발하려면 버튼을 새로 눌러야 한다.
- 수동 주행 속도는 최대 ±1.0 m/s다.
- 시뮬에서도 물리 패드의 RB가 켜기/끄기 토글로 바뀌었다.

### 그 외

- **복귀 경로** (`recovery_spliner`): 복귀 상태가 되기 전에 후보 경로를 미리 계산한다. 입력이 끊기면 경로를 내지 않는다.
- **상태 머신**: 짧은 트랙에서 방금 지나친 장애물을 앞의 장애물로 판단하던 문제를 고쳤다.
- **VESC 오도메트리** (`vesc_to_odom.cpp`): 자이로가 정상이면 서보 명령이 없어도 오도메트리를 낸다.
- **IMU 위치** (`static_transforms.yaml`): `base_link` 기준 x를 0.07 m에서 0.1905 m로 바꿨다.
- **맵 저장과 웹 패널** (`finish_map.py`, `server.py`): 저장 실패를 감지해 알리고, 차량과 같은 통신 설정을 쓴다.
- **추가 파일**: 맵 `12_29_2`와 `12_29_3`, 테스트, `range_lib`의 CUDA를 끄는 `colcon.meta`, `setup_jazzy_deps.bash`

## 발견한 문제와 수정 (2026-12-29)

실차에서 두 가지 증상이 있었다. 장애물 앞에서 멈췄다가 출발할 때 드드득거리며 버벅였고, 직선에서 곧게 가지 못하고 좌우로 흔들렸다.
아래 수치는 모두 시뮬 결과이며 **실차 검증 전**이다.

### 1. 출발할 때 재계산하면서 버벅임

출발하는 동안 주행 판단이 바뀌면 MPC가 다시 계산한다. 이때 속도 명령이 떨어졌다.

| | 수정 전 | 수정 후 |
|---|---|---|
| 주행 상태나 속도 상한이 바뀔 때 | 속도 명령을 현재 실제 속도로 되돌림. 출발 직후에는 거의 0이라 `0.17 → 0.06 → 0.11 → 0.09`처럼 톱니 모양이 됨 | 직전 속도 명령에서 이어서 가속 |
| 회피 경로가 바뀔 때 | 재계산 없이 바로 감속. 경로가 12 cm만 달라져도 `0.67 → 0.06`으로 떨어짐 | 같은 제한 시간 안에 새 경로로 한 번 다시 계산 |

정지 상태에서 출발하고 판단을 0.05초마다 바꾼 시뮬 결과다(조건마다 8회). '수정 전'은 2번 수정만 적용한 상태다.

| 출발 중 바뀌는 것 | 수정 전 | 수정 후 |
|---|---|---|
| 회피 경로 | 8회 모두 다시 멈춤 | 멈춤 0회, 1.2 m/s까지 가속 |
| 주행 상태 | 0.7 m/s까지 1.57초 | 0.42초 |
| 속도 상한 | 출발당 명령 급감 12회 | 0회 |

- 새 속도 상한이 낮으면 명령도 바로 낮아진다.
- 재계산이 실패하거나 제한 시간을 넘기면 기존처럼 감속하고 정지한다.
- 수정 위치: `node.py`의 `retry_strategy`, `poll`

### 2. 출발 속도 명령이 너무 낮음

| | 수정 전 | 수정 후 |
|---|---|---|
| 출발 명령 | 0에서 시작해 0.5 m/s까지 천천히 올림 | 0.5 m/s에서 시작해 0.9 m/s까지 올림 |
| 가속 중 명령 | 실제 속도보다 약 0.15 m/s 높게 | 실제 속도보다 약 0.4 m/s 높게 |
| 출발 후 1.5초 평균 속도 | 0.56 m/s | 0.89 m/s |

- `~/JSND` 코드로 주행한 실차 기록에서 0.5 m/s 명령에 바퀴 속도가 약 1초 동안 0과 0.15 m/s 사이를 오갔다. 시뮬은 이 현상을 재현하지 못한다.
- 설정: `car_launch_speed`, `car_speed_lead`

### 3. 직선에서 좌우로 흔들림

위치 추정이 1 cm만 흔들려도 핸들을 바로 틀었고, 조향이 늦게 반응하는 것을 계산에 넣지 않았다.

| | 수정 전 | 수정 후 |
|---|---|---|
| 조향 지연 | 보정 없음 | 0.12초 뒤의 위치를 예측해 계산 (`steer_delay`) |
| 레이스라인 조향 속도 벌점 | 0.045 | 2.0 (`car_steer_rate`) |
| 레이스라인 조향 변화 벌점 | 0.045 | 0.4 (`car_rate_change`) |

정지 출발 후 30초 주행한 시뮬 결과다(8회).

| | 수정 전 | 수정 후 |
|---|---|---|
| 조향 움직임, `12_29_3` | 0.236 rad/s | 0.072 rad/s |
| 조향 움직임, `12_29_2` | 0.230 rad/s | 0.071 rad/s |
| 경로 최대 이탈, `12_29_3` | 4.5 cm | 3.5 cm |

- 레이스라인을 따라가는 데 필요한 최소 조향은 약 0.07 rad/s다. 값은 시뮬 약 3,600회로 골랐다.
- 새 벌점은 레이스라인 주행(`GB_TRACK`)에만 쓴다. 회피, 복귀, 트랙 가장자리 복귀는 기존 값을 쓴다.

### 실차에서 확인할 것

1. 출발이 전보다 세다. **바퀴를 띄우고 먼저 확인한다.** 너무 세면 `car_launch_speed`를 0.7로 낮춘다.
2. 직선에서 계속 흔들리면 `steer_delay`를 0.15로, 코너를 안쪽으로 파고들면 `car_steer_rate`를 1.2로 바꾼다.
3. NUC에서 재계산까지 20 ms 안에 끝나는지 확인한다. `/mpc/diagnostics`의 `replanned_for`는 재계산 성공을, `reason`은 감속이나 정지의 이유를 나타낸다.

설정은 모두 [controller.yaml](racing_stack/jsnd_mpc/config/controller.yaml)에 있다.

## 알려진 문서 불일치

`racing_stack/README.md`에는 실차 속도 상한이 1.5 m/s로 적혀 있지만 실제 설정은 1.2 m/s다.
`mpcc.md`와 `mpcc_checklist.md`에도 이전 값(50 Hz, 16 ms)이 일부 남아 있다. 설정값은 `controller.yaml`을 기준으로 한다.
