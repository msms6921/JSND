# JSND MPCC

`controller` 선택값은 두 가지다. 생략하거나 `pure_pursuit`를 지정하면 PP가 실행된다. `mpc`는 MPCC를 실행한다. 패키지 이름 `jsnd_mpc`, 노드 `mpc_controller`, 토픽 접두사 `/mpc`는 유지한다. 기존 경로 추종 전용 NMPC 분기는 제거했다.

[설계 선택](mpcc_checklist.md) · [조향과 장애물 시험](mpcc_iterations.md) · [초기 PP 비교](mpcc_benchmark.md) · [차량 파라미터](vehicle_parameters.md)

## 빌드

[전체 빌드](../README.md#전체-빌드)는 워크스페이스 루트 `~/JSND`에서 실행한다. 최초 빌드에는 Git, CMake, C/C++ 컴파일러, Eigen, pybind11, Python 개발 헤더와 네트워크가 필요하다. [설치 스크립트](../jsnd_mpc/scripts/build_acados.bash)는 acados v0.5.1과 이 버전의 HPIPM, BLASFEO를 `~/JSND/build/mpcc_deps`에 컴파일한다. `build/`를 삭제했다면 colcon 빌드 전에 이 스크립트를 다시 실행한다. 메모리가 부족하면 `JOBS=1`을 사용한다. acados 빌드에는 시스템 설치, pip, CasADi와 CUDA가 필요 없다. `jsnd_mpc`를 빌드에서 제외할 경우 이 단계를 생략한다.

```bash
sudo apt-get install libeigen3-dev pybind11-dev python3-dev python3-numpy python3-yaml python3-pytest ros-jazzy-ament-cmake-pytest
```

기존 스택이 설치돼 있으면 [README의 추가 빌드](../README.md#기존-gym에서-pp와-mpcc-선택)만 수행한다. 새 워크스페이스에서 SIM용 패키지만 빌드할 때는 README의 시스템 의존성과 Gym 설치 후 아래와 같이 경로를 지정한다. `f110_gym` 자체가 이미 설치돼 있으면 ROS 브리지만 빌드한다. Gym 소스를 따로 설치하지 않은 환경에서는 `racing_stack/race_utils/unicorn_gym/f1tenth_gym`도 `--base-paths`에 포함한다.

```bash
cd ~/JSND
source /opt/ros/jazzy/setup.bash
bash racing_stack/jsnd_mpc/scripts/build_acados.bash
colcon build --symlink-install --executor sequential \
  --base-paths racing_stack/{stack_master,controller,jsnd_mpc,state_machine,perception} \
    racing_stack/prediction/gp_traj_predictor \
    racing_stack/planner/{gb_optimizer,spliner,recovery_spliner,lane_change_planner} \
    racing_stack/race_utils/{pitwall,f110_msgs} \
    racing_stack/race_utils/unicorn_gym/{f1tenth_gym_ros,virtual_perception} \
    racing_stack/race_utils/f110_utils/libs/{frenet_conversion,frenet_conversion_msgs,grid_filter,vel_planner} \
    racing_stack/race_utils/f110_utils/nodes/{sector_tuner,overtaking_sector_tuner,frenet_conversion_server,frenet_odom_republisher,lap_analyser} \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3
source install/local_setup.bash
```

## 실차 MPCC

실차에서는 `controller:=mpc`가 `jsnd_car` 모델을 선택한다. `localization:=pf`와 `virtual:=false` 조합만 지원한다. 기존 작업공간에 변경 사항을 반영할 때는 `vesc_ackermann`, `stack_master`, `jsnd_mpc`를 함께 빌드한다. 실차 주행 성능과 제동거리는 검증 전이다.

1. [RoboRacer 점검 지침](https://f1tenth.readthedocs.io/en/main/getting_started/firmware/firmware_vesc.html)에 따라 구동 바퀴가 바닥에서 떨어지도록 차량을 고정한다. 패드가 연결돼 있고 스틱을 놓았을 때 축 1과 3이 0 근처로 돌아오는지 확인한다. 축이 +1에 고정되면 운전 승인을 보류한다.
2. 아래 명령에서 맵을 실제 트랙 이름으로 바꾼다. 실행 직후에는 미승인 상태다. RViz에서 지도와 스캔 정합, 차체 위치와 방향을 확인한다. `/mpc/diagnostics`에 정지 원인이 표시된다.
3. 실차 MPCC의 물리 패드는 **누를 때마다 전환되는 토글**이다. 버튼에서 손을 떼도 자동 주행이 계속된다. 두 버튼을 모두 놓고 스틱을 중립으로 둔 뒤 누른다. 처음에 `missing or stale servo`가 뜨면 중립에서 LB를 짧게 눌렀다 놓아 정지·중앙 조향 명령의 응답을 확인한다. 이때 실제 조향 서보가 움직일 수 있다. RB는 자동과 수동을 번갈아 선택한다. LB는 수동을 선택하고, 수동에서 다시 누르면 대기로 바뀐다. 자동 주행 중 스틱을 움직이거나 두 버튼을 동시에 누르면 정지하고 대기로 바뀐다. 정지로 자동이 풀린 직후의 RB는 자동을 다시 켜므로 급히 개입할 때는 LB를 쓴다. 실차 MPCC에서는 키보드로 승인할 수 없다.
4. `MPCC ready`는 제어기가 해를 계산했다는 뜻이다. 첫 시험에서는 차량을 고정한 채 RB 재입력과 LB 입력 시 정지, 조향 방향, 실제 제동 동작을 확인한다. 자동 주행 중 정지 명령이 나오면 RB를 다시 눌러 승인해야 한다. 패드 메시지 수신만으로 무선 연결이나 버튼 해제 전달을 보장할 수 없다.

```bash
cd ~/JSND
source install/setup.bash
export CYCLONEDDS_URI="file://$PWD/racing_stack/cyclonedds.xml"
ros2 launch stack_master race.launch.xml map:=실제맵이름 sim:=false controller:=mpc
```

실차 MPCC 자동 주행은 레이스라인과 섹터, 로컬 경로의 속도 지시를 따른다. 기존 0.5 m/s 시험 상한을 해제했으므로 RB로 자동 주행을 켜면 맵에 따라 목표 속도가 크게 올라갈 수 있다. 실제 속도는 구동 응답에 따라 달라진다. 첫 주행 전에는 [속도 설정](#mpcc-주행-속도)에서 시험 조건에 맞는 상한을 확인한다.

- 자동 목표 속도는 차량 모델, MPCC 설정, VESC 설정에 따른 상한을 모두 지킨다. [차량 설정](../stack_master/config/CAR/vehicle_config.yaml)의 VESC 전진 한계는 `(speed_max - speed_to_erpm_offset) / speed_to_erpm_gain`으로 환산한다. 이 값은 드라이버 명령의 상한이며 트랙에서 검증한 주행 속도를 의미하지 않는다.
- 출발할 때는 mux가 전달한 속도에 MPC가 계산한 가속도와 제어 주기의 곱을 더한다. 정지 중에는 경로가 허용하는 범위에서 `track_speed_lead`까지 단계적으로 올린다. 기본값 0.50 m/s는 현재 차량 설정에서 2,307 eRPM에 해당한다. 수동 주행은 최대 ±1.0 m/s다. RB를 다시 누르거나 정지 명령이 발생하면 자동 주행 승인이 해제된다.
- 실차의 `MPCC summary`에는 해당 1초 동안 모터 속도 명령(`command_peak_abs_erpm`)과 VESC 측정값(`measured_peak_abs_erpm`)의 절댓값 최댓값을 기록한다. 두 값의 시점은 다를 수 있고 수동 조작도 집계된다. 항목이 빠진 경우 해당 신호를 수신하지 못한 것이다.

자동 제어는 `/scan`, `/vesc/sensors/core`, `/vesc/sensors/imu_corrected`, `/vesc/odom`, `/pf/pose/odom`, `/car_state/odom`, `/vesc/sensors/servo_position_command`가 기본 0.1초 안에 갱신되어야 한다. 조향각은 VESC가 돌려준 서보 명령에서 역산한다. MPCC는 후륜축 `base_link` 기준인 EKF의 `twist.twist.linear.y`에 `lr × yaw_rate`를 더해 무게중심의 횡속도를 계산한다. EKF는 PF의 위치·헤딩으로 횡속도를 간접 추정한다.

### 실차 종방향 응답 예측

실차 MPC는 기본적으로 mux가 전달한 MPC 속도 명령 이력을 사용해 조향 지연 구간의 종속도를 예측한다. `1_2_1` 학습 bag에서 추정한 구동 지연은 70 ms이며 응답 시정수는 가속 300 ms, 감속 120 ms다. 검증 bag에서 120 ms 뒤 종속도 예측 RMSE는 `0.149 → 0.054 m/s`였다. 상태가 저속이거나 최근 MPC 명령 이력이 부족하면 기준 예측을 사용한다. 기존 속도 상한과 경계 판단 기준을 적용한다.

```bash
ros2 launch stack_master race.launch.xml map:=1_2_1 controller:=mpc gpr:=off
```

기준 예측과 비교할 때는 `car_speed_response:=false`를 지정한다. 이 설정은 GPR과 독립적이고 SIM 기본값은 `false`다. `/mpc/parameters`의 `car_speed_response`에서 설정을 확인한다. 실차 주행에 적용한 뒤의 효과는 검증 전이다.

### 실차 타이어 슬립각 기록

실차 MPCC를 실행하고 첫 서보 명령이 수신되면 수동 주행 중에도 `/mpc/slip`을 기록할 수 있다. `alpha_f_rad`와 `alpha_r_rad`는 각각 앞축과 뒤축의 타이어 슬립각 추정치이고 `beta_rad`는 무게중심에서 차체 방향과 이동 방향의 차이다. `state_ns`는 EKF 상태의 시각이다. 전진 속도가 0.3 m/s 미만이거나 PF·IMU·휠 오도메트리·EKF 입력이 오래되면 각도는 `null`이다. 해당 시각에 맞는 최근 서보 명령값을 찾을 수 없으면 앞축 각도만 `null`이다. 앞축 각도에는 실제 조향과 서보 명령 사이의 응답 지연이 포함될 수 있다.

```bash
ros2 topic echo /mpc/slip
ros2 bag record -o tire_slip /mpc/slip /pf/pose/odom /car_state/odom \
  /vesc/sensors/imu_corrected /vesc/odom /vesc/sensors/servo_position_command
```

직선과 일정 반경의 좌·우 선회 데이터를 따로 기록한다. 실측과 비교하려면 고정된 상부 카메라 또는 모션캡처로 같은 차체 기준점의 위치·헤딩을 기록하고, 위치 궤적을 평활화한 뒤 미분해 차체 좌표계 속도로 바꾼다. 같은 시각의 자이로 yaw rate와 실제 앞바퀴 조향각을 사용해 아래 모델의 앞뒤 슬립각을 계산한다. 조향축 엔코더나 영상의 바퀴 마커로 실제 조향각을 얻을 수 있다. PF 재초기화나 지도 정합 점프가 있는 구간은 비교에서 제외한다.

## SIM 실행

일반 ROS 2 Jazzy 및 JSND 워크스페이스가 로드된 터미널에서 실행한다. 기본 SIM은 가상 상대차, 장애물 기능과 RViz를 켠다.

```bash
ros2 launch stack_master race.launch.xml map:=test0 sim:=true controller:=mpc
```

실차와 SIM 모두 CycloneDDS와 `ROS_DOMAIN_ID=173`을 사용한다. [공통 설정](../stack_master/launch/stack_environment.launch.py)이 노드를 시작하기 전에 다음 항목을 선택한다.

- 실차는 [차량 설정](../cyclonedds.xml)으로 기존 Wi-Fi 관제 연결을 유지한다.
- SIM은 [루프백 설정](../stack_master/config/SIM/cyclonedds.xml)으로 인터페이스를 `127.0.0.1`로 한정한다. 같은 장비의 실차 노드와도 구분하도록 발견 태그 `jsnd_sim`을 쓴다. 한 PC에서 SIM 두 개를 동시에 띄우면 같은 토픽을 공유하므로 한 번에 하나만 실행한다.
- SIM에서만 `OPENBLAS_NUM_THREADS=1`과 `PYGLET_SHADOW_WINDOW=false`를 설정한다. `~/.local/share/jsnd-cuda/python`에 별도로 설치한 Gym과 xacro도 지원한다. 실행한 셸의 설정은 바뀌지 않는다.

일반 셸의 ROS CLI는 실차 프로필을 사용한다. SIM 조회와 기록은 [검증과 기록](#검증과-기록)을 참고한다.

가상 상대차와 장애물 노드까지 끄고 비교할 때는 아래 네 명령 중 하나만 실행한다. 교체할 때 Ctrl+C로 이전 세션을 종료한다. 첫 번째와 두 번째가 PP 원복 방법이다.

```bash
ros2 launch stack_master race.launch.xml map:=test0 sim:=true virtual:=false
ros2 launch stack_master race.launch.xml map:=test0 sim:=true virtual:=false controller:=pure_pursuit
ros2 launch stack_master race.launch.xml map:=test0 sim:=true virtual:=false controller:=mpc
ros2 launch stack_master race.launch.xml map:=test0 sim:=true virtual:=false controller:=mpc vehicle_profile:=jsnd_car
```

- `sim`의 기존 기본값은 false다. Gym을 사용하려면 `sim:=true`를 명시한다. 오타는 launch choice로 거부한다. 기존 PP YAML의 순서, 저장 경로와 `sim` 전달은 그대로다.
- `test0`의 기존 출발점은 IQP 경로에서 약 0.745 m 떨어져 있어 현재 저속 복귀 대상이다. [Gym launch](../race_utils/unicorn_gym/f1tenth_gym_ros/launch/gym_bridge_launch.py)는 이 맵의 MPCC 두 프로필에 한해 첫 IQP 좌표와 헤딩 (1.114 m, 1.692 m, −0.730 rad)을 초기값으로 읽는다. PP와 다른 맵은 기존 설정을 쓴다. 정상 주행은 전역 IQP와 로컬 속도 지시를 사용한다.
- **RViz → pitwall → Telemetry**에서 `MPCC ready`를 확인한다. 운전 승인은 별도다. 초기화 중에는 입력 대기로 `MPCC stop`이 뜰 수 있다. 1초마다 상태 변화를 요약하며, 매 주기의 진단은 `/mpc/diagnostics`에서 확인한다.
- **Views → Ego close-up**을 더블클릭하면 파란 차체와 바퀴를 확대해서 본다. 두 pitwall 설정의 Ego Robot은 `/ego_robot_description`을 `Transient Local`로 구독한다. 녹색 로컬 경로점의 표시 지름은 SIM에서만 0.07 m다. 가상 상대차를 생성하기 전에는 RViz에 흰색 잔상이 남지 않도록 상대차 TF를 지도 밖에 둔다. `virtual:=false`에서는 상대차 URDF 발행기를 실행하지 않는다.
- 위치를 수동으로 바꾼 뒤 `local path too far or behind`가 계속되면 **Gym이 연 RViz**의 2D Pose Estimate로 경로 위에 진행 방향을 맞춰 놓는다. 이 창은 `/initialpose`가 `/sim/initialpose`로 remap된다. 별도 pitwall 창에서 초기 위치를 설정할 때는 도구의 토픽을 직접 `/sim/initialpose`로 바꾼다.
- mux는 시작 시 미승인 상태다. SIM에서 운전자가 직접 pitwall의 **Ego control → Keyboard**를 선택해야 키보드 입력이 반영된다. `A`로 자동 모드를 선택한다. 방향키를 놓고 `H`를 누르면 수동 모드에서 0 명령을 낸다. 스페이스만으로 자동 모드가 해제되지 않는다. 물리 패드의 경우 /joy 공급원이 별도로 필요하다. SIM에서 물리 패드의 LB는 수동 주행을 전환한다. RB를 한 번 누르면 자동 주행이 유지되고, 다시 누르면 해제되어 속도 0을 출력한다. 키보드는 버튼 상태를 유지하므로 같은 키를 반복해도 새 상승 에지가 생기지 않는다. 입력 소스 변경 자체는 모드를 초기화하지 않는다. 이번 ROS 시험은 운전을 승인하지 않았다.
## RViz 예측 표시

Gym이 여는 RViz에서 **Displays → CONTROL → MPCC prediction**이 기본으로 켜진다. **Views → MPCC horizon**을 더블클릭하면 차량을 따라간다. 녹색 경로점이 겹치면 **PLANNER → Local waypoints**를 끈다.

![test0 주행 중 한 시점의 MPCC 예측을 RViz에서 확대해 표시한 모습](mpcc_prediction.png)

그림은 Gym에서 기록한 한 주기의 해를 RViz에서 재생한 화면이다. 경로점은 숨겼다. [표시 코드](../jsnd_mpc/jsnd_mpc/visualization.py)는 `map` 좌표의 `/mpc/prediction_markers`에 MarkerArray를 보낸다. 표시별로 Namespaces에서 켜고 끌 수 있다.

| 표시 | 의미 |
|---|---|
| `trajectory` | 빨간 실선은 현재 위치와 최적화 후 비선형 모델로 적분한 미래 위치 20개를 잇는다. |
| `swept_body` | 빨간 원 20개는 각 구간에서 차체가 지나갈 범위를 넉넉하게 감싼다. 중심은 양 끝 위치의 중점이고 반지름은 차체 대각선 절반과 이동거리 절반의 합이다. 저속 복귀 장애물 검사에도 쓰는 기하학적 근사다. GP 분산과 신뢰구간은 계산하지 않는다. |
| `horizon` | 예측 종료 시점과 그때의 예상 속력 `sqrt(vx² + vy²)`을 표시한다. |

제어는 40 Hz, 표시는 약 10 Hz다. 정지 명령을 보내면 기존 예측을 지운다. 발행이 끊겨도 마커는 0.3초 후 만료된다. 별도 RViz에서는 Fixed Frame을 `map`으로 지정하고 위 MarkerArray를 추가한다. `/mpc/reference_path`와 `/mpc/predicted_path`는 Path, `/mpc/footprint`는 Marker로 비교할 수 있다. 별도 pitwall 창이 필요할 때만 아래 명령을 쓴다.

```bash
ros2 launch stack_master pitwall.launch.xml sim:=true race:=false
```

## MPCC 주행 속도

[controller.yaml](../jsnd_mpc/config/controller.yaml)의 `speed_max: null`은 MPCC 자체의 고정 속도 상한을 해제한다. 시작할 때 솔버에는 차량 모델의 유한한 물리 한계가 들어간다. SIM 기본값은 20 m/s다. 별도 시험 상한이 필요하면 양수로 지정하고 다시 실행한다. 예를 들어 `speed_max: 2.0`으로 제한할 수 있다. 실차 목표 속도는 `car_speed_max`(현재 1.5 m/s)로 따로 제한한다. `speed_max`는 측정 속도의 허용 한계로도 쓰이므로 실차에서 낮추면 속도가 조금만 넘어도 정지한다.

일반 주행에서는 [참조 경로 생성기](../jsnd_mpc/jsnd_mpc/reference.py)가 섹터 및 로컬 속도, 곡률, 현재 속도에서 가속할 수 있는 범위를 함께 고려한다. 진행거리 `s ≥ 0`에서 속도 제곱은 `3.5 / |κ|`와 `(vx + 0.50)² + 2 × 1.0 × s` 이하로 잡는다. 0.50 m/s는 Gym 속도 명령으로 가속하기 위한 여유다. 감속이 필요한 지점에서 거꾸로 2.0 m/s² 제동 조건을 적용한다. 경로 이탈 복귀, 추월, 앞차 추종, 정지 지시는 각각 별도로 적용된다.

정지 출발한 격리 Gym의 `test0`에서 단독 주행을 3랩씩 확인했다. 아래 수치는 ROS 통신, 인지, 장애물과 RViz를 제외한 결과다.

| 경로 속도 | 최고 속력 | 평균 랩타임 | 횡오차 RMS | 충돌 / 제어 실패 |
|---|---:|---:|---:|---:|
| 섹터 배율 적용 | 6.50 m/s | 11.48초 | 18.6 mm | 0 / 0 |
| 원본 IQP | 6.31 m/s | 11.73초 | 15.4 mm | 0 / 0 |

```bash
cd ~/JSND
/usr/bin/python3 racing_stack/jsnd_mpc/tools/gym_compare.py --controller mpc --sectors --laps 3
/usr/bin/python3 racing_stack/jsnd_mpc/tools/gym_compare.py --controller mpc --laps 3
```

## 입출력과 좌표

- `/behavior_strategy`의 상태, 로컬 경로와 정지 지시를 매 주기 확인한다. `GB_TRACK`은 `/global_waypoints_scaled`의 IQP를 랩 경계에서 이어 쓴다. 로컬 지시와 좌표가 맞아야 하며 두 속도 상한 중 작은 값을 취한다. 로컬 경로의 마지막 점이 실제 정지점인 경우 해당 지시를 지킨다.
- `START`, `OVERTAKE`, `RECOVERY`, `TRAILING`은 상태 머신이 지정한 열린 경로를 사용한다. 전역 경계의 횡방향 거리를 로컬 경로에 맞춰 이동한다. 경로 끝과 정지점에서 제동하도록 속도를 제한한다. 경로 누락, 역행, 알 수 없는 상태는 정지한다.
- `/map`이 필요하다. 점유 및 미확인 셀은 통과할 수 없다. 가상 장애물을 켜면 주행 중 `/sim/static_obstacles`를 확인한다. 저속 복귀 중에는 `/sim/dynamic_obstacles`도 확인한다. 추월 경로 작성은 기존 플래너가 담당한다.
- Gym의 `/car_state/odom`과 `/mpc/sim_state`는 같은 시각만 짝지어 사용한다. 앞차 추종에는 `/car_state/odom_frenet`도 필요하다. 상위 명령 `/vesc/high_level/ackermann_cmd`를 발행하며 기존 mux가 발행하는 `/vesc/ackermann_cmd`는 확인용으로 구독한다.

- [Gym 상태](../race_utils/unicorn_gym/f1tenth_gym/gym/f110_gym/envs/base_classes.py)의 순서는 X,Y,δ,V,ψ,r,β다. 기존 odom의 linear.y는 항상 0이다. [Gym 미분식](../race_utils/unicorn_gym/f1tenth_gym/gym/f110_gym/envs/dynamic_models.py)의 위치 변화 방향이 동역학에서 ψ+β이므로 [복원 함수](../race_utils/unicorn_gym/f1tenth_gym_ros/f1tenth_gym_ros/body_state.py)는 vx=Vcosβ, vy=Vsinβ를 쓴다. 0.5 m/s 미만에서는 위치 변화 방향이 ψ라서 남아 있는 β를 무시한다. 후진은 거부한다.
- x 전방, y 좌측, 반시계 양수다. 동역학의 무게중심 좌표와 실제 Gym 충돌 꼭짓점 계산의 중심이 동일하고 odom, TF, 참조점에 별도 변환이 없다. 이 수치 좌표를 그대로 추종한다. **표시용 URDF는 후륜축에 base_link를 둔다.** 따라서 URDF 차체와 중심 정렬한 외곽 마커는 어긋날 수 있다. 저속 Gym은 같은 좌표를 후륜 기구학식으로 진행시킨다. 분기마다 위치를 평행 이동하지 않는다. 실차 센서에서 동일 상태가 제공된다는 가정도 하지 않는다.

## 모델과 최적화

[독립 모델](../jsnd_mpc/jsnd_mpc/model.py), [C++ 모델](../jsnd_mpc/src/model.hpp), [솔버](../jsnd_mpc/src/solver.cpp)와 [설정](../jsnd_mpc/config/controller.yaml)을 분리했다. 상태는 `[X,Y,ψ,vx,vy,r,δ]`, 입력은 `[a_cmd,ωδ]`다. 식의 단위는 SI다.

```text
αf = δ − atan2(vy + lf·r, vx)       αr = −atan2(vy − lr·r, vx)
Fy = D sin(C atan(B α))             Fx = m a_cmd
X' = vx cosψ − vy sinψ              Y' = vx sinψ + vy cosψ
ψ' = r                              δ' = ωδ
vx' = (Fx − Fyf sinδ)/m + r vy
vy' = (Fyf cosδ + Fyr)/m − r vx
r' = (lf Fyf cosδ − lr Fyr)/Iz
```


- 명목 차량 모델의 7개 상태에 경로 진행거리 θ와 직전 가속도·조향각속도를 추가했다. 입력은 가속도, 조향각속도, 가상 진행속도 ν다. 경로는 현재 투영점에서 θ를 0으로 두고 `θ[k+1] = θ[k] + ν[k] Δt[k]`로 갱신한다.
- [acados C 인터페이스](../jsnd_mpc/src/ocp.hpp)는 SQP-RTI, 부분 축약 HPIPM과 다중 사격법을 사용한다. C++ 모델을 RK4로 적분하고 이산 동역학의 민감도를 계산한다. 25 ms 한 구간, 50 ms 아홉 구간, 100 ms 열 구간으로 1.475초를 예측한다. 40 Hz로 첫 명령만 적용하고 다음 초기 추정은 25 ms 이동한 구간별 입력 평균을 사용한다.
- θ에서의 법선 오차와 접선 오차, 헤딩, 속도, 입력 크기·변화를 벌점으로 두고 전진량에 보상을 준다. 접선 오차와 ν−vx 벌점으로 진행 변수만 앞서가는 것을 억제한다. 구간 비용은 각 Δt로 한 번 가중한다. 속도 프로필은 참조와 명령 상한으로 사용한다.
- 트랙 경계는 차체 방향과 길이·폭을 반영해 계산한다. Gym과 선택한 차량 모델의 큰 치수에 각 방향 5 cm를 더한다. 최적화 후 비선형 모델을 다시 적분하고 경계와 마찰 한계를 재검사한다. 예측점 사이에는 지도에서 직선 이동과 최단 각도 회전을 가정한 차체 통과 영역을 검사한다. 지도와 예측 모델의 오차가 있어 실제 연속 궤적의 무충돌을 보장하지 않는다.
- 예측 오차가 크면 같은 시간 예산 안에서 최대 4회까지 RTI를 수행한다. 이번 주기에서 계산한 유효한 후보 중 비선형 비용이 가장 작은 해를 사용한다. `/mpc/diagnostics`의 `theta_m`은 예측 종점의 가상 전진거리, `progress_rate_mps`는 첫 구간의 ν, `predicted_margin_m`은 예측점에서의 최소 경계 여유다.
- 계산 중 전략 상태가 바뀌거나 새 속도 상한을 넘으면 기존 결과를 버린다. mux에서 주행 명령을 확인한 경우에만 같은 16 ms 기한 안에 최신 전략으로 한 번 다시 계산한다. 기한을 넘기거나 새 계산도 무효이면 정지한다.
- 주행 중 acados QP 실패(status 4)가 발생하면 같은 모드에서 mux가 전달한 최근 정상 해를 최대 3개 비교한다. 각 해의 원래 차량 상태는 발행 시점에 100 ms 이내여야 한다. 경과한 구간을 제외하고 현재 상태에서 다시 적분한다. 가속 없이 기존 입력 변화 한계와 경로, 지도, 속도 검사를 통과한 후보 중 비용이 가장 낮은 해의 첫 명령만 한 주기 사용한다. 정지 상태에서 출발하거나 복구 명령을 재사용할 수 없다.
- 복구 시 `/mpc/diagnostics`에 `status=fallback`, `fallback_age_ms`가 남는다. 전략 변경이나 상한 변경 후 재계산에 성공하면 `replanned_for`가 기록된다. `MPCC summary`의 `fallback_commands`와 `replanned_for`는 각각의 발행 횟수다.
- 타이어 피크 D는 정적 축 하중에 μ를 곱한다. 코드에서 atan2 분모 하한은 0.3 m/s다. 0.3~0.7 m/s에서 smoothstep으로 동역학 비중을 0에서 1로 바꾼다. 저속은 무게중심 기구학의 `rk=vx tanδ/L`, `vyk=lr rk`를 쓰고 r과 vy가 이에 수렴하는 시간은 0.04 s로 가정했다. RK4 내부 간격은 최대 4 ms다.
- `TRAILING`은 랩을 고려한 전방 간격과 상대 속도에 본선 기본 게인(목표 간격 1.5+0.10vx, P=0.5, D=0.25)을 사용해 상한을 더 낮춘다. 정적 표적은 속력 0으로 취급한다. 대상 유실, 비가시, 모호한 간격, 0.5 m 이하, Frenet 유실, FTGONLY 및 미지원 상태에서는 정지한다. PP 자동 전환은 없다.
- [Gym 어댑터](../jsnd_mpc/jsnd_mpc/control.py)는 첫 입력에 대해 속력 V에 `a_cmd/kp`를 더한다. 전진 중 가속·감속은 각각 `10 a_max/v_max`, `10 a_max/|v_min|`이고 정지 시 계수 10 대신 2를 쓴다. 로컬 속도 상한을 넘지 않는다. Gym은 2틱 지연 후 오차가 0.0001 rad를 넘으면 ±3.2 rad/s로 조향한다. 첫 입력의 `ωδ/40`을 누적하고 현재 조향각에서 1틱 변화량인 0.04 rad의 정수배로 도달할 수 있는 목표각을 보낸다. 누적 목표는 측정각 기준 ±1틱 안에 둔다. 급하게 조향을 풀어야 하는 추월에서는 ±3틱까지 허용한다. 상태 전환, 정지, mux 확인 실패 시 누적값을 초기화한다. 명목 모델의 연속 조향 예측과 Gym의 실제 움직임에는 차이가 남는다.
- [watchdog](../jsnd_mpc/jsnd_mpc/safety.py)은 monotonic 기준이다. 네이티브 솔버는 GIL을 놓고 단일 작업 스레드에서 실행된다. ROS 실행기는 완료 신호와 별도 2 ms 타이머로 16 ms 제한을 점검한다. 늦은 결과는 버리고 작업이 남아 있는 동안 새 요청을 쌓지 않는다. odom 100 ms, 전략 200 ms 초과, 시간 역행, 리셋, 유효한 후보가 없는 경우와 처리되지 않은 오류에는 상위 0 명령과 사유를 발행한다. 정상 입력과 새 해를 확인해야 다시 진행한다. 프로세스 전체 정지나 OS 지연을 막는 하드 실시간 보장은 없으며 mux는 명령과 패드 입력의 수신 시각을 계속 확인한다.
- 실차 MPCC의 mux는 LiDAR로 충돌까지의 시간을 계산하는 자동 E-Stop 필터를 연결하지 않는다. 운전자는 LB로 수동 전환하고 정지할 수 있다.

## 정적 장애물과 추월

`controller:=mpc`일 때만 [추월 설정](../jsnd_mpc/config/avoidance.yaml)을 기본 플래너와 상태 머신 설정 위에 적용한다. 정적 물체 가장자리에서 회피 목표점까지 희망 거리는 0.42 m다. 유효한 추월 경로는 장애물이 앞에서 사라진 뒤 최대 1.8초 유지한다. 이 유지 시간은 동적 추월에도 적용된다. `OVERTAKE`에서는 일반 주행과 같은 가속 범위를 적용하고 곡률에 따른 속도 상한을 `sqrt(2.0 / |κ|)`로 낮춘다. 예측 조향각속도는 ±2.0 rad/s다. 기존 경로의 더 낮은 속도와 정지 지시는 유지한다.

가상 장애물을 켠 경우 일반 주행과 추월에서도 예측 경로 초반을 발행 직전에 검사한다. 정적 물체 메시지가 없거나 0.2초를 넘기면 정지한다. 현재와 반응 시간 0.25초를 포함하는 예측 구간의 최대 속력으로 반응 거리와 제동 거리를 더한다. 저속에서도 검사 거리는 최소 1.50 m로 잡고 계산된 예측 경로 안에서 검사한다. Gym이 충돌로 판정하는 중심 거리보다 5 cm 더 여유를 둔다. 가상 물체의 원본 좌표로 명령을 차단할 수 있어 실제 라이다 인지 성능과 구분해야 한다. [반복 시험 결과](mpcc_iterations.md)에 해당 입력을 늦게 받는 실험도 기록했다.

고정 상한 해제 후 `/usr/bin/python3 racing_stack/jsnd_mpc/tools/gym_avoidance.py --matrix --sectors`의 정적 장애물 48개 조건에서 모두 추월과 복귀에 성공했다. 최소 충돌 반경 여유는 7.5 cm였다. `--sectors`를 빼고 경로 속도를 2 m/s로 제한한 비교 조건도 48개 모두 통과했다. 두 시험은 가상 장애물 좌표를 미리 알고 있으며, 일부 조건은 정지 명령으로 먼저 감속한 뒤 통과했다. 실제 인지 지연이나 움직이는 상대차의 회피 성능은 이 결과로 판단할 수 없다.

## 경로 이탈 시 저속 복귀

SIM에서 `controller:=mpc`를 선택하면 자동으로 적용된다. [설정 파일](../jsnd_mpc/config/controller.yaml)의 수치는 `test0` 시험용이다. 운전자 승인과 기존 정지 지시는 유지된다. 상태 머신이 선택한 `local_wpnts`에 복귀하며 상태 머신의 `RECOVERY` 상태와 별개로 동작한다.

| 조건 | MPCC 동작 |
|---|---|
| 경로와 거리 0.50 m 이상, 1.20 m 미만 | 예측 구간 1.475초에 대해 저속 복귀를 계산한다. 진입 거리만 mm 단위로 반올림한다. |
| 진행 방향 차이 1.05 rad 초과, 경로와 종방향 간격 0.50 m 이상 또는 거리 1.20 m 이상 | 복귀 명령을 차단한다. 경로 투영점 자체가 불연속으로 0.50 m 이상 바뀌는 경우도 정지 후 다시 확인한다. |
| 복귀 계산 성공 | 경로와 앞차가 허용한 속도에 0.55 m/s 상한을 추가한다. 조향각은 ±0.32 rad, 조향각속도는 ±1.20 rad/s로 제한하고 헤딩 가중치는 10으로 높인다. |
| 경로와 거리 0.10 m 이하이면서 방향 차이 0.20 rad 이하 | 일반 추종으로 돌아간다. 경로를 가로지를 때 바로 가속하는 현상을 줄인다. |

0.50 m 밖에서는 예측 종점이 현재보다 경로에 가까워져야 한다. 복귀 도중 0.50 m 안으로 들어오면 종점도 그 안에 있고 거리²과 (축간거리 × 방향 오차)²의 합이 줄어드는 경우에도 조향을 풀 수 있다. [지도 검사](../jsnd_mpc/jsnd_mpc/recovery_map.py)는 Gym과 선택한 프로필의 길이와 폭 중 각 축의 큰 값을 쓴다. 각 구간에서 차체 중심의 직선 이동과 최단 회전을 가정한다. 차체가 점유 셀, 미확인 셀, 지도 밖과 겹치면 정지한다.

가상 장애물이 켜져 있으면 [발행 전 검사](../jsnd_mpc/jsnd_mpc/safety.py)에서 두 장애물 메시지를 모두 확인한다. 누락되거나 0.20초보다 오래되면 정지한다. 움직이는 상대차의 범위를 관측 후 경과 시간과 예측 시간 동안의 이동 가능 거리만큼 모든 방향으로 넓히므로 멀어지는 차에도 정지할 수 있다. 복귀 도중 검사가 실패하면 속도와 조향 목표를 0으로 보내고, 속력 0.025 m/s 이하와 조향각 절댓값 0.025 rad 이하가 확인되면 다시 계산한다. RViz에서 초기 위치를 재설정하면 이전 복귀 상태를 지운다.

pitwall에는 `MPCC low-speed re-entry`, `MPCC ready` 또는 `MPCC stop`과 정지 사유가 표시된다. `/mpc/diagnostics`의 성공 메시지에서 `recovering`, `offset_m`, `recovery_end_m`을 확인한다. 마지막 값은 복귀 중 예측 종점과 경로 사이의 거리다.


## 검증과 기록

[Gym 비교와 복귀 시험](mpcc_benchmark.md)을 참고한다. 아래는 JSND 루트에서 실행한다. SIM 토픽은 같은 PC의 일반 JSND 터미널에서 명령별로 SIM 프로필을 지정한다. `--no-daemon`은 실차 프로필로 실행 중인 CLI 데몬을 우회한다.

```bash
/usr/bin/python3 -m pytest -q racing_stack/jsnd_mpc/test racing_stack/jsnd_mpc/test_ros racing_stack/stack_master/test
CYCLONEDDS_URI="file://$PWD/racing_stack/stack_master/config/SIM/cyclonedds.xml" \
  ros2 topic echo /mpc/diagnostics --once --full-length --no-daemon
```

잔차 데이터가 필요하면 별도 터미널에서 비동기 기록한다. 모드 판별과 입력 검증을 위해 mux 출력과 조작 토픽도 남긴다.

```bash
CYCLONEDDS_URI="file://$PWD/racing_stack/stack_master/config/SIM/cyclonedds.xml" \
  ros2 bag record -o "bags/jsnd_mpcc_$(date +%Y%m%d_%H%M%S)" \
  /mpc/parameters /mpc/diagnostics /mpc/residual /mpc/sim_state \
  /mpc/reference_path /mpc/predicted_path /mpc/footprint /mpc/prediction_markers \
  /car_state/odom /car_state/odom_frenet /behavior_strategy /global_waypoints_scaled \
  /vesc/high_level/ackermann_cmd /vesc/ackermann_cmd \
  /map /sim/static_obstacles /sim/dynamic_obstacles /sim/initialpose /ego/use_keyboard /joy /joy_keyboard
```

- `/mpc/parameters`는 시작 로그와 같은 프로필·파라미터·출처를 1 Hz로 기록한다. `/mpc/diagnostics`와 `/mpc/residual`도 JSON 형식의 std_msgs/String이다. `state_ns`, `strategy_ns`, `stamp_ns`는 각각 상태, 전략, 상위 명령의 ROS 시각이다. `solver_ms`는 최적화 구간, `cycle_ms`는 작업 제출부터 명령 발행과 진단 계산까지의 시간이다. `friction_utilization`은 합력 한계에 대한 최대 비율이고 `violation`은 제약 관련 정지 여부다.
- mux 출력이 있고 이전 명령이 확인됐거나 정지 명령이 있으면 `MPCC summary`를 1초마다 출력한다. `steer_tv_rad`는 Gym 조향각 변화량의 절댓값 합이고 `local_rms_mm`는 해가 유효한 주기의 선택 경로 대비 횡오차 RMS다. `stop_commands`는 사유별 정지 명령 횟수다. 정지 진단에도 최신 상태와 mux 값이 있으면 기록한다.
- 잔차는 [telemetry.py](../jsnd_mpc/jsnd_mpc/telemetry.py)에서 예측 시각을 사이에 둔 두 관측을 모두 받은 뒤 각도 래핑과 보간으로 계산한다. `observed - predicted`의 7개 성분과 vx,vy,r 부분을 별도 기록한다. `dt`는 첫 예측 간격이다. 두 관측 간격 40 ms 초과, 정지 또는 리셋 구간은 폐기한다. 시작 상태와 실제 명령 발행 사이에는 계산·통신 지연이 있다. Gym의 고정 물리 tick과 ROS 시계도 부하에 따라 어긋날 수 있다.
- `mux_match`는 잔차 기록 시점의 최근 mux 출력이 해당 상위 명령과 같은 헤더·속도·조향을 가지는지 나타낸다. GPR 학습은 `/mpc/diagnostics`의 상위 명령과 bag의 실제 mux 출력 구간을 직접 대조해 잔차를 다시 계산한다.

## MPC 모델 잔차 학습

MPC의 한 예측 구간에서 기준 차량 모델이 예측한 `vx`, `vy`, `yaw_rate`를 실제 관측에서 뺀다. 잔차를 관측 시간으로 나눠 변화율로 학습한다. 예측에는 GP 평균의 25%를 사용하고, 보정 시간은 학습에 사용한 제어 주기와 현재 예측 구간 길이 중 짧은 값으로 제한한다. 이는 25 ms 동작으로 학습한 보정량이 50–100 ms 예측 구간에서 커지는 것을 줄인다. GPR 입력은 무게중심의 `vx`, `vy`, `yaw_rate`, 제어 주기 중간의 예상 조향각, MPC 가속도 입력이다. 최대 48개의 대표 관측으로 평균을 계산하며, 학습 데이터가 드문 입력이나 저속에서는 보정량을 줄인다. 같은 보정이 SQP 동역학과 후보 궤적 검증에 적용된다.

### SIM과 실차에서 기록하고 적용하기

MPC로 주행하면서 각 환경의 터미널에서 아래 토픽을 기록한다. 학습과 별도 확인에 쓸 주행을 각각 저장한다. 수집 시 SIM에서는 mux 수신 시각에 맞춰 Gym의 차량 상태를 쓴다. 실차에서는 EKF 오도메트리를 후륜축에서 무게중심으로 변환하고, 조향 지연 설정을 기준으로 관측 구간 전체를 이동한다. 구동 지연은 별도로 추정하지 않는다. 실차 조향 상태는 VESC 서보 명령값에서 역산하며, 실제 바퀴 조향각 센서와는 차이가 있을 수 있다. 학습기는 mux가 전달한 MPC 명령만 사용하며 정지, 수동, 경계·복귀 상태 및 관측이 끊어진 구간은 제외한다.

```bash
# SIM
CYCLONEDDS_URI="file://$PWD/racing_stack/stack_master/config/SIM/cyclonedds.xml" \
  ros2 bag record -o sim_train /mpc/parameters /mpc/diagnostics \
  /vesc/ackermann_cmd /car_state/odom /mpc/sim_state

# CAR
ros2 bag record -o car_train /mpc/parameters /mpc/diagnostics \
  /vesc/ackermann_cmd /car_state/odom /vesc/sensors/servo_position_command
```

각 환경에서 평가용 bag을 한 번 더 기록한다. 빌드한 워크스페이스를 로드한 터미널에서 실행한다. bag이 여러 개면 마지막 bag을 검증에 사용한다. 하나만 주면 시간 순으로 나누고 분할 직전 0.25초를 학습에서 뺀다. 과거 기록에 `/mpc/parameters`가 빠졌으면 `--startup-log`를 bag마다 순서대로 한 번씩 지정한다. 과거 CAR 기록의 서보 보정값이 현재 설치본과 다르면 기록 당시 파일을 `--car-config`로 지정한다. `-o`를 생략하면 SIM은 `~/.ros/jsnd_mpc/gpr/sim.json`, 실차는 `~/.ros/jsnd_mpc/gpr/car.json`에 저장한다. `ROS_HOME`을 설정한 경우 `~/.ros` 대신 그 경로를 사용한다. 기존 모델 파일은 덮어쓰지 않으므로 재학습할 때 `-o`로 새 파일을 지정할 수 있다.

```bash
/usr/bin/python3 -m jsnd_mpc.train_gpr sim_train sim_validation
/usr/bin/python3 -m jsnd_mpc.train_gpr car_train car_validation

ros2 launch stack_master race.launch.xml map:=test0 sim:=true virtual:=false \
  controller:=mpc gpr:=on
ros2 launch stack_master race.launch.xml map:=실제맵이름 sim:=false \
  controller:=mpc gpr:=on
```

`gpr:=on`은 플랫폼의 기본 모델을 선택한다. `gpr_model:=/경로/모델.json`을 함께 지정하면 해당 파일을 선택한다. 선택된 파일이 없으면 런치를 중단한다. `gpr:=off`는 기준 모델을 사용한다. `gpr`을 생략하면 명시적으로 지정한 `gpr_model`만 적용된다.

학습 시 사용한 플랫폼, 차량 모델, 적분·제어 주기, 조향 지연과 CAR 서보 보정이 실행 때 일치해야 한다. 별도의 `calibration_file`로 데이터를 기록했다면 적용할 때 같은 차량 보정 파일을 지정한다. `/mpc/parameters`의 `gpr_points`에서 적용 여부를 확인한다. 학습 명령의 `corrected_rmse`는 실제 적용 강도로 계산하고 `raw_gp_rmse`는 GP 평균 전체를 사용해 계산한다. RMSE의 단위는 `vx`, `vy`가 m/s, `yaw_rate`가 rad/s다. 이 값은 관측 구간 예측 오차이므로 실제 주행의 횡오차, 랩타임과 복귀 진입 횟수는 별도 비교한다.

### 워밍업 1랩 후 기준 MPC 6랩 기록과 학습을 한 번에 실행하기

```bash
ros2 launch stack_master gpr_training.launch.xml map:=1_2_1 sim:=false
```

이 런치는 GPR을 끈 MPC와 기록기를 함께 실행한다. 첫 결승선 통과부터 시작하는 1랩은 워밍업으로 사용한다. 2–4랩은 `train`, 5–7랩은 `validation` MCAP으로 묶는다. 랩 분석기의 완료 신호로 bag을 나누며 두 bag에 `/mpc/parameters`, `/map`, `/global_waypoints_scaled`를 함께 남긴다. 7랩 종료 후 두 bag을 닫고 학습을 실행한다. 중간에 종료하면 그때까지 작성한 bag을 닫는다.

결과는 실행 디렉터리의 `bags/gpr/1_2_1/<실행시각>/gpr_model.json`에 저장되며, 로그에 실제 경로가 표시된다. `output_dir`로 상위 경로를 바꿀 수 있다. 실차 주행 승인은 기존 패드를 사용하고 7랩을 마치면 운전자가 차량을 정지한다. 학습 중에도 기준 MPC 런치가 실행 중이므로 `Saved MPCC GPR model`을 확인한 뒤 종료한다. 새 모델을 적용할 때는 로그에 표시된 파일을 지정한다.

```bash
ros2 launch stack_master race.launch.xml map:=1_2_1 sim:=false \
  controller:=mpc gpr:=on gpr_model:=/경로/gpr_model.json
```

SIM에서 같은 절차를 확인하려면 두 런치에 `map:=test0 sim:=true`를 지정한다. 수집할 때 `calibration_file`을 지정한 경우 적용할 때도 같은 값을 사용한다.

### 논문과의 대응

| 항목 | 논문 | 현재 구현 |
|---|---|---|
| 잔차 | 다음 관측과 기준 모델의 차이에서 종·횡속도와 요레이트 추출 | 같은 세 축을 추출하고 실제 관측 간격으로 정규화 |
| GP 입력 | 종·횡속도, 요레이트, 구간 중간 조향각, 구동 토크 | 구동 토크 대신 MPC가 요청한 가속도를 사용 |
| 학습 | 실제 주행 중 데이터를 갱신하고 GP 유도점을 배치 | 기록 후 오프라인에서 입력 공간을 고르게 덮는 관측을 최대 48개 선택하고 모델을 고정 |
| 최적화 | GP 평균으로 예측하고 불확실성을 전파해 확률 제약을 계산 | 평균으로 예측하고 분산은 오프라인 검증에서 계산. 기존 트랙·마찰 제약을 사용 |

[Kabzan 외, Learning-Based Model Predictive Control for Autonomous Racing, §III-B–C](https://www.research-collection.ethz.ch/server/api/core/bitstreams/7d0faa11-1667-481c-a497-ca7ef4611521/content)
