# JSND MPCC 차량 파라미터와 보정 절차

축거는 앞뒤 차축 사이 거리이고 윤거는 좌우 바퀴 중심 사이 거리다. 전장·전폭은 차체 외곽 치수다. 팀이 지정한 플랫폼은 개조한 Traxxas Ford Fiesta ST Rally RTR 1/10 4WD w/TQ 2.4GHz 기반 RoboRacer다. 아래의 **실측**은 사용자가 제공한 팀 기록을 뜻한다. 이번 작업에서 실제 차량을 측정하지 않았다.

## 프로필 선택

기준 소스는 JSND `8571d86`이다. [vehicles.yaml](../jsnd_mpc/config/vehicles.yaml)의 프로필이 [vehicle.py](../jsnd_mpc/jsnd_mpc/vehicle.py)에서 읽을 `stack_master/config` 하위 디렉터리를 정한다. SIM에서는 두 프로필을 모두 쓸 수 있다. [실차 MPCC](mpcc.md#실차-mpcc)는 `jsnd_car`를 사용한다.

| 구분 | `sim` 기본값 | `jsnd_car` 비교 실험 |
|---|---|---|
| 예측 모델 출처 | [SIM/dynamics.yaml](../stack_master/config/SIM/dynamics.yaml) | [CAR/dynamics.yaml](../stack_master/config/CAR/dynamics.yaml) |
| 타이어 B, C 출처 | [SIM/racecar_f110.ini](../stack_master/config/SIM/racecar_f110.ini) | [CAR/racecar_f110.ini](../stack_master/config/CAR/racecar_f110.ini) |
| 표시 및 경계 여유 진단 | SIM 모델 외곽 0.580 × 0.2032 m | 팀 실측 외곽 0.530 × 0.290 m |
| Gym 물리와 충돌 판정 | SIM | SIM |

[gym_bridge_launch.py](../race_utils/unicorn_gym/f1tenth_gym_ros/launch/gym_bridge_launch.py)가 `SIM/dynamics.yaml` 경로를 넘기고 [gym_bridge.py](../race_utils/unicorn_gym/f1tenth_gym_ros/f1tenth_gym_ros/gym_bridge.py)가 이 값을 `gym.make(params=...)`에 전달한다. [base_classes.py](../race_utils/unicorn_gym/f1tenth_gym/gym/f110_gym/envs/base_classes.py)는 차간 충돌용 꼭짓점을 모델 길이와 폭에서 계산한다. MPCC가 읽는 보정은 Gym에 쓰지 않는다. Gym 외곽은 무게중심이 직사각형 중심에 있다고 가정한다. `jsnd_car`는 차체 중심이 축간 중앙(무게중심보다 0.018 m 앞)에 있다고 보고, 경계·지도·장애물 검사에서 무게중심 기준 길이를 0.530 m에서 0.566 m로 늘려 실제 앞범퍼까지 포함한다. 앞뒤 오버행은 미측정이다. 코너에서 경로 좌표와 실제 경계의 대응이 검증되지 않은 여유 거리는 진단에만 쓴다.

## 기본값과 용도

파일명 앞의 디렉터리를 생략한 행은 두 프로필에 공통이다. rad는 라디안, 1은 무차원이다.

| 출처와 키 | 값과 단위 | 성격 | MPCC에서의 사용 |
|---|---|---|---|
| `SIM/dynamics.yaml`의 `lf, lr` | 0.15875, 0.17145 m | 모델 | 예측 모델의 무게중심부터 각 축까지 거리, 합 0.33020 m |
| `CAR/dynamics.yaml`의 `lf, lr` | 0.180, 0.144 m | 축별 하중 실측(앞 1.80 kg, 뒤 2.25 kg, 2027-01-02) | 예측 축거 0.324 m. 무게중심은 축간 중앙에서 0.018 m 뒤 |
| `SIM/dynamics.yaml`의 `length, width` | 0.580, 0.2032 m | 모델 | SIM 외곽 진단 |
| `CAR/dynamics.yaml`의 `length, width` | 0.520, 0.290 m | 모델 | 비교 기록. 실측 전장이 모델보다 0.010 m 길다 |
| `vehicles.yaml`의 `jsnd_car.measured.length_m, width_m` | 0.530, 0.290 m | [팀 줄자 실측](https://app.notion.com/p/F1TENTH-2026-ROBORACER-322cbd90b47a80f1b682e1ef10dd3372?p=353cbd90b47a80f1b682e1ef10dd3372&pm=s) | 차체 외곽에만 사용 |
| `dynamics.yaml`의 `m` | SIM 3.47 kg, CAR 4.05 kg | SIM 모델, CAR 실측(2027-01-02) | 종·횡가속도와 정하중 |
| `dynamics.yaml`의 `I` | 0.04712 kg·m² | 모델 | 요가속도 |
| `dynamics.yaml`의 `mu` | 1.0489 [1] | 모델 | 타이어 축별 피크와 합력 한계 |
| `dynamics.yaml`의 `h` | 0.074 m | 모델 | Gym 하중 이동에 사용. MPCC는 정하중 근사 |
| `dynamics.yaml`의 `C_Sf, C_Sr` | 4.718, 5.4562 [1, rad 입력] | Gym 모델 계수 | 미사용. Gym 식에서 마찰·하중과 결합되므로 그대로 N/rad로 해석할 수 없다 |
| `dynamics.yaml`의 `s_min/max, sv_min/max` | ±0.4189 rad, ±3.2 rad/s | 모델 | 프로필 한계. 제어기 제한을 별도로 적용 |
| `dynamics.yaml`의 `a_max, v_switch` | 9.51 m/s², 7.319 m/s | 모델 | 구동 한계, Gym 가속도 포화 전환 속도 |
| `dynamics.yaml`의 `v_min, v_max` | −5, 20 m/s | 모델 | Gym 속도 응답 환산. MPCC 주행 범위는 전진만 |
| `vehicles.yaml`의 `low_mps, high_mps` | 0.3, 0.7 m/s | 가정 | Gym의 0.5 m/s 분기 부근에서 저속 모델 연결 |
| `racecar_f110.ini`의 `tire_params_mintime.B_front, B_rear` | 7.4, 7.4 rad⁻¹ | 계획 | 두 축의 초기 B |
| 같은 항목의 `C_front, C_rear` | 1.2, 1.2 [1] | 계획 | 두 축의 초기 C. E 계수는 생략 |
| `vehicle.py`의 `df, dr` | SIM 18.539, 17.166 N, CAR 18.521, 23.152 N | 정하중 가정 | 축 전체의 피크 횡력 |
| `vehicles.yaml`의 `jsnd_car.battery` | 11.1 V 3S 8000 mAh 120C LiPo 1개 | [구매 목록·사양](https://app.notion.com/p/3aacbd90b47a8035a7e9db1a6c42409a) | 구성 기록만 유지 |

초기 피크는 중력가속도 9.81 m/s²로 `Df = μ m g lr / (lf + lr)`, `Dr = μ m g lf / (lf + lr)`에서 얻는다. 각 축의 작은 슬립각 기울기는 `BCD` N/rad다. 제동·가속에 따른 앞뒤 하중 이동, 좌우 하중 이동, 노면 변화는 여기에 반영되지 않는다. 팀 섀시 메모에는 VXL로 기재되어 품번, 모터, ESC, 실제 배터리 구성이 확정되지 않았다. 순정 질량이나 구동 특성, 실측 외형으로부터 동역학 계수를 추정하지 않았다.

## PP, 플래너, VESC 값과의 구분

| 출처와 키 | 값과 단위 | 성격 및 기존 사용처 | MPCC 사용 |
|---|---|---|---|
| `SIM/vehicle_config.yaml`, `CAR/vehicle_config.yaml`의 `/**.ros__parameters.wheelbase` | 0.33 m, 0.324 m | ROS 노드 설정. SIM은 반올림 | 미사용 |
| [controller_manager.py](../controller/controller/controller_manager.py)의 `wheelbase` | 0.321 m | PP 기본값 | 미사용 |
| `CAR/racecar_f110.ini`의 `veh_params.mass, v_max` | 4.05 kg, 15 m/s | 계획 속도 분포 계산과 궤적 검사 | 미사용 |
| 같은 항목의 `length, width` | 0.52, 0.18 m | 계획 궤적 검사. SIM은 0.535, 0.30 m | 미사용 |
| `CAR/racecar_f110.ini`의 `vehicle_params_mintime.track_width_front, track_width_rear` | 0.228, 0.228 m | 최소시간 계획의 좌우 휠 속도·모멘트 계산용. SIM은 양쪽 0.281 m | 미사용 |
| 같은 항목의 `delta_max` | 0.34 rad | 최소시간 계획 조향 한계 | 직접 로드하지 않음. 제어기 초기 한계를 별도 지정 |
| 같은 항목의 `t_delta, t_drive, t_brake` | 각 0.1 s | 최소시간 계획에서 입력 변화율 한계 계산용 | 미사용 |
| [CAR/veh_dyn_info/ggv.csv](../stack_master/config/CAR/veh_dyn_info/ggv.csv)의 `ax_max_mps2, ay_max_mps2` | 5.0, 4.5 m/s² | 계획 속도 분포와 궤적 검사 | 미사용 |
| [CAR/vehicle_config.yaml](../stack_master/config/CAR/vehicle_config.yaml)의 `speed_to_erpm_gain, speed_to_erpm_offset` | 4614 eRPM/(m/s), 0 eRPM | VESC 변환 설정 | 미사용 |
| 같은 파일의 `speed_max, speed_min` | ±23250 eRPM | VESC 명령 제한, 환산 약 ±5.04 m/s | 미사용 |
| 같은 파일의 `steering_angle_to_servo_gain, steering_angle_to_servo_offset` | −0.99 rad⁻¹, 0.4870 [1] | 서보 변환 설정 | 미사용 |

- `race.launch.xml`, `final.launch.xml`, `quali.launch.xml`에서 PP 노드에는 `vehicle_config.yaml`이 전달되지 않는다. `controller.yaml`과 본선의 `dynamic_controller.yaml`에도 축거 덮어쓰기가 없어 세 launch의 PP 기본 실효값은 모두 0.321 m다.
- `raceline_generator.launch.xml`에서 [global_planner_node.py](../planner/gb_optimizer/gb_optimizer/global_planner_node.py)가 기본적으로 `mincurv_iqp`를 고른다. [trajectory_optimizer.py](../planner/gb_optimizer/gb_optimizer/global_racetrajectory_optimization/trajectory_optimizer.py)의 일반 경로에서 `calc_vel_profile`, `check_traj`가 위 계획 데이터를 사용한다. 이미 생성된 경로를 읽는 레이스 중 해당 수치가 제어기 한계로 자동 설정되지는 않는다.
- `vehicle_params_mintime`은 `enable_mintime:=true` 분기 전용이다. 현재 CAR INI의 이 항목은 여는 중괄호 뒤에 주석이 있어 플래너의 `json.loads`로 읽으면 파싱 오류가 난다. 이 분기의 사용처는 [opt_mintime.py](../planner/gb_optimizer/gb_optimizer/global_racetrajectory_optimization/opt_mintime_traj/src/opt_mintime.py) 코드 기준이다. 원본은 보존했고 MPCC는 두 INI에서 정상 파싱되는 `tire_params_mintime`만 읽는다.
- [팀 보정 절차](https://app.notion.com/p/3b4cbd90b47a80b6a65ed9ff5fac952f)와 [추가 메모](https://app.notion.com/p/3bbcbd90b47a80d98998c3b5e798c419)는 수동 주행 기반 추정 기록이다. 저장소에서 최종 보정 로그는 확인하지 못했다. 위 값은 YAML 설정이고 속도는 명령 환산값이다. 기존 요레이트 추정치가 약 18.5% 낮고 약 120 ms 늦었다는 주석은 조향 시정수의 근거로 사용하지 않는다.

## 보정 파일

[calibration.example.yaml](../jsnd_mpc/config/calibration.example.yaml)을 작업용 파일로 복사하고 측정한 프로필과 키만 채운다. SIM 실행 명령에 `vehicle_profile:=jsnd_car calibration_file:=/절대경로/calibration.yaml`을 추가한다. `sim`도 같은 키를 지원한다. 빈 키는 기본 출처와 값을 유지한다. 출처는 시작 로그의 `sources`에서 항목별로 확인한다. 파일 경로는 값의 출처를 뜻하고 측정 품질을 보증하지 않는다.

- 질량·관성·축거 및 타이어 계수는 예측용이다. `lf_m + lr_m`은 해당 프로필의 `wheelbase_m`과 1 µm 이내로 맞춰 입력한다. 축거 자체가 바뀌면 세 값 모두 기입한다. 질량과 무게중심을 보정하면 별도로 지정하지 않은 D가 다시 계산된다.
- 구동·조향 응답은 `drive_accel_max_mps2`, `steering_rate_max_radps`, `steering_max_rad`로 실효 한계를 보정한다. 지연 및 시정수 식별은 별도 작업이다. 이 값은 Gym의 내부 PID 계수를 덮어쓰지 않는다.
- 단위가 붙은 키를 사용하고 값은 숫자만 입력한다. 알 수 없는 키, NaN·Inf, 음수 질량·관성, 1/10 차체에서 예상 범위를 벗어난 값은 거부한다. 단위 범위 검사는 계측값 자체를 검증할 수 없으므로 보정 로그와 대조한다.

## 추가 실측 항목

| 항목 | 확인 방법 |
|---|---|
| 탑재 상태 질량·축별 하중·무게중심 | 주행 장비와 배터리를 장착하고 평지에서 네 바퀴 저울의 합과 전후 축별 합을 기록한다. 측정 축거와 정하중 비로 축별 거리를 검산한다 |
| 축거·윤거·오버행 | 바퀴 중심 사이를 직접 재고 차축에서 앞뒤 끝까지의 길이를 따로 측정한다 |
| 요 관성 | 탑재 상태의 이중 진자 주기와 지지 간격으로 추정하고 반복 분산을 보고한다 |
| 타이어 유효 반경·슬립 | 하중 상태의 여러 바퀴 회전수와 외부 거리 기준을 대조한다. 저슬립 직선과 코너를 분리한다 |
| 조향 중립·범위·지연 | 시간 정렬된 명령과 실제 바퀴 영상 또는 각센서에서 좌우 포화, 응답 개시, 상승 시간을 각각 구한다 |
| 구동·제동 및 타이어 계수 | 기존 주행 로그에서 속도 변화율과 지연을 분리하고, 횡속도·요레이트와 외부 위치가 모두 있는 구간에서 노면별 B·C·D를 추정한다. 독립 구간으로 검증한다 |
