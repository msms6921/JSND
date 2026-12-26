# Jetson Orin Nano에서 측정한 JSND DDS 성능

2026-12-26에 ROS 2 Jazzy로 시험했다. 기준 코드는 `84c25be`이며 Jetson용으로 빌드한 acados를 사용했다. `rmw_cyclonedds_cpp` 2.2.4와 `rmw_fastrtps_cpp` 8.4.4를 비교했다. **전체 SIM에서 상태를 더 자주, 더 짧은 지연으로 받은 CycloneDDS를 채택했다.** 실차는 기존 CycloneDDS와 Wi-Fi 설정을 유지한다. 실차 주행과 무선 구간의 성능은 측정하지 않았다.

## 전체 스택

`test0`에서 RViz, 가상 상대차 기능, GP 예측을 포함한 29개 프로세스를 실행했다. 차량은 정지 상태로 두고 자율주행은 승인하지 않았다. 각 실행에서 지도, 차선 변경 플래너와 제어기 출력을 확인하고 6초를 더 기다린 뒤 25초 동안 별도 구독자로 측정했다. MPCC 순서는 Cyclone, Fast, Fast, Cyclone이었다.

| MPCC 측정값 | CycloneDDS | Fast DDS |
|---|---:|---:|
| 준비 시간 평균 | 19.93초 | 24.76초 |
| `/mpc/sim_state` 수신율 두 번 | 57.31, 54.80 Hz | 47.60, 47.56 Hz |
| 상태 메시지 수신 지연 중앙값 | 4.55 ms | 5.16 ms |
| 상태 메시지 수신 지연 95백분위 | 14.34 ms | 16.10 ms |
| 명령 시각부터 진단 메시지 수신까지 95백분위 | 25.60 ms | 27.65 ms |
| 장비 전체 CPU 사용률 평균 | 99.6% | 99.4% |
| 수신한 진단 중 유효한 제어 결과 | 0 / 1,808 | 0 / 1,764 |

지연은 두 번의 표본을 합쳐서 구했다. 메시지에 담긴 시각부터 Python 구독 콜백까지의 경과 시간으로, 발행 전 처리, 직렬화, 스케줄링과 수신 처리가 모두 포함된다. 16 ms의 MPCC 연산 제한과는 측정 구간이 다르다. 두 설정 모두 80 Hz의 Gym 목표와 50 Hz의 MPCC 제어 목표를 충족하지 못했다. DDS 설정을 바꾸면서 제어 주기와 watchdog은 그대로 두었다.

## Pure Pursuit 교차 확인

실차의 기본 제어기인 Pure Pursuit도 같은 맵과 SIM 기능으로 확인했다. Fast DDS와 CycloneDDS 순서로 25초씩 한 번 측정한 참고값이다. 수신율에는 정지 명령도 포함된다.

| 측정값 | CycloneDDS | Fast DDS |
|---|---:|---:|
| `/car_state/odom` 수신율 | 46.16 Hz | 33.48 Hz |
| `/vesc/high_level/ackermann_cmd` 수신율 | 41.48 Hz | 39.88 Hz |
| 명령 수신 지연 95백분위 | 13.62 ms | 15.32 ms |

## 메시지 전송 시험

별도 시험에서 송신 프로세스 1개와 수신 프로세스 3개를 사용했다. 2초 예열 후 10초씩 두 번 측정했다. 각 DDS에서 수신 10,200건을 모두 확인했다.

| 메시지별 수신 지연 95백분위 | CycloneDDS | Fast DDS |
|---|---:|---:|
| LaserScan 2,160개 거리값, 40 Hz | 1.54 ms | 1.63 ms |
| Odometry, 80 Hz | 2.64 ms | 2.73 ms |
| BehaviorStrategy 80개 경로점, 50 Hz | 4.37 ms | 4.19 ms |

송수신 프로세스의 CPU 시간 합계는 코어 하나를 100%로 두었을 때 CycloneDDS 116.3%, Fast DDS 111.3%였다. 이 시험에서는 Fast DDS가 CPU를 적게 쓰고 경로 메시지를 더 빨리 전달했다. 최종 선택은 전체 스택에서 측정한 수신율과 지연에 더 큰 비중을 두었다.

## 비교 조건과 배포

비교 시 두 설정 모두 로컬 장비, `OPENBLAS_NUM_THREADS=1`, `PYGLET_SHADOW_WINDOW=false`를 사용했다. 전체 스택은 시험 도메인 193, 메시지 시험은 192를 사용했다. Fast DDS는 기준 커밋의 `jsnd_mpc/config/loopback.xml`과 `LOCALHOST`, CycloneDDS는 [SIM 프로필](../stack_master/config/SIM/cyclonedds.xml)과 `SYSTEM_DEFAULT`를 사용했다. 결과는 이 장비와 두 프로필에 한정된다.

배포한 [공통 런치 설정](../stack_master/launch/stack_environment.launch.py)은 두 모드 모두 도메인 173을 지정한다. SIM은 루프백과 [CycloneDDS 발견 태그](https://cyclonedds.io/docs/cyclonedds/latest/config/config_file_reference.html#cyclonedds-domain-discovery-tag) `jsnd_sim`을 사용한다. SIM 29개 프로세스의 로드된 라이브러리와 도메인을 검사했고, 같은 PC의 실차 프로필에서는 SIM 노드가 검색되지 않았다. [실행 및 토픽 확인 방법](mpcc.md#sim-실행)을 참고한다.
