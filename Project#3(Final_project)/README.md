# Final Project — 로봇 자율주행: 고수준 판단 및 저수준 제어

[강사님 과제 안내](https://github.com/kyu-rae-kim/GachonUniv-Robotics/tree/main/Final_Project) | [Project #1](../Project%231/README.md) | [Project #2](../Project%232/README.md)

## 1. 프로젝트 개요

ESP32의 저수준 LiDAR 장애물 회피부터 ROS 2의 FSM 기반 회피·SLAM, Nav2 Costmap 및 MPPI 튜닝, Behavior Tree 기반 복구까지의 과정을 정리했다. 이번 제출 범위는 실습 1~4번이며, 실제 로봇 통합 자율주행은 범위에서 제외한다.

| 실습 | 내용 | 자료 및 검증 상태 |
| --- | --- | --- |
| 1 | ESP32 저수준 장애물 회피 | demo6 및 실물 시연 확보 |
| 2 | 탈출 기재를 포함한 FSM 및 custom_world 매핑 | 동기 저장소의 개선 코드·영상·검증 기록을 출처와 함께 취합; 본 통합본 재실행 전 |
| 3 | narrow_world 동서남북 네 방 자율주행 | 기존 성공 설정 및 시연 영상 유지 |
| 4 | BT 기반 Navigation Recovery | 기존 개선 BT 및 두 가지 성공 시연 유지 |

## 2. 개발 환경

- Ubuntu 24.04 / ROS 2 Jazzy, Gazebo Harmonic, TurtleBot3 Burger, RViz2
- SLAM Toolbox, Nav2, ROS-Gazebo Bridge, robot_state_publisher, colcon, rosdep
- Project #1: ESP32, 2D LiDAR, 4륜 이동 로봇, Arduino IDE
- Groot2: Behavior Tree XML 확인 및 편집

## 3. 실행 환경 준비

```bash
git clone https://github.com/tngur0114/Robotics-202534102.git
cd "Robotics-202534102/Project#3(Final_project)/robot_navigation"
source /opt/ros/jazzy/setup.bash
cd colcon_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select final_project
source install/setup.bash
cd ..
```

별도 작업공간에 복사할 때는 경로 구조를 그대로 유지한다. `worlds/`는 강사님 요구에 따라 setup.py 설치 대상에 포함하지 않는다. Launch 파일의 패키지 설정은 get_package_share_directory()로 찾고 지도, BT, RViz 및 world는 스크립트에서 실제 경로를 전달한다.

```bash
# 위 robot_navigation 폴더에서 실행
WS="$HOME/robot_navigation/colcon_ws"
mkdir -p "$WS"/{src,map,behavior_trees,rviz} "$WS/../scripts"
cp -a colcon_ws/src/final_project "$WS/src/"
cp -a colcon_ws/map/. "$WS/map/"
cp -a colcon_ws/behavior_trees/. "$WS/behavior_trees/"
cp -a colcon_ws/rviz/. "$WS/rviz/"
cp -a scripts/. "$WS/../scripts/"
```

## 4. 이론적 배경 및 실습 결과

### Project #1 — 저수준 장애물 회피

ESP32에서 47바이트 LiDAR 패킷을 읽고 헤더 및 CRC를 검사한 뒤 12개 측정점의 각도·거리를 파싱한다. 장착 방향에 맞춰 앞 180°, 좌 90°, 우 270°, 뒤 0°를 기준으로 각 방향의 70° 영역을 세 구간으로 나누고 유효 데이터를 확인한다. FSM으로 모터 PWM을 직접 제어한다.

| 상태 | 동작 및 전이 조건 |
| --- | --- |
| STOPPED | 새 스캔 확인 후 전방 450 mm 초과 시 전진, 회전 또는 후진 가능 여부 판단 |
| FORWARD | 전방 350 mm 이하이면 정지 |
| TURNING | 회전 방향과 전체 최소 거리 220 mm 초과 시 회전; 최대 350 ms |
| REVERSING | 후방 450 mm 초과 시 후진; 최대 400 ms, 후방 350 mm 이하이면 정지 |

출발·정지 거리 기준을 다르게 해 경계에서의 진동을 줄였고, 패킷 150 ms 또는 스캔 400 ms 타임아웃에는 정지한다. 초기 PWM 200 이후 전진 160, 회전 175, 후진 150을 적용한다.

- [최종 Arduino 코드 demo6](robot_navigation/firmware/arduino/demo6/demo6.ino)
- [알고리즘 수도코드 PDF](docs/project1_pseudocode.pdf)
- [시연 영상](docs/videos/project1_demo.mp4)
- [기존 개선 과정](../Project%231/README.md)

아래 그림은 동기 저장소의 Project #1 수도코드 시각화 자료를 취합한 것이다.

![Algorithm 1](docs/images/pseudocode_algorithm_1.png)
![Algorithm 2](docs/images/pseudocode_algorithm_2.png)

Arduino IDE에서 demo6.ino를 열고 ESP32 보드를 선택한다. 실제 로봇 배선과 센서 방향이 일치하는지 확인하고 바퀴를 들어 안전하게 시험한다.

### ROS 2 FSM 및 Custom World Mapping

LiDAR `/scan`과 Odometry `/odom`을 입력으로 받아 장애물 회피 노드가 `/cmd_vel`을 생성한다. SLAM Toolbox는 스캔과 TF로 `/map`을 작성하고 RViz2가 이를 시각화한다. 지도는 주행 판단이 아니라 시연의 관측 면적 확인에 사용한다.

| 코드 | 역할 |
| --- | --- |
| [simple_escape.py](robot_navigation/colcon_ws/src/final_project/final_project/simple_escape.py) | 본인 수업 실습 원본, MOVE/TURN/ESCAPE |
| [simple_escape_baseline.py](robot_navigation/colcon_ws/src/final_project/final_project/simple_escape_baseline.py) | 동기 비교 제어기: 두 번의 회전 후 후진 및 150° 회전 |
| [simple_escape_fixed.py](robot_navigation/colcon_ws/src/final_project/final_project/simple_escape_fixed.py) | 동기 개선 제어기: 방문 격자, 정체 감지, 후보 방향 평가 및 실제 이동 검증 |

기존 회피는 기준 위치에서 0.10 m 이상 이동하면 회전 횟수가 초기화되어 반복 경로에 빠질 수 있다. 개선본은 0.45 m 격자의 방문 횟수와 최근 24개 방문 기록을 사용한다. 같은 셀을 3회 이상 방문하거나 10개 이상 기록에서 재방문 비율이 75% 이상이면 반복 경로를 표시한다. 약 8초 동안 이동이 0.18 m 미만인 경우도 별도 감지한다.

후보 방향은 15° 간격으로 평가하고 ±25° 범위의 최소 거리가 0.38 m 미만이면 제외한다. 여유 거리와 예상 위치의 방문 횟수(1/(1+n))를 함께 고려하여 회전 방향을 선택한다. 탈출에서는 미방문 구역의 가중치를 높인다.

![FSM diagram](docs/images/item2_fsm.svg)

| 상태 | 전이 조건 |
| --- | --- |
| MOVE | 전방 0.30 m 초과 시 전진, 장애물은 TURN, 반복 방문·정체·반복 회전은 ESCAPE_BACK |
| TURN | 목표 yaw 오차 0.07 rad 이내이면 MOVE |
| ESCAPE_BACK | 후방 0.32 m 초과에서 최대 1.4초 또는 0.16 m 후진 후 ESCAPE_TURN |
| ESCAPE_TURN | 목표 yaw 도달 후 ESCAPE_FORWARD |
| ESCAPE_FORWARD | 0.75 m 이동하면 MOVE; 장애물 또는 12초 초과 시 재탈출 |
| STOP | 회전 15초 초과 또는 탈출 재시도 한계 도달 시 정지 |

센서 수신이 0.8초 이상 지연되면 0속도를 보낸다. 다른 /cmd_vel 발행자가 감지되면 주행을 비활성화한다. 이 개선 코드는 Gazebo용이며 실제 로봇에 바로 적용하지 않는다.

#### 2번 실행 방법

Jazzy 터미널 두 개에서 robot_navigation 폴더를 기준으로 실행한다. 기존 Narrow World 및 Nav2는 먼저 종료한다.

```bash
# 터미널 1: 시뮬레이션, SLAM, RViz, 개선 제어기 (정지 상태)
bash scripts/mapping.sh prepare
# 비교 제어기를 실행할 경우: bash scripts/mapping.sh prepare controller:=baseline
```

```bash
# 터미널 2: 토픽 확인 후 주행
bash scripts/mapping.sh inspect
bash scripts/mapping.sh start
# 녹화 후 주행 정지, 지도 저장
bash scripts/mapping.sh stop
bash scripts/mapping.sh save item2_mapping_result
```

기본 ROS 도메인 82, Gazebo partition item2-82를 사용한다. 다른 도메인이 필요하면 모든 터미널에 동일하게 ITEM2_DOMAIN을 지정한다. 2번은 TwistStamped 브리지를 별도로 사용하며, 3~4번의 기존 Twist 브리지, 세계 파일, RViz 및 지도와 분리하였다. 새 지도는 map/item2_mapping_result.yaml 및 .pgm으로 저장한다.

#### 2번 시연 자료 및 결과

![동기 저장소 매핑 참고 이미지](docs/images/item2_mapping_result.png)

- [개선 전 반복 주행 영상](https://github.com/wjdals05/Robotics-202534003/blob/main/final_project/docs/videos/2_Local%20minima.webm)
- [개선 후 자동 매핑 영상](https://github.com/wjdals05/Robotics-202534003/blob/main/final_project/docs/videos/2_feedback%20auto.webm)
- [원본 검증 기록 취합](docs/item2_validation.md)
- [예행 주행 지도](robot_navigation/colcon_ws/map/item2_reference/custom_map.yaml)
- [1~2번 참고 발표 PDF](docs/item1_2_reference.pdf) (동기 자료)

동기 저장소의 2026년 12월 13일 기록에서는 탈출 6회 중 5회 복귀를 확인했고, 마지막 시도는 종료되어 미검증이다. 개선 주행의 관측 면적은 1.83 m²에서 20.07 m²로 증가했다. 비교 영상의 종료 시간이 다르므로 동일 시간 기준 성능 개선이나 전체 탐색 완료는 입증되지 않았다. 이 수치는 원본 기록이며 본 통합본의 실측값이 아니다. 영상은 대용량 전송 제한으로 원본 링크를 사용한다.

### Narrow World Navigation

`narrow_world.world`에서 TurtleBot3 Burger가 Nav2 목표를 받고 동서남북 네 방을 방문하도록 구성했다. 초기에는 북쪽(+X)의 약 0.31 m 게이트 앞에서 로봇이 전진과 후진을 반복했다. 주행 로그에는 전역 경로 재계획 실패와 제어 진행 부족이 나타났다. 반경 및 Local 해상도를 바꾼 중간 설정과 MPPI 경로 critic만 조정한 설정에서도 게이트 통과가 반복해서 막혔다.

원형 모델의 반경을 줄이는 방식은 로봇의 진행 방향에 따른 폭 차이를 표현하지 못한다. 최종 설정은 Burger 모델의 본체와 바퀴를 덮는 직사각형 footprint를 사용한다. 로봇 기준점에서 뒤쪽은 −0.105 m, 앞쪽은 +0.041 m이며 좌우는 각각 0.090 m다. 앞뒤 길이가 다른 것은 본체 중심이 로봇 기준점보다 뒤에 있기 때문이다. Local과 Global 모두 같은 footprint와 0.005 m 패딩을 사용했다.

#### Costmap 비교

변경 전은 [Project #2 STEP 1](../Project%232/colcon_ws/experiments/costmap/step1_robot_radius.yaml), 변경 후는 [Narrow World 최종 설정](robot_navigation/colcon_ws/src/final_project/config/narrow_gate_footprint.yaml) 기준이다.

| 파라미터 | STEP 1 Local | STEP 1 Global | 최종 Local | 최종 Global |
| --- | ---: | ---: | ---: | ---: |
| `resolution` | 0.05 m | 0.05 m | 0.025 m | 0.05 m |
| 로봇 형상 | 원형 반경 0.15 m | 원형 반경 0.15 m | 직사각형 footprint | 직사각형 footprint |
| `footprint_padding` | 명시 안 함 | 명시 안 함 | 0.005 m | 0.005 m |
| `inflation_radius` | 0.70 m | 0.70 m | 0.35 m | 0.55 m |
| `cost_scaling_factor` | 3.0 | 3.0 | 5.0 | 3.0 |

Global Costmap은 제공 지도의 0.05 m 해상도를 유지하고 벽 주변 비용을 비교적 넓게 반영해 여유 있는 전역 경로를 유도한다. Local Costmap은 근거리 장애물을 0.025 m 격자로 표현한다. 더 작은 inflation 반경과 더 큰 감쇠 계수를 적용해 벽에서 멀어질수록 비용이 빨리 낮아지도록 했다. 게이트 중앙의 후보 궤적에 양쪽 벽의 비용이 과도하게 겹치는 현상을 줄이려는 설정이다.

#### MPPI와 진행 검사 비교

| 파라미터 | Project #2 STEP 1 | Narrow World 최종 |
| --- | ---: | ---: |
| `CostCritic.cost_weight` | 3.81 | 3.81 |
| `CostCritic.consider_footprint` | `false` | `true` |
| `PathAlignCritic.cost_weight` | 14.0 | 10.0 |
| `PathFollowCritic.cost_weight` | 5.0 | 7.0 |
| `vx_std` / `wz_std` | 0.20 m/s / 0.40 rad/s | 0.12 m/s / 0.25 rad/s |
| `vx_max` / `vx_min` | 0.50 / −0.35 m/s | 0.30 / −0.12 m/s |
| `wz_max` | 1.90 rad/s | 1.10 rad/s |
| `required_movement_radius` / `movement_time_allowance` | 0.50 m / 10 s | 0.15 m / 15 s |

`CostCritic`은 궤적이 벽에 접근하는 비용을 평가하며, 최종 설정에서는 후보 궤적의 자세에 따라 footprint를 충돌 검사에 적용한다. `PathAlignCritic`의 가중치를 낮춰 전역 경로선에 다시 정렬할 여지를 주고, `PathFollowCritic`의 가중치를 높여 경로 앞쪽으로 진행하는 궤적을 선호하도록 구성했다. 속도 제한과 샘플링 노이즈 감소는 입구에서 큰 속도·회전 변화가 생길 가능성을 줄이려는 조정이다. 진행 검사기는 좁은 구간의 저속 정렬을 감안해 요구 이동 거리를 줄이고 허용 시간을 늘렸다. 세부 파라미터별 기여도는 독립적으로 계측하지 않았다.

#### 시연 결과

[Narrow World 발표용 시연 영상](docs/videos/narrow_world_1min.mp4)은 5분 8초 원본을 약 52초로 편집한 영상이다. RViz2와 Gazebo를 나란히 표시하고, Goal 번호와 구간별 재생 배속을 표시한다. 시연 로그에서 서(+Y) → 동(−Y) → 북(+X) → 남(−X) 순으로 방에 도달했다. 마지막 남쪽 목표는 영상 약 48초 지점에서 한 차례 중단된 뒤 다시 지정했으며, 마지막 프레임에서 `reached`를 확인했다.

별도 게이트 검증에서는 중앙에서 +X 방향으로 출발해 `(5.58, 0.01)` 목표를 두 번 시험했다. 두 번 모두 북쪽 게이트를 통과해 Nav2의 성공 상태가 반환됐고, 두 시험 모두 Recovery는 0회였다. 이 결과는 해당 구간과 출발·목표 조건을 대상으로 한다.

제출 구조로 취합한 별도 Docker 작업공간에서도 패키지를 새로 빌드하고 Gazebo와 Nav2를 분리 실행했다. 동일한 게이트 목표에 약 22초 만에 도달했고, Recovery는 0회였다.

#### Gazebo 실행 및 재현 (ROS 2 Jazzy)

Ubuntu 24.04 / ROS 2 Jazzy / Gazebo Harmonic 환경을 기준으로 한다. 시연에 성공한 Gazebo, RViz2, Nav2 분리 실행 방식을 사용하며, 초기 위치와 동서남북 목표는 RViz2에서 직접 지정한다. 목표 지정 이후 경로 계산, 장애물 회피 및 주행 제어는 Nav2가 자율적으로 수행한다.

##### 1. 실습 환경 준비

Jazzy가 설치된 실습실 PC에서는 저장소를 clone하고 Final Project의 robot_navigation 폴더에서 실행한다.

```bash
git clone https://github.com/tngur0114/Robotics-202534102.git
cd "Robotics-202534102/Project#3(Final_project)/robot_navigation"
source /opt/ros/jazzy/setup.bash
cd colcon_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select final_project
cd ..
```

Gazebo Harmonic, ROS-Gazebo Bridge, TurtleBot3 Gazebo, Nav2 및 RViz2가 설치되어 있어야 한다. 모든 터미널은 같은 ROS_DOMAIN_ID를 사용한다.

기존 Project #2 Jazzy Docker를 사용한다면 호스트의 저장소 루트에서 별도의 작업 복사본을 준비한다.

```bash
SOURCE="$PWD/Project#3(Final_project)/robot_navigation"
SIM_WS="$HOME/robot_navigation_jazzy/final_project_submission"
mkdir -p "$SIM_WS/colcon_ws" "$SIM_WS/scripts"
cp -a "$SOURCE/colcon_ws/"{src,map,behavior_trees,rviz} "$SIM_WS/colcon_ws/"
cp "$SOURCE/scripts/run_narrow_navigation" "$SIM_WS/scripts/"
```

위 경로는 기존 Project #2 Docker의 공유 폴더 구성을 전제로 한다. 호스트의 터미널 세 개에서 각각 아래 명령으로 Docker에 접속한다.

```bash
sudo docker exec -it --user "$(id -u):$(id -g)" \
  -e DISPLAY="$DISPLAY" -e HOME=/home/project02 -e LIBGL_ALWAYS_SOFTWARE=1 \
  -w /home/project02/robot_navigation/final_project_submission \
  project02_jazzy bash
```

Docker에서 GUI가 표시되도록 기존 X11 공유 및 접근 권한 설정이 되어 있어야 한다. Docker 내부에서는 아래 빌드를 한 번 실행한다.

```bash
source /opt/ros/jazzy/setup.bash
(cd colcon_ws && colcon build --symlink-install --packages-select final_project)
```

##### 2. 터미널별 실행

각 터미널에서 robot_navigation 폴더를 기준으로 다음 명령을 실행한다. 앞선 프로그램을 종료하지 않고 다음 터미널을 사용한다.

| 터미널 | 실행 명령 |
| --- | --- |
| 1 — Gazebo, Robot State Publisher, Bridge | `./scripts/run_narrow_navigation gazebo` |
| 2 — RViz2 | `./scripts/run_narrow_navigation rviz` |
| 3 — Nav2 (Non-composition) | `./scripts/run_narrow_navigation nav2 --gate-footprint` |

터미널 1에서 Burger 생성 및 센서 연결을 확인한 후 터미널 2와 3을 실행한다. RViz2는 example_costmap.rviz 기반의 final_config.rviz를 사용한다. Nav2는 use_composition=False로 실행하여 개별 프로세스로 구성한다. Navigation 및 Localization의 Lifecycle 활성화를 확인한다.

##### 3. 초기 위치 및 Goal 지정

1. RViz2의 2D Pose Estimate로 중앙 (0, 0) 및 +X 방향을 지정한다.
2. Nav2 Goal로 동(−Y), 서(+Y), 남(−X), 북(+X) 각 방 내부의 목표 위치를 직접 지정한다. 방문 순서는 자유롭게 정하고, 각 목표 도달 후 다음 목표를 지정한다.
3. 좁은 통로를 통과하는 주행 및 목표 도달을 Gazebo와 RViz2에서 확인한다.

31 cm 북쪽 게이트 비교 시험 목표는 (5.58, 0.01), +X 방향이다. 기존 비교 설정을 실행하려면 터미널 3의 옵션을 --baseline으로 바꾼다.

config/nav2_params.yaml은 Project #2의 비교 기준이고, Narrow World 성공 설정은 config/narrow_gate_footprint.yaml이다. 실제 PCB 로봇용 설정은 별도 검증한다. worlds/는 원본 보관용이며 setup.py 설치 대상에서 제외한다.

현재 정리는 기존 분리 실행 코드에서 통합 실행 및 자동 목표 지정 부분만 제거한 것이다. 정리 후의 코드로 새로 실행 시험하지는 않았다.

### Project #2 — Behavior Tree Recovery

기존 BT의 시스템 복구 조건에 시작 위치 오류를 포함하고, AMCL 재초기화·회전 관측·대기·Costmap 초기화로 이루어진 RelocalizationRecovery 분기를 추가하였다. 잘못된 Initial Pose 및 추가 장애물에 대한 대표 시연에서 목표 도달을 확인하였다. `InvalidStartPose`는 planner 오류 203(START_OUTSIDE_MAP), 205(START_OCCUPIED)를 시스템 Recovery 진입 조건에 추가한다. RoundRobin의 기존 Costmap 초기화, Spin, Wait, BackUp 사이에 RelocalizationRecovery(AMCL 전역 재초기화 → 180° 회전 → 2초 대기 → local/global Costmap 초기화)를 배치했다. 이후 상위 RecoveryNode가 Navigation을 다시 시도한다. 개별 노드 실행 순서와 복구 성공률은 정량 계측하지 않았다.

![기본 BT](docs/images/bt_baseline.png)
![개선 BT](docs/images/bt_improved_relocalization.png)

- [Initial Pose 오류 시연](docs/videos/Final_success_initial_pose.mp4)
- [추가 장애물 시연](docs/videos/Final_success_Auto_driving.mp4)
- [기존 Project #2 상세 README](../Project%232/README.md)

#### 4번 재현 방법

3번과 같은 분리 실행 환경에서 RViz2의 2D Pose Estimate를 의도적으로 잘못 지정하거나 Gazebo에서 경로에 장애물을 추가한 뒤 Nav2 Goal을 지정한다. 목표 도달 및 복구 동작을 확인한다. 기존 시연 영상은 Project #2의 검증 자료이며, Narrow World에서의 동일 실패 상황 재현은 별도 검증이 필요하다.

## 5. 제출 파일 구성 및 출처

| 파일 | 설명 |
| --- | --- |
| firmware/arduino/demo6/demo6.ino | 본인 Project #1 최종 Arduino 코드 |
| final_project/simple_escape.py | 본인 3_lidar 실습 원본 |
| final_project/simple_escape_baseline.py, simple_escape_fixed.py | 동기 비교 및 개선 FSM 코드 |
| launch/mapping.launch.py, scripts/mapping.sh | 동기 2번 실행 구성을 제출 경로에 맞게 수정 |
| config/mapper_params_online_async.yaml, mapping_gui.config, item2_burger_bridge.yaml | 2번 SLAM, Gazebo 및 TwistStamped 설정 |
| worlds/item2/custom_world.world, rviz/item2_mapping.rviz | 2번 전용 환경; 기존 파일과 분리 |
| map/item2_reference/custom_map.yaml, .pgm | 동기 예행 주행 지도 (개선 영상의 최종 지도 아님) |
| config/narrow_gate_footprint.yaml, nav2_params.yaml | 본인 3번 최종 및 비교 설정 |
| launch/narrow_gazebo.launch.py, nav_bringup_narrow.launch.py, scripts/run_narrow_navigation | 기존 3~4번 분리 실행 |
| behavior_trees/nav_to.xml, nav_thru.xml | 기존 Project #2 BT 설정 |
| map/narrow_map.yaml, .pgm, custom_map.yaml, .pgm | 본인 기존 시뮬레이션 지도 |
| docs/ | 수도코드, FSM 그림, BT 이미지, 시연 영상, 동기 참고 자료 |
| setup.py, package.xml, test/ | 실행 항목과 의존성 및 센서 콜백 테스트 |

동기 자료 출처: [wjdals05/Robotics-202534003 — final_project](https://github.com/wjdals05/Robotics-202534003/tree/main/final_project). 동기 코드·지도·그림·발표 자료 및 영상의 출처는 위에 표시했으며, 본인 독립 실험 결과로 표시하지 않았다. 원본 저장소에 별도의 라이선스가 명시되어 있지 않으므로 재배포 및 수업 제출 허용 여부는 확인해야 한다.

## 6. 제출 상태 및 남은 검증

- 1번: 본인 최종 코드, 수도코드, 시연 영상 확보.
- 2번: FSM 코드, 그림, 실행 설정 및 원본 시연 링크 취합. 통합본의 Jazzy 빌드와 Gazebo 재실행 필요.
- 3번: 기존 성공 Costmap/MPPI 설정 및 네 방 방문 영상 보존.
- 4번: 기존 수정 BT, 스크린샷, 초기 위치 오류 및 장애물 시연 영상 보존.

이번 취합에서는 실제 로봇 통합 자율주행 항목과 미완료 ESP-IDF 펌웨어 복사본을 제외했다. 강사님이 요구한 실기용 통합 Launch, 실측 지도 등은 이번 제출 범위 밖이다. 본인의 1~4번 전체 최종 발표 PDF는 별도 제출해야 한다. 동기 참고 PDF는 이를 대체하지 않는다. 기존 수업 폴더, Project #1 및 Project #2 원본은 변경하지 않았다.
