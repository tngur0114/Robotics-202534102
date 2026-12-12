# Final Project — 로봇 자율주행: 고수준 판단 및 저수준 제어

> 제출 구조 취합 초안. 현재 저장소에 존재하는 수업 및 프로젝트 파일을 우선 정리하였다. 실제 하드웨어 통합 실행 파일과 실측 지도는 추가해야 하며, 최종 통합 실행을 검증하지 않았다.

## 1. 프로젝트 개요

Project #1의 ESP32 기반 장애물 회피, ROS 2 FSM과 SLAM, Nav2의 Costmap 및 MPPI, Behavior Tree 기반 복구를 종합하고 Gazebo 기반 자율주행을 실제 로봇으로 확장하는 것이 목표이다.

## 2. 개발 환경 및 필수 의존성

- Ubuntu 24.04 / ROS 2 Jazzy (수업 및 Project #2 시뮬레이션 기준)
- Nav2, SLAM Toolbox, RViz2, robot_state_publisher, TF2, micro-ROS Agent, colcon
- Gazebo Harmonic 및 ROS-Gazebo Bridge (시뮬레이션 시)
- ESP-IDF 5.5.5 및 micro-ROS ESP-IDF Component 24.0.0 (기존 펌웨어 lock 기준)
- Groot2 및 Arduino IDE (각 프로젝트 검토용)

실제 로봇의 통신 방식, ROS_DOMAIN_ID, Agent 주소와 포트는 장비별 설정을 확인하여 맞춘다. 원본 수업 main.cpp는 Domain ID 12와 Int32 통신 예제이며 최종 LiDAR/Encoder/Motor 통합 펌웨어가 아니다. 새 sdkconfig에는 접속 정보를 복제하지 않았으므로 `idf.py menuconfig`로 설정한다. Wi-Fi 비밀번호를 다시 GitHub에 올리지 않는다.

## 3. 실행 방법 (통합 완료 후 적용할 경로 설계)

아래는 제출 디렉토리와 별도의 실제 작업공간을 사용하는 방법이다. 최종 Launch 파일과 실제 지도 및 odom 노드가 아직 없기 때문에 현재 단일 명령 실행은 불가능하다. 아래 cp 경로는 제안된 공통 런타임 위치이며, 완성될 Launch는 동일 경로를 Launch 인자 또는 환경에 따라 해석하도록 맞춰야 한다.

```bash
git clone https://github.com/tngur0114/Robotics-202534102.git
cd Robotics-202534102
SUBMISSION="$PWD/Project#3(Final_project)/robot_navigation/colcon_ws"
WS="$HOME/robot_navigation/colcon_ws"
mkdir -p "$WS/src" "$WS/behavior_trees" "$WS/map" "$HOME/.rviz2"
cp -a "$SUBMISSION/src/final_project" "$WS/src/"
cp "$SUBMISSION/behavior_trees/nav_to.xml" "$WS/behavior_trees/"
cp "$SUBMISSION/rviz/final_config.rviz" "$HOME/.rviz2/"
cp "$SUBMISSION/map/custom_map."{yaml,pgm} "$WS/map/"
cp "$SUBMISSION/map/narrow_map."{yaml,pgm} "$WS/map/"
# 실제 로봇으로 final_map을 생성한 뒤 YAML, PGM을 함께 복사
# cp "$SUBMISSION/map/final_map."{yaml,pgm} "$WS/map/"
source /opt/ros/jazzy/setup.bash
cd "$WS"
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select final_project
source install/setup.bash
# 전체 통합 완료 후 실행
# ros2 launch final_project full_navigation.launch.py
```

향후 full_navigation.launch.py는 패키지 내부 설정과 URDF에 대해 get_package_share_directory()를 사용하고, 별도 복사한 RViz 설정, BT XML, 지도 YAML은 명시적인 경로/Launch 인자로 받아야 한다. 실제 로봇은 use_sim_time=false로 실행하며, MCU/Agent 연결을 확인한 뒤 구동한다. worlds/는 보관용이며 setup.py 설치 대상에서 제외하였다.

### 수업용 실행 스크립트

강사님의 [수업가이드.ipynb](https://github.com/kyu-rae-kim/GachonUniv-Robotics/blob/main/%EC%88%98%EC%97%85%EA%B0%80%EC%9D%B4%EB%93%9C.ipynb) 44절, D절, E절을 기반으로 스크립트를 구성하였다. Arduino IDE와 Groot2는 가이드에서 지정한 /opt 경로에 설치되어 있어야 한다. idfsh는 ESP-IDF 5.5.5 활성화 스크립트를 ~/.espressif에서 찾으며, 다른 위치에 설치했거나 설치가 여러 개라면 IDF_ACTIVATE_SCRIPT 환경 변수에 사용할 파일의 절대 경로를 명시한다.

```bash
# 위 SUBMISSION 변수를 설정한 터미널에서 실행
mkdir -p "$HOME/robot_navigation/scripts"
cp "$SUBMISSION/../scripts/"{arduino-ide,groot2,idfsh} "$HOME/robot_navigation/scripts/"
chmod +x "$HOME/robot_navigation/scripts/"{arduino-ide,groot2,idfsh}
# 필요 시 직접 실행
"$HOME/robot_navigation/scripts/idfsh"
```

각 도구 자체의 설치나 시스템 링크 생성은 이 저장소에서 자동 수행하지 않는다. Arduino IDE 스크립트의 --no-sandbox 옵션은 강사님 가이드 원문에 따른 것이므로 신뢰할 수 있는 AppImage 및 환경에서만 사용한다.

## 4. 이론적 배경 및 프로젝트 결과

### Project #1 — 저수준 장애물 회피

ESP32에서 LiDAR 측정값을 처리하고 전방 장애물 감지, 방향 판단, 후진·회전 탈출을 조합하였다. 데모별 개선 과정은 [기존 Project #1 README](../Project%231/README.md)를 참조한다.

- [알고리즘 수도코드 PDF](docs/project1_pseudocode.pdf)
- [Project #1 시연 영상](docs/videos/project1_demo.mp4)

### ROS 2 FSM 및 Custom World Mapping

기존 simple_escape.py의 MOVE, TURN, ESCAPE 상태를 재사용한다. LiDAR 및 Odometry를 이용한 상태 전환 원리는 [2026-11-28 수업 자료](../20261128/README.md)를 참고한다. 해당 FSM의 최종 custom_world 매핑 영상과 FSM Diagram은 아직 취합되지 않았다.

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

기존 BT의 시스템 복구 조건에 시작 위치 오류를 포함하고, AMCL 재초기화·회전 관측·대기·Costmap 초기화로 이루어진 RelocalizationRecovery 분기를 추가하였다. 잘못된 Initial Pose 및 추가 장애물에 대한 대표 시연에서 목표 도달을 확인하였다. 개별 노드 실행 순서와 복구 성공률은 정량 계측하지 않았다.

![기본 BT](docs/images/bt_baseline.png)
![개선 BT](docs/images/bt_improved_relocalization.png)

- [Initial Pose 오류 시연](docs/videos/Final_success_initial_pose.mp4)
- [추가 장애물 시연](docs/videos/Final_success_Auto_driving.mp4)
- [기존 Project #2 상세 README](../Project%232/README.md)

### 실제 로봇 자율주행

실제 LiDAR Scan, Encoder 기반 Odometry 및 동적 TF, 정적 URDF TF, ROS2-MCU 구동 계층을 연결하여 Mapping 및 Navigation을 수행할 예정이며, 현재 저장소의 통신 실습 파일만으로는 실제 자율주행 성공을 확인할 수 없다.

## 5. 파일 설명

| 파일 | 출처 및 상태 |
| --- | --- |
| config/nav2_params.yaml | Project #2 STEP 1 시뮬레이션 성공 설정 (임시 참조) |
| config/narrow_gate_footprint.yaml | Narrow World 최종 Gazebo 설정 |
| final_project/simple_escape.py | 20261128 FSM 원본 |
| package.xml / setup.py / setup.cfg | 11_bt 기반 패키지명과 설치 경로 정리, worlds 미설치 |
| worlds/custom_world.world | Project #2 시뮬레이션 원본 |
| worlds/narrow_world.world | 강사님 sample_code/ROS/worlds 원본 |
| map/narrow_map.yaml, .pgm | 강사님 sample_code/ROS/map 원본 (해상도 0.05 m) |
| urdf/pcb_robot.urdf | 강사님 sample_code/ROS/urdf 원본 |
| scripts/arduino-ide, groot2, idfsh | 수업 가이드 기반 실행 스크립트 (idfsh 경로 일반화) |
| behavior_trees/nav_to.xml | Project #2 수정 BT |
| map/custom_map.yaml, .pgm | Project #2 custom_world 지도, YAML image 이름 동기화 |
| rviz/final_config.rviz | 20261206 example_costmap.rviz 원본 기반, Narrow World 분리 실행에서 사용 |
| launch/narrow_gazebo.launch.py | Gazebo, Robot State Publisher 및 Bridge 실행 |
| launch/nav_bringup_narrow.launch.py | Narrow World용 Nav2 분리 실행 구성 |
| scripts/run_narrow_navigation | Gazebo, RViz2, Nav2 터미널별 실행 |
| behavior_trees/nav_thru.xml | 기존 분리 실행에서 Nav2가 참조하는 다중 목표 BT 설정 |
| firmware/esp32/main/ | 20261212 MCU 통신 실습 원본 |
| firmware/esp32/sdkconfig | Wi-Fi 및 Agent 주소를 비운 복사본 |
| docs/ | Project #1 수도코드, 기존 BT 이미지, 기존 시연 영상 |

## 6. 추가해야 할 파일 및 검증

- [ ] 실제 하드웨어용 최종 nav2_params.yaml (현재 임시 참조 파일 교체)
- [ ] full_navigation.launch.py, nav_bringup_final.launch.py, pcb_robot_state_publisher.launch.py
- [ ] odom_dynamic_tf.py
- [x] 강사님 제공 pcb_robot.urdf
- [x] 강사님 제공 narrow_world.world 및 narrow_map.yaml/.pgm
- [ ] final_map.yaml/.pgm
- [ ] 최종 RViz 설정 검증 또는 교체
- [ ] LiDAR/Encoder/Motor 통합 MCU main.cpp 및 CMakeLists.txt
- [x] scripts/arduino-ide, scripts/groot2, scripts/idfsh (수업 가이드 기반, 실행 환경 검증 전)
- [ ] FSM Diagram, Project #1 알고리즘 이미지(현재 PDF는 확보)
- [x] Narrow World 시연 영상
- [ ] 최종 발표 PDF 및 custom_world 매핑, 실제 로봇 매핑/자율주행 영상
- [ ] 최종 ROS2 패키지와 MCU 빌드, 실제 하드웨어 단일 Launch 실행 검증

기존 수업 및 Project #1, Project #2 원본은 변경하지 않았다. build/, install/, log/, managed_components/와 실습용 백업은 이번 제출 폴더에 포함하지 않았다.
