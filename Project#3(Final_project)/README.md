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

동서남북 모든 방의 주행을 목표로 Local/Global Costmap을 차등 설정하고 MPPI의 장애물 평가, 경로 정렬, 경로 진행 Critic의 조합을 조정하였다. 최종 narrow 전용 YAML 및 시연 영상은 현재 GitHub 원본에 없으므로 본 취합 초안에는 포함하지 않았다. config/nav2_params.yaml은 Project #2 시뮬레이션 성공 설정의 임시 참조이며 실제 PCB 로봇용 설정이 아니다.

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
| final_project/simple_escape.py | 20261128 FSM 원본 |
| package.xml / setup.py / setup.cfg | 11_bt 기반 패키지명과 설치 경로 정리, worlds 미설치 |
| worlds/custom_world.world | Project #2 시뮬레이션 원본 |
| worlds/narrow_world.world | 강사님 sample_code/ROS/worlds 원본 |
| map/narrow_map.yaml, .pgm | 강사님 sample_code/ROS/map 원본 (해상도 0.05 m) |
| urdf/pcb_robot.urdf | 강사님 sample_code/ROS/urdf 원본 |
| scripts/arduino-ide, groot2, idfsh | 수업 가이드 기반 실행 스크립트 (idfsh 경로 일반화) |
| behavior_trees/nav_to.xml | Project #2 수정 BT |
| map/custom_map.yaml, .pgm | Project #2 custom_world 지도, YAML image 이름 동기화 |
| rviz/final_config.rviz | 20261206 example_costmap.rviz 임시 참조 |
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
- [ ] 최종 발표 PDF 및 custom_world 매핑, narrow_world, 실제 로봇 매핑/자율주행 영상
- [ ] 최종 ROS2 패키지와 MCU 빌드, 실제 하드웨어 단일 Launch 실행 검증

기존 수업 및 Project #1, Project #2 원본은 변경하지 않았다. build/, install/, log/, managed_components/와 실습용 백업은 이번 제출 폴더에 포함하지 않았다.
