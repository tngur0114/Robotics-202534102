# Robotics-202534102
Jeon Suhyeok

# Robotics Study

로보틱스 수업에서 학습한 이론과 실습 코드, 세 프로젝트의 구현 과정 및 시연 결과를 정리한 리포지토리입니다.

ESP32로 4륜 로봇의 모터를 제어하는 것부터 시작해 ROS 2와 Gazebo에서 지도 작성, 위치 추정, 경로 계획 및 주행 복구를 실습했습니다. 최종 프로젝트에서는 실제 LiDAR와 엔코더의 측정값을 ROS 2의 `/scan`과 `/odom`으로 전달하는 방법을 다뤘습니다.

## 학습 목표

- 로봇의 Perception, Planning, Control 파이프라인과 고수준 판단·저수준 제어의 역할 이해
- ESP32의 GPIO, ADC, PWM을 이용한 센서 입력과 모터 제어
- I2C와 UART를 이용한 IMU 및 LiDAR 데이터 처리
- ROS 2의 Topic, Service, Action, Launch 및 Custom Interface 활용
- LiDAR와 Odometry를 이용한 장애물 회피 및 반복 경로 탈출 알고리즘 구현
- TF 좌표 변환, SLAM 기반 지도 작성 및 AMCL 위치 추정
- Loop Closure를 이용한 SLAM 최적화와 Sensor Fusion의 기초 이해
- Gazebo 월드 구성 및 ROS 2 패키지 실행 환경 커스터마이징
- Global·Local Costmap의 역할 비교 및 MPPI Controller 튜닝
- Behavior Tree를 이용한 Navigation 실패 복구 및 경로 재계획
- FreeRTOS 기반 태스크 구성 및 micro-ROS를 통한 ESP32와 ROS 2 간 통신 구현

## Development Environment

| Category | Environment |
|---|---|
| OS | Ubuntu 24.04 LTS |
| Framework | ROS 2 Jazzy, micro-ROS |
| Language | Python, C, C++ |
| Hardware | ESP32, 4륜 이동 로봇 |
| Sensor | 2D LiDAR, IMU, Encoder |
| Robot Model | TurtleBot3 Burger |
| IDE | VS Code, Arduino IDE |
| Firmware | ESP-IDF 5.5.5, FreeRTOS |
| Simulation & Visualization | Gazebo Harmonic, RViz2, Groot2 |
| SLAM & Navigation | SLAM Toolbox, Nav2 |

## Lecture Notes

### Week 1 - Robotics & Embedded System

| Date | Contents | README |
|---|---|---|
| 2026.11.14 | 로봇의 인지·계획·제어 구조, High-level과 Low-level, SBC와 MCU, 임베디드 기초 | [Notes](./20261114/README.md) |
| 2026.11.15 | ESP32 GPIO, 버튼 입력과 디바운싱, ADC와 PWM, LED 밝기 및 서보 모터 제어 | [Notes](./20261115/README.md) |

### Week 2 - Sensor Communication & ROS 2

| Date | Contents | README |
|---|---|---|
| 2026.11.21 | I2C·UART 통신, IMU·LiDAR 데이터 처리, DC 모터 제어, ROS 2 DDS·QoS 및 Turtlesim | [Notes](./20261121/README.md) |
| 2026.11.22 | Publisher·Processor·Subscriber 연동, Timer와 Callback, Launch, Custom Message 및 Service 구현 | [Notes](./20261122/README.md) |

### Week 3 - Obstacle Avoidance, SLAM & Localization

| Date | Contents | README |
|---|---|---|
| 2026.11.28 | Gazebo·RViz2, LaserScan과 Odometry, FSM 기반 장애물 회피, Local Minima와 탈출 동작, TF 기초 | [Notes](./20261128/README.md) |
| 2026.11.29 | Static·Dynamic TF, LiDAR 포인트 누적, SLAM Toolbox, Wheel·LiDAR Odometry, ICP, Kalman Filter, Particle Filter 및 AMCL | [Notes](./20261129/README.md) |

### Week 4 - Mapping, SLAM Optimization & Autonomous Navigation

| Date | Contents | README |
|---|---|---|
| 2026.12.05 | Occupancy Grid Map 작성 및 저장, AMCL, Factor Graph와 Loop Closure, 센서 융합과 EKF 적용 시도, Custom World 및 패키지 설정 | [Notes](./20261205/README.md) |
| 2026.12.06 | Nav2 Action Server와 Lifecycle Node, Costmap, Dijkstra와 A\*, Frontier Exploration, MPPI Critic, Behavior Tree 및 Recovery Action | [Notes](./20261206/README.md) |

### Week 5 - ESP32 & micro-ROS

| Date | Contents | README |
|---|---|---|
| 2026.12.12 | LiDAR·IMU·모터 개별 테스트, 엔코더 인터럽트와 회전각 계산, ESP-IDF와 FreeRTOS, micro-ROS Agent를 통한 토픽 발행·구독 | [Arduino](./20261212/Arduino/) · [Firmware](./20261212/firmware/esp32/main/main.cpp) |

## Projects

### Project #1 - LiDAR 기반 장애물 회피 및 코너 탈출

ESP32와 2D LiDAR를 이용해 4륜 이동 로봇이 주변 장애물과의 거리에 따라 전진, 정지, 회전, 후진을 결정하도록 구현하였다.

- 47바이트 LiDAR 패킷의 CRC 검사 및 전후좌우 방향별 최소 거리 계산
- 바닥에서 출발하지 못하는 문제를 분석하고 기동 PWM과 센서 유효성 검사 조건 조정
- `demo1`부터 `demo6`까지 회피 동작을 개선하고 후진 직후에는 회전을 우선하도록 설계
- 최종 구현 버전 `demo6`으로 실물 로봇의 바닥 주행 및 장애물 앞 방향 전환 확인
- 진행 상태 · **개발 및 시연 완료**

[Project #1 상세 README](./Project%231/README.md) · [최종 코드](./Project%231/demos/demo6.ino) · [실물 시연](./Project%231/assets/demo_video.mp4)

### Project #2 - Behavior Tree 기반 Navigation Recovery 개선

Nav2에서 초기 위치를 잘못 지정하거나 주행 경로에 장애물을 추가해 실패 상황을 재현하고, 기존 목표로 주행을 재개할 수 있도록 Behavior Tree를 수정하였다.

- 기본 Behavior Tree의 Planner·Controller 복구 조건 분석 및 Costmap 파라미터 조정
- 시작점이 지도 밖이거나 점유 영역에 있는 경우에도 시스템 복구를 시도하도록 조건 추가
- Groot2에서 AMCL 전역 재초기화, 회전 관측, 대기, Costmap 초기화를 묶은 복구 분기 구성
- 최종 시연에서 초기 위치 오류는 Recovery 12회, 추가 장애물은 2회 후 목표 도달
- 진행 상태 · **개발 및 시연 완료**

[Project #2 상세 README](./Project%232/README.md) · [수정한 BT](./Project%232/colcon_ws/src/11_bt/behavior_trees/edit/nav_to.xml) · [초기 위치 오류 시연](./Project%232/assets/Final_success_initial_pose.mp4) · [추가 장애물 시연](./Project%232/assets/Final_success_Auto_driving.mp4)

### Project #3 - Final Project

Project #1의 저수준 장애물 회피와 Project #2의 주행 복구를 바탕으로 Gazebo에서 자율 매핑과 협로 주행을 실습하고, 실물 로봇에 Nav2를 적용하는 과정에서 필요한 센서 처리와 통신 구조를 설계하였다.

- **실습 1. 저수준 장애물 회피** — LiDAR로 주변 거리를 측정하고 모터 출력을 조절해 실물 로봇이 장애물을 피하는 과정을 시연하였다.
- **실습 2. Custom World 매핑** — 방문 이력과 이동량으로 반복 경로를 감지하고 탈출 동작을 추가하였다. [실험 기록](./Project%233%28Final_project%29/docs/item2_validation.md)에서 6회 중 5회는 일반 주행으로 복귀했고 마지막 1회는 회전 중 기록이 종료되었다.
- **실습 3. Narrow World 주행** — Burger의 차체와 바퀴에 맞춰 Footprint를 설정하고 Costmap과 MPPI를 조정해 동서남북 네 방에 도달하였다. 남쪽 목표는 한 번 다시 지정하였다.
- **실습 4. Behavior Tree 복구** — 초기 위치 오류와 경로 차단 상황에서 경로를 다시 계획하고 기존 목표에 도달하는 과정을 확인하였다.
- **실습 5. 실물 로봇 자율주행** — 실습 후 ESP32에서 `/scan`과 `/odom`을 발행하고 `/cmd_vel`을 수신하도록 코드를 보완하였다. PC에서는 TF와 Nav2를 함께 실행하도록 구성하였다.
- 진행 상태 · **실습 1~4 시연 완료, 실습 5 실물 매핑 및 자율주행 실패**

[Project #3 상세 README](./Project%233%28Final_project%29/README.md) · [발표 자료](./Project%233%28Final_project%29/docs/Final_Project_Presentation.pdf) · [매핑 시연](./Project%233%28Final_project%29/docs/videos/item2_mapping_after_24s.mp4) · [네 방 주행 시연](./Project%233%28Final_project%29/docs/videos/narrow_world_1min.mp4)

## Repository Structure

```text
.
├── 20261114/
├── 20261115/
├── 20261121/
├── 20261122/
├── 20261128/
├── 20261129/
├── 20261205/
├── 20261206/
├── 20261212/
├── Project#1/
├── Project#2/
├── Project#3(Final_project)/
├── robot_navigation(Home)/
└── README.md
```

날짜별 디렉토리에는 수업 노트와 실습 코드를, 프로젝트별 디렉토리에는 알고리즘 설계, 구현 과정, 실험 결과 및 시연 영상을 정리했습니다.

[robot_navigation(Home)](./robot_navigation%28Home%29/)에는 `1_pubsub`부터 `11_bt`까지의 [ROS 2 실습 패키지](./robot_navigation%28Home%29/colcon_ws/src/)와 ESP32 펌웨어, 실행 스크립트가 있습니다. 최종 프로젝트의 통합 코드는 [Project #3의 robot_navigation](./Project%233%28Final_project%29/robot_navigation/)에서 확인할 수 있습니다.
