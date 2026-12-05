# Robotics-202534102
Jeon Suhyeok


# Robotics Study

로보틱스 기초 이론, 임베디드 시스템, ROS 2 기반 로봇 소프트웨어 개발, SLAM 및 자율주행에 대한 학습 내용과 실습 코드를 정리한 리포지토리입니다.

수업에서 학습한 이론을 바탕으로 실제 로봇과 시뮬레이션 환경에서 알고리즘을 구현하고, 구현 과정에서 발생한 문제와 개선 사항을 기록합니다.

## 학습 목표

- 로봇의 Perception, Planning, Control 파이프라인 이해
- ESP32 기반 임베디드 시스템 및 하드웨어 제어
- 센서 데이터 처리 및 통신 프로토콜 이해
- LiDAR 기반 장애물 회피 알고리즘 구현
- ROS 2 기반 로봇 소프트웨어 개발
- TF 및 Odometry를 이용한 좌표 변환과 위치 추정
- SLAM, Mapping, Localization 및 Navigation의 원리 이해
- Sensor Fusion 및 SLAM Optimization
- ROS 2 패키지 분석 및 실행 환경 커스터마이징

## Development Environment

| Category | Environment |
|---|---|
| OS | Ubuntu 24.04 LTS |
| Framework | ROS 2 Jazzy |
| Language | Python, C, C++ |
| Hardware | ESP32, 4륜 이동 로봇 |
| Sensor | 2D LiDAR, IMU, Encoder |
| Robot Model | TurtleBot3 Burger |
| IDE | VS Code, Arduino IDE |
| Simulation & Visualization | Gazebo, RViz2 |
| SLAM & Navigation | SLAM Toolbox, Nav2 |

## Lecture Notes

### Week 1 - Robotics & Embedded System

| Date | Contents | README |
|---|---|---|
| 2026.11.14 | 로보틱스 소프트웨어 구조, High-level/Low-level, 임베디드 기초 | [Notes](./20261114/README.md) |
| 2026.11.15 | ESP32, GPIO, ADC, PWM, LED 및 버튼 제어 | [Notes](./20261115/README.md) |

### Week 2 - Sensor Communication & ROS 2

| Date | Contents | README |
|---|---|---|
| 2026.11.21 | I2C, UART, IMU, LiDAR, 모터 제어 및 ROS 2 기초 | [Notes](./20261121/README.md) |
| 2026.11.22 | Publisher/Subscriber, Launch, Custom Interface, Service | [Notes](./20261122/README.md) |

### Week 3 - Obstacle Avoidance, SLAM & Localization

| Date | Contents | README |
|---|---|---|
| 2026.11.28 | LiDAR, Gazebo, RViz2, 장애물 회피, Odometry, State Machine, Recovery Action, TF 기초 | [Notes](./20261128/README.md) |
| 2026.11.29 | TF 좌표 변환, LiDAR 포인트 누적, SLAM Toolbox, Wheel/LiDAR Odometry, ICP, Kalman Filter, Particle Filter, AMCL | [Notes](./20261129/README.md) |

### Week 4 - Mapping, SLAM Optimization & Custom Configuration

| Date | Contents | README |
|---|---|---|
| 2026.12.05 | Occupancy Grid Map, Nav2, AMCL 실습, SLAM Optimization, Loop Closure, EKF Sensor Fusion, Custom World 및 ROS 2 패키지 커스터마이징 | [Notes](./20261205/README.md) |

## Projects

### Project #1 - LiDAR 기반 장애물 회피 및 코너 탈출

ESP32와 2D LiDAR를 이용한 4륜 이동 로봇의 장애물 회피 및 코너 탈출 알고리즘 구현.

- LiDAR Packet Parsing 및 방향별 거리 데이터 처리
- State Machine 기반 장애물 회피 및 탈출
- demo1 ~ demo6의 단계별 알고리즘 개선 및 실제 로봇 주행 테스트
- 최종 구현 버전: `demo6`

[Project #1 상세 README](./Project%231/README.md)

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
├── Project#1/
└── README.md
```

날짜별 디렉토리에는 수업 이론과 실습 내용을, 프로젝트별 디렉토리에는 알고리즘 설계, 구현 코드, 개발 과정 및 실험 결과를 정리합니다.
