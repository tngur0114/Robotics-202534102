# Project #2 — Behavior Tree 기반 Navigation Recovery 개선

## 1. 프로젝트 개요

본 프로젝트는 ROS 2 Nav2에서 자율주행 중 발생하는 Localization 오류와 예상하지 못한 장애물에 의한 주행 실패를 분석하고, Behavior Tree(BT)의 Recovery 구조를 개선하는 데 목적이 있다.

기존 BT는 경로 계획 및 추종 실패에 대응하여 Costmap 초기화, 회전, 대기, 후진을 수행한다. 그러나 잘못된 위치 추정이 지속되는 경우 이러한 행동만으로는 정상 주행을 재개하기 어려웠다. 이를 개선하기 위하여 시작 위치와 관련된 경로 계획 오류를 Recovery 조건에 포함하고, 반복적인 주행 실패가 발생하면 AMCL을 초기화한 후 새로운 LiDAR 관측을 이용해 위치를 재추정하는 Recovery 분기를 추가하였다.

Gazebo의 `custom_world`에서 다음 두 가지 실패 상황을 재현하였다.

- RViz2에서 실제 위치와 다른 Initial Pose를 설정한 뒤 목표 위치를 지정한다.
- 주행 도중 기존 지도에 없는 장애물을 추가하여 예정 경로를 방해한다.

최종 시연에서는 두 상황 모두 Recovery 및 경로 재계획 후 기존 목표 위치에 도달하였다.

강사님 요구사항: [Project02 가이드](https://github.com/kyu-rae-kim/GachonUniv-Robotics/tree/main/Project02)

## 2. 개발 환경 및 의존성

| 구분 | 사용 환경 |
|---|---|
| 호스트 OS | Ubuntu 22.04 LTS / 기존 ROS 2 Humble 환경 유지 |
| 시뮬레이션 | Docker 내부 Ubuntu 24.04 LTS / ROS 2 Jazzy |
| 로봇 모델 | TurtleBot3 Burger |
| 시뮬레이터 | Gazebo Harmonic (ROS-Gazebo Bridge) |
| 시각화 | RViz2 (Nav2 Default View) |
| 자율주행 | Navigation2, AMCL, NavFn Planner, MPPI Controller |
| Behavior Tree 편집·검토 | Groot2 (호스트 Ubuntu) |
| 렌더링 | Software Rendering (`LIBGL_ALWAYS_SOFTWARE=1`) |

이번 Project#2는 개인용 컴퓨터로 작업을 함으로써, 다음과 같이 Docker을 이용해 기존 Humble 환경을 해치지 않고 Jazzy 환경을 사용해 개발을 완료하였다.

Docker 컨테이너 `project02_jazzy`에서 Gazebo와 RViz2를 실행하고, 호스트의 `robot_navigation_jazzy` 폴더를 컨테이너의 `/home/project02/robot_navigation`에 연결하여 작업하였다. Groot2에서 확인하는 XML과 Nav2가 사용하는 소스 파일을 공유하므로 기존 Humble 작업공간을 변경하지 않고 Jazzy 환경에서 실험할 수 있었다.

필수 소프트웨어는 ROS 2 Jazzy, Nav2, TurtleBot3 Gazebo, ROS-Gazebo 연동 패키지, RViz2, Robot State Publisher 및 colcon이다. 소프트웨어 렌더링은 본 실험 환경에서 Gazebo/RViz2 창을 안정적으로 실행하기 위해 사용하였다.

ROS 2 Jazzy가 설치된 Ubuntu 24.04에서 필요한 패키지가 누락된 경우 다음과 같이 설치할 수 있다.

```bash
sudo apt update
sudo apt install -y python3-colcon-common-extensions \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-turtlebot3-gazebo ros-jazzy-ros-gz \
  ros-jazzy-rviz2 ros-jazzy-robot-state-publisher
```

Docker 환경에서 설치 권한이 없는 일반 사용자로 접속한 경우 컨테이너의 root 사용자에서 설치한다. 시뮬레이션과 빌드는 일반 사용자에서 수행한다. Groot2는 BT를 시각적으로 확인하거나 편집할 때 사용하며, Nav2가 XML을 실행하는 데 필수인 별도 프로세스는 아니다.

## 3. 이론적 배경

### 3.1 Localization과 Navigation

Nav2는 지도, 센서 및 로봇 위치에 근거하여 목적지까지 경로를 생성하고 이동 명령을 계산한다.

| 구성 요소 | 역할 |
|---|---|
| AMCL | LiDAR Scan, 지도, Odometry를 이용한 확률적 위치 추정 |
| Global Costmap | 전체 지도와 관측 장애물에 기반한 경로 계획 비용 계산 |
| Local Costmap | 로봇 주변의 장애물 및 충돌 위험 반영 |
| Planner Server | NavFn 알고리즘으로 Global Path 생성 |
| Controller Server | MPPI Controller로 경로를 추종하고 속도 명령 계산 |
| Behavior Server | Spin, Wait, BackUp 등 복구 행동 수행 |
| BT Navigator | 경로 계획·추종·복구 행동의 실행 흐름과 재시도 관리 |

AMCL은 Particle Filter를 사용하여 여러 위치 가설을 유지하고, 센서 관측에 따라 예상 위치를 갱신한다. 잘못된 Initial Pose를 지정하면 지도 좌표계에서 추정한 로봇의 위치 및 방향과 Gazebo의 실제 위치가 어긋날 수 있다. 이때 Planner와 Controller 또한 잘못된 추정 위치를 기준으로 동작하므로, 경로 계획 및 추종이 실패하거나 정상적으로 주행하더라도 실제 목적지와 다른 위치에 도달할 수 있다.

### 3.2 Behavior Tree의 구성

| 노드 | 기능 |
|---|---|
| `PipelineSequence` | 경로 계획과 경로 추종을 연결하며 주행 중 경로 갱신 허용 |
| `RateController` | 경로 재계획 주기 제어 (본 BT에서는 1 Hz) |
| `RecoveryNode` | 주 행동이 실패하면 복구 행동을 수행하고 주 행동 재시도 |
| `Sequence` | 자식 노드를 순서대로 수행하며, 하나가 실패하면 해당 분기 실패 처리 |
| `Fallback` | 앞선 자식이 실패하면 다음 자식을 검사하여 가능한 대안 탐색 |
| `ReactiveFallback` | 실행 중에도 우선순위가 높은 조건을 다시 검사 |
| `RoundRobin` | 여러 복구 행동을 순환적으로 시도하고 성공한 복구 후 주행 재시도 |

`RecoveryNode`의 재시도 제한과 RViz2에 표시되는 `Recoveries`는 다른 값이다. 전자는 해당 RecoveryNode의 주행 재시도를 제한하고, 후자는 Nav2가 집계하는 개별 복구 행동 횟수이므로 표시 횟수가 상위 노드의 제한보다 클 수 있다.

## 4. 기본 Behavior Tree 분석

![기본 Behavior Tree의 Groot2 화면](assets/bt_baseline.png)

기존 `navigate_to_pose_w_replanning_and_recovery.xml`은 `NavigateWithReplanning`과 시스템 복구 분기로 구성되어 있다.

- `ComputePathToPose`와 `FollowPath`에 각각 컨텍스트 복구를 위한 `RecoveryNode`를 둔다. 경로 계획 실패 시 Global Costmap을, 경로 추종 실패 시 Local Costmap을 초기화한다.
- `WouldAPlannerRecoveryHelp`와 `WouldAControllerRecoveryHelp`는 해당 서버의 오류 코드를 검사하여 복구가 도움이 될 수 있는 오류인지 판단한다.
- 상위 시스템 복구에서는 Costmap 초기화, 90° 회전, 5초 대기, 0.30 m 후진을 순환적으로 시도한다.
- 상위 `NavigateRecovery`의 재시도 한도는 6으로 설정되어 무한 반복을 제한한다.

기본 BT를 실험한 결과, 일시적인 장애물에는 경로 재계획으로 대처할 수 있었지만 Localization이 크게 잘못된 경우 적절한 복구가 수행되지 않거나 복구에 실패하였다. 다음과 같은 한계를 확인하였다.

1. 잘못된 위치 추정에도 계획 및 제어 서버에서 오류가 발생하지 않으면 Recovery가 실행되지 않을 수 있다.
2. Costmap 초기화는 장애물 정보의 갱신에 해당하며 AMCL 자체의 위치 가설을 재초기화하지 않는다.
3. 기존 회전·대기·후진만으로는 위치 추정이 올바르게 수렴한다는 보장이 없다.

## 5. Costmap 파라미터 조정

기존 수업 설정의 `robot_radius`는 0.22 m이며 `inflation_radius`는 0.70 m이다. TurtleBot3 Burger의 Gazebo 충돌 형상을 검토하였을 때 로봇의 실제 크기에 비해 충돌 검사 반경이 보수적이라고 판단하였다. 지나치게 큰 로봇 반경은 실제로 통과할 수 있는 좁은 공간에서도 계획 및 제어를 제한할 수 있다.

따라서 수업 원본과 기본 Nav2 설정을 보존한 상태에서 다음과 같이 별도의 시험 YAML을 구성하였다.

| 설정 | `robot_radius` (m) | `inflation_radius` (m) | `cost_scaling_factor` | 상태 |
|---|---:|---:|---:|---|
| 기본 | 0.22 | 0.70 | 3.0 | 원본 보존 |
| STEP 1 | 0.15 | 0.70 | 3.0 | 시연에 사용 |
| STEP 2 | 0.15 | 0.55 | 3.0 | 추가 실험 후보, 시연에 미사용 |

Local Costmap과 Global Costmap의 값을 동일하게 조정하였다. STEP 1에서는 로봇 반경만 감소시키고 장애물 주변 비용 범위는 유지하였다. 테스트 중 좁은 통로에서 주행성이 개선되는 것을 관찰하여 STEP 1을 선택하였다. Inflation 반경을 추가로 축소하는 실험은 하지 않았으며, 최종 Behavior Tree 시연에서도 기존 Inflation 반경을 유지하였다.

`robot_radius`는 충돌 검사에 사용하는 원형 로봇 모델의 반경이며, `inflation_radius`는 장애물 주변에 증가된 통행 비용을 적용하는 범위이다. 따라서 Inflation 영역 전체가 물리적으로 통과 불가능한 것은 아니다. 반경 감소는 안전 여유도 감소시키므로 이 설정은 본 Gazebo 시뮬레이션에서 선택한 값이며 실제 하드웨어에 그대로 적용할 안전성 검증 결과는 아니다.

## 6. 개선된 Behavior Tree 설계

### 6.1 최종 구조

![개선된 RelocalizationRecovery 분기의 Groot2 화면](assets/bt_improved_relocalization.png)

위 이미지는 Groot2에서 실제 수정된 `nav_to.xml`의 Recovery 분기를 확대한 화면이다. 정상 주행 구조를 유지한 최종 BT의 전체 논리 흐름은 다음과 같다.

```text
RecoveryNode: NavigateRecovery (재시도 한도 6)
├── PipelineSequence: NavigateWithReplanning
│   ├── ControllerSelector / PlannerSelector
│   ├── RateController (1 Hz)
│   │   └── ComputePathToPose + Global Costmap 컨텍스트 복구
│   └── FollowPath + Local Costmap 컨텍스트 복구
└── Sequence: 시스템 복구
    ├── Fallback: 복구 가능한 오류 조건
    │   ├── WouldAControllerRecoveryHelp
    │   ├── WouldAPlannerRecoveryHelp
    │   └── AreErrorCodesPresent (203;205)             [추가]
    └── ReactiveFallback
        ├── GoalUpdated
        └── RoundRobin: RecoveryActions
            ├── ClearingActions (Local / Global)
            ├── Spin (90°)
            ├── Wait (5초)
            ├── Sequence: RelocalizationRecovery      [추가]
            │   ├── ReinitializeGlobalLocalization
            │   ├── Spin (180°)
            │   ├── Wait (2초)
            │   ├── ClearEntireCostmap (Local)
            │   └── ClearEntireCostmap (Global)
            └── BackUp (0.30 m, 0.15 m/s)
```

수정된 XML: [nav_to.xml](colcon_ws/src/11_bt/behavior_trees/edit/nav_to.xml)

### 6.2 시작 위치 오류 조건 추가

기존의 `WouldAPlannerRecoveryHelp` 조건만으로는 경로 계획의 특정 시작 위치 오류가 시스템 복구 조건에 포함되지 않는다. `AreErrorCodesPresent` 노드를 기존 `Fallback`에 추가하여 `ComputePathToPose`의 다음 오류 코드도 복구 후보로 포함하였다.

| 오류 코드 | 의미 |
|---|---|
| `203` (`START_OUTSIDE_MAP`) | Planner가 판단한 시작 위치가 지도 외부에 있음 |
| `205` (`START_OCCUPIED`) | Planner가 판단한 시작 위치가 차지된 공간에 있음 |

이 오류들은 잘못된 Localization의 증상일 수 있지만 그것만으로 위치 추정 오류를 확정할 수는 없다. 따라서 해당 오류가 발생해도 즉시 모든 위치 정보를 초기화하도록 구성하지 않고 기존 Recovery 절차를 수행할 수 있도록 조건만 확장하였다.

### 6.3 RelocalizationRecovery 분기 추가

반복적인 주행 실패 시 기존 Recovery의 다음 대안으로 명시적인 위치 재추정 분기를 추가하였다.

| 순서 | 노드 | 주요 설정 및 설계 이유 |
|---:|---|---|
| 1 | `ReinitializeGlobalLocalization` | AMCL의 `reinitialize_global_localization` 서비스 호출. 서비스 응답 허용 시간은 2,000 ms이며 위치 가설을 다시 초기화한다. |
| 2 | `Spin` | 3.14 rad(약 180°) 회전, 행동 제한 시간 12초. 새로운 방향에서 LiDAR 관측을 확보한다. |
| 3 | `Wait` | 2초간 대기하여 센서 및 위치 추정 갱신 시간을 제공한다. |
| 4 | `ClearEntireCostmap` (Local) | 위치 추정 변화 이후 주변 장애물 정보를 갱신하도록 Local Costmap을 초기화한다. |
| 5 | `ClearEntireCostmap` (Global) | 변경된 위치 추정을 기반으로 다시 경로를 계산할 수 있도록 Global Costmap을 초기화한다. |

`RelocalizationRecovery`는 `Sequence`로 구성되어 순서대로 각 행동을 수행한다. 한 행동이 실패하면 분기가 실패하므로 상위 `RoundRobin`은 다른 복구 후보를 시도할 수 있다. 복구가 성공하면 상위 `RecoveryNode`의 주행 분기가 기존 목표를 사용해 경로를 다시 계획한다.

이 분기를 기존 Costmap 초기화, 회전, 대기 이후에 위치시킨 이유는 단순한 동적 장애물이나 일시적인 주행 오류까지 모두 Localization 실패로 판단하여 정상적인 AMCL 위치 정보를 불필요하게 초기화하는 일을 줄이기 위해서이다. 기존 `BackUp`, 재계획 주기, Planner/Controller 선택 구조 및 재시도 제한을 유지하였다.

> 위치 재초기화 서비스 응답 성공은 AMCL의 정확한 위치 추정 완료를 의미하지 않는다. 실제 주행 중 LiDAR 관측과 지도 정렬이 개선되는지 추가 확인해야 하며, 비용이 높은 구역에서 Spin이 실패하거나 AMCL이 수렴하지 못할 수 있다.

## 7. 실험 과정 및 결과

### 7.1 수정 전 탐색 실험

| 상황 | Recovery | 표시된 주행 시간 | 관찰된 결과 |
|---|---:|---:|---|
| 정상 초기 위치 | 0회 | 미기록 | 정상 주행 |
| 잘못된 초기 위치 1차 | 0회 | 미기록 | 로봇이 실제 목표와 다른 위치로 이동, 최종 Action 상태 미기록 |
| 잘못된 초기 위치 2차 | 16회 | 28초 | `aborted`, 위치 추정 복구 실패 |
| 추가 장애물로 경로 제한 | 8회 | 7초 | `aborted`, 목표 도달 실패 |
| 일시적인 장애물 | 미기록 | 미기록 | 대응 가능함을 관찰 |

특히 0회 Recovery 상황에서도 잘못된 위치로 이동할 수 있었으므로 `Recoveries`만으로 위치 추정의 정확성을 평가하지 않았다. RViz2의 지도·LiDAR 정렬과 Gazebo의 실제 로봇 위치를 함께 확인하였다.

### 7.2 수정 후 실험

STEP 1 Costmap을 사용하여 정상 주행을 먼저 테스트한 결과 0회 Recovery로 목표 위치에 도달하였다. 잘못된 초기 위치에서 수행한 탐색 시험 중에는 19회 Recovery, 38초 후 `aborted`로 종료된 사례도 있었으므로 모든 초기 위치 오류가 자동으로 해결된다고 판단하지 않았다.

최종적으로 다음 두 성공 사례를 시연 영상으로 확보하였다.

| 시연 | Recovery 횟수 | Nav2 표시 주행 시간 | 최종 상태 |
|---|---:|---:|---|
| Initial Pose 오류 복구 | 12회 | 30초 | `reached` |
| 주행 중 추가 장애물 회피 | 2회 | 25초 | `reached` |

#### 시연 1. 잘못된 Initial Pose 복구

[시연 영상 — Final_success_initial_pose.mp4](assets/Final_success_initial_pose.mp4)

![초기 위치 오류 복구 후 목표 도달](assets/initial_pose_result.png)

| 영상 시간 (근사) | 실험 진행 |
|---|---|
| 00:06 | 실제 위치와 다른 Initial Pose 및 방향 지정 |
| 00:12 | 한 번의 Nav2 Goal 지정 |
| 00:15–00:33 | 주행 실패, 지도와 LiDAR 불일치 및 Recovery 횟수 증가 |
| 00:36–00:45 | 추정 위치 보정, 정렬 개선 및 새로운 경로 추종 |
| 00:57 | 추가적인 Initial Pose·목표 재설정 없이 `reached` 확인 |

시연의 마지막에는 로봇이 Gazebo에서도 RViz2의 목표에 해당하는 영역으로 이동하였다. 위치 추정 변화 및 계속된 자율주행을 영상으로 확인했으며, AMCL 서비스의 실제 호출 로그와 정밀한 위치 오차는 별도로 저장하지 않았다.

#### 시연 2. 주행 중 추가 장애물 회피

[시연 영상 — Final_success_Auto_driving.mp4](assets/Final_success_Auto_driving.mp4)

![추가 장애물이 남아 있는 상태에서 목표 도달](assets/obstacle_result.png)

| 영상 시간 (근사) | 실험 진행 |
|---|---|
| 00:04–00:08 | 새로운 목표 위치 지정 및 주행 시작 |
| 00:12 | 주행 경로 주변에 첫 번째 장애물 추가 |
| 00:20 | 두 번째 장애물 추가 |
| 00:24–01:24 | 장애물 반영, Recovery 및 우회 경로 추종 |
| 01:28 | 추가 장애물을 제거하지 않은 상태에서 `reached` 확인 |

로봇이 추가 장애물을 우회하여 왼쪽 아래 목표 영역까지 이동하였다. 영상의 최종 상태는 Recovery 2회, 주행 시간 25초로 표시된다. 영상상 경로 재계획 및 주행 재개를 확인했으나 개별 Recovery 노드의 정확한 실행 순서는 별도 BT 실행 로그로 계측하지 않았다.

### 7.3 결과 해석 및 한계

수정 후 두 시연에서 위치 추정 오류 또는 경로상의 장애물이 발생하더라도 자동 복구 및 목표 도달이 가능한 사례를 확인하였다. 이는 기존 정상 주행 구조를 유지하면서 위치 재추정 분기를 추가한 설계가 실험 환경에서 유효하게 동작할 수 있음을 보여준다.

다만 수정 전후의 초기 위치 오차와 장애물 배치를 정확히 동일하게 계측하지 않았으며, Costmap의 로봇 반경도 조정되었다. 따라서 위 결과는 대표적인 성공·실패 사례의 정성적 비교이며, 평균 복구 시간 감소 또는 성공률 향상을 정량적으로 입증하는 자료는 아니다. 영상의 전체 길이와 Nav2의 표시 주행 시간 또한 구분하여 기록하였다.

추가 개선 방향은 다음과 같다.

- 동일한 시작 좌표, 목표 좌표 및 장애물 배치에서 여러 번 반복하여 복구 성공률과 평균 시간을 측정한다.
- AMCL의 위치 오차와 수렴 여부를 정량적으로 평가하고, 정확하지 않은 위치를 확신하여 Planner가 오류를 발생시키지 않는 상황에 대한 감지 전략을 검토한다.
- BT 실행 로그와 Recovery 오류 코드를 함께 저장하여 복구 단계별 성능을 분석한다.
- 물리적으로 우회 불가능한 경로에서는 무한 재시도나 위험한 동작을 피하고 안전하게 종료할 수 있도록 검증한다.

## 8. 제출 파일 구조 및 설명

```text
Project#2/
├── README.md
├── .gitignore
├── assets/
│   ├── bt_baseline.png
│   ├── bt_improved_relocalization.png
│   ├── initial_pose_result.png
│   ├── obstacle_result.png
│   ├── Final_success_initial_pose.mp4
│   └── Final_success_Auto_driving.mp4
└── colcon_ws/
    ├── map/
    │   ├── custom_world.yaml
    │   └── custom_world.pgm
    ├── experiments/costmap/
    │   ├── step1_robot_radius.yaml
    │   └── step2_inflation_radius.yaml
    └── src/
        ├── 6_gazebo/
        ├── 9_navigation/
        ├── 10_costmap/
        └── 11_bt/
            ├── behavior_trees/
            │   ├── original/
            │   └── edit/
            │       ├── nav2_tree_nodes.xml
            │       ├── nav_to.xml
            │       └── nav_thru.xml
            ├── config/nav2_params.yaml
            ├── launch/nav_bringup_bt.launch.py
            ├── 11_bt/__init__.py
            ├── resource/11_bt
            ├── package.xml
            ├── setup.cfg
            └── setup.py
```

각 ROS 패키지는 수업 자료의 경로를 유지하였으며, 실제 실행에 필요한 의존 파일과 시연용 Costmap 설정을 함께 포함하였다. `build/`, `install/`, `log/` 등 로컬 빌드 산출물은 제출하지 않는다.

| 파일 또는 폴더 | 역할 및 주요 설명 |
|---|---|
| [`6_gazebo/worlds/custom_world.world`](colcon_ws/src/6_gazebo/worlds/custom_world.world) | 벽과 원기둥 등 정적 장애물이 정의된 Gazebo 시뮬레이션 World. `9_navigation`에서 World를 불러오기 위해 필요하다. |
| `6_gazebo/launch/my_world.launch.py` | 기존 수업의 Gazebo 실행 파일. 최종 시연에서는 아래 `9_navigation` Launch를 사용한다. |
| [`9_navigation/launch/my_nav_world.launch.py`](colcon_ws/src/9_navigation/launch/my_nav_world.launch.py) | Gazebo 서버·GUI, Robot State Publisher 및 TurtleBot3 생성 Launch를 구성하고 `custom_world.world`를 로드한다. |
| [`9_navigation/launch/spawn_my_burger_edit.launch.py`](colcon_ws/src/9_navigation/launch/spawn_my_burger_edit.launch.py) | 자체 Burger SDF를 이용해 로봇을 생성하고 ROS-Gazebo Bridge를 실행한다. |
| [`9_navigation/config/turtlebot3_burger_bridge.yaml`](colcon_ws/src/9_navigation/config/turtlebot3_burger_bridge.yaml) | Gazebo와 ROS 2 간 센서, Odometry, 시뮬레이션 시간 및 속도 명령 Topic 연결 설정. |
| `9_navigation/models/turtlebot3_burger/` | Burger의 SDF 및 모델 설명 파일. Gazebo가 사용하는 로봇의 형상과 센서, 주행 설정을 포함한다. |
| [`10_costmap/config/nav2_params.yaml`](colcon_ws/src/10_costmap/config/nav2_params.yaml) | 기존 수업의 Nav2/Costmap 파라미터 원본. 11번 패키지 설정을 만들기 위한 바탕이 된다. |
| `10_costmap/launch/nav_bringup_costmap.launch.py` | 기존 수업의 Costmap 설정을 적용하여 Nav2를 실행하는 참고 Launch. 최종 시연에서는 11번 Launch를 사용한다. |
| [`11_bt/behavior_trees/original/`](colcon_ws/src/11_bt/behavior_trees/original/) | 강사 제공 BT 원본 및 Node Model XML. 수정하지 않고 복구 및 비교용으로 보존한다. |
| [`11_bt/behavior_trees/edit/nav_to.xml`](colcon_ws/src/11_bt/behavior_trees/edit/nav_to.xml) | NavigateToPose 개선 결과물. 시작 위치 오류 조건과 `RelocalizationRecovery` 분기를 포함한다. |
| `11_bt/behavior_trees/edit/nav_thru.xml` | NavigateThroughPoses용 기본 BT 복사본. 본 프로젝트의 수정 대상이 아니므로 원본 내용 유지. |
| `11_bt/behavior_trees/edit/nav2_tree_nodes.xml` | Groot2에서 Nav2 BT 노드의 종류 및 입력·출력 포트를 표시하기 위한 Node Model. |
| [`11_bt/config/nav2_params.yaml`](colcon_ws/src/11_bt/config/nav2_params.yaml) | `10_costmap`의 설정을 바탕으로 생성한 패키지 기본 설정. AMCL·Planner·Controller·Behavior Server 및 Costmap을 설정하며, 두 BT 경로 파라미터는 Launch에서 경로를 주입할 자리로 정의한다. |
| [`11_bt/launch/nav_bringup_bt.launch.py`](colcon_ws/src/11_bt/launch/nav_bringup_bt.launch.py) | Nav2의 localization/navigation Launch를 호출하고 `RewrittenYaml`을 이용하여 실제 설치된 `edit/nav_to.xml`, `edit/nav_thru.xml` 경로를 전달한다. `params_file` 인자로 시험용 설정을 선택할 수 있다. |
| [`11_bt/setup.py`](colcon_ws/src/11_bt/setup.py) | Package share 경로에 Launch, Config, 원본 BT 및 수정 BT가 설치되도록 하는 설정. 다른 작업공간에서도 XML 경로 참조가 가능하다. |
| `package.xml`, `setup.cfg`, `resource/`, 내부 모듈 | 각 ROS 2 Python 패키지의 의존성, 설치 정보 및 ament package 등록을 위한 구성 파일. |
| [`experiments/costmap/step1_robot_radius.yaml`](colcon_ws/experiments/costmap/step1_robot_radius.yaml) | 최종 시연에서 사용한 별도 Nav2 설정. Local/Global `robot_radius`만 0.15 m로 변경한 설정. |
| [`experiments/costmap/step2_inflation_radius.yaml`](colcon_ws/experiments/costmap/step2_inflation_radius.yaml) | 추가 Inflation 조정 후보. 최종 시연에는 사용하지 않았다. |
| [`map/custom_world.yaml`](colcon_ws/map/custom_world.yaml), `custom_world.pgm` | AMCL과 Global Costmap에서 사용하는 점유 격자 지도. YAML의 해상도는 0.05 m/cell이며 지도 원점 및 이미지 위치를 지정한다. |
| `assets/` | 실제 실험 영상, Groot2 기본·개선 BT 화면 및 최종 시연 프레임. |

## 9. 실행 및 재현 방법

다음 명령은 ROS 2 Jazzy 환경에서 실행한다. `Project#2/colcon_ws`를 공백 없는 작업 경로에 두고 아래 예시 경로를 실제 위치로 변경한다. 본 실험에서는 Docker의 `/home/project02/robot_navigation/colcon_ws`를 사용하였다.

### 9.1 빌드

```bash
cd "$HOME/Robotics-202534102/Project#2/colcon_ws"
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

수업의 숫자로 시작하는 패키지 이름 때문에 ROS 패키지명 규칙 경고가 나타날 수 있으나 본 환경에서는 네 패키지가 모두 빌드되는 것을 확인하였다.

### 9.2 Gazebo — 터미널 1

```bash
cd "$HOME/Robotics-202534102/Project#2/colcon_ws"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export TURTLEBOT3_MODEL=burger
LIBGL_ALWAYS_SOFTWARE=1 ros2 launch 9_navigation my_nav_world.launch.py
```

### 9.3 RViz2 — 터미널 2

```bash
source /opt/ros/jazzy/setup.bash
LIBGL_ALWAYS_SOFTWARE=1 rviz2 -d /opt/ros/jazzy/share/nav2_bringup/rviz/nav2_default_view.rviz
```

### 9.4 Nav2 및 개선된 BT — 터미널 3

```bash
cd "$HOME/Robotics-202534102/Project#2/colcon_ws"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch 11_bt nav_bringup_bt.launch.py \
  map:="$(pwd)/map/custom_world.yaml" \
  params_file:="$(pwd)/experiments/costmap/step1_robot_radius.yaml" \
  use_sim_time:=true autostart:=true
```

`params_file`을 생략하면 패키지의 기본 Costmap 설정(로봇 반경 0.22 m)을 사용한다. 위 명령은 시연과 동일한 STEP 1 설정을 사용한다. 세 프로그램의 실행이 완료된 후 RViz2의 Navigation과 Localization이 활성 상태인지 확인한다.

별도 Jazzy 터미널에서 실제 BT 경로와 Costmap 설정을 확인할 수 있다.

```bash
source /opt/ros/jazzy/setup.bash
cd "$HOME/Robotics-202534102/Project#2/colcon_ws"
source install/setup.bash
ros2 lifecycle get /bt_navigator
ros2 param get /bt_navigator default_nav_to_pose_bt_xml
ros2 param get /local_costmap/local_costmap robot_radius
ros2 param get /global_costmap/global_costmap robot_radius
```

BT 경로의 끝에 `11_bt/behavior_trees/edit/nav_to.xml`이 표시되고 두 Costmap의 로봇 반경이 각각 0.15 m이면 시연 설정이 적용된 것이다.

### 9.5 실험 및 Groot2

1. `2D Pose Estimate`로 올바른 위치를 설정하고 정상 목표 주행을 확인한다.
2. 위치 추정 실험에서는 실제 위치 또는 방향과 다른 Initial Pose를 지정하고 새로운 Goal을 한 번 설정한다. Recovery 도중 초기 위치나 목표를 수동으로 재설정하지 않는다.
3. 장애물 실험에서는 정상 위치 추정 상태에서 Goal을 설정하고, 주행 경로 주변에 Gazebo 장애물을 추가한다. 우회할 수 있는 공간을 남겨 두고 장애물 인식, 추가 복구, 경로 재계획 및 Goal 도달을 관찰한다.
4. 재시험할 때 동일한 초기 상태가 필요한 경우 Nav2 → RViz2 → Gazebo 순서로 종료하고 다시 실행한다.
5. Groot2에서 `edit/nav2_tree_nodes.xml`을 먼저 연 뒤 `edit/nav_to.xml`을 열면 수정된 트리를 확인할 수 있다. Editor의 빈 XML 포트 제외 옵션을 활성화하고 원본 BT는 수정하지 않는다.

## 10. 결론

본 프로젝트에서 기본 Navigation Recovery의 한계를 실험적으로 관찰하고, TurtleBot3 Burger의 크기를 고려한 Costmap 설정을 분리하였다. 이후 기존 주행 기능을 유지하면서 시작 위치 오류 조건과 AMCL 재초기화, 회전 관측, Costmap 갱신으로 구성된 위치 추정 복구 분기를 추가하였다.

최종 시연 영상에서는 잘못된 초기 위치에서 12회의 Recovery 후 목표에 도달한 사례와, 주행 중 추가된 장애물을 2회의 Recovery 후 우회하여 목표에 도달한 사례를 확보하였다. 이는 Nav2 시스템의 오류 종류에 따라 복구 행동을 조합하는 Behavior Tree 설계의 중요성을 보여준다. 향후 동일 조건의 반복 실험을 통해 Recovery의 성공률과 효율을 정량적으로 개선하고자 한다.
