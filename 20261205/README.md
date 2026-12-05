# [4주차 - 12/05] Mapping, SLAM Optimization 및 ROS 2 패키지 커스터마이징

## 학습 내용

- Occupancy Grid Map과 Bayesian Estimation
- 지도 데이터 표현 방식 및 PGM, YAML 파일 구조
- SLAM Toolbox를 이용한 지도 작성 및 저장
- 지도 해상도에 따른 정밀도 및 연산량 변화
- SLAM의 Prediction, Update, Mapping Cycle
- Nav2와 AMCL을 이용한 Localization
- 대칭 구조, 고속 주행 및 센서 Noise에 따른 SLAM의 한계
- SLAM Front-end, Back-end, Factor Graph, Loop Closure
- Launch 파일을 이용한 SLAM 실행 자동화
- Gazebo Custom World 구성
- Sensor Fusion의 필요성과 EKF 적용 시도
- SLAM Toolbox의 Scan 처리 기준 변경
- 기존 ROS 2 패키지의 Launch, Config, Model 파일 분석
- Custom Config 패키지 구성 및 파일 간 연결 관계
- setup.py의 data_files, glob() 및 Wildcard

## 1. SLAM 및 Localization 복습

SLAM(Simultaneous Localization and Mapping)은 로봇의 위치 추정과 지도 작성을 동시에 수행하는 기술이다.

로봇의 위치를 추정하기 위해서는 주변 환경의 지도 정보가 필요하고, 지도를 작성하기 위해서는 로봇의 현재 위치와 방향을 알아야 한다.

Odometry를 통해 로봇의 이동량을 계산할 수 있지만 Wheel Slip, 센서 Noise 등의 영향으로 오차가 누적되기 때문에 실제 센서 관측값과 지도를 비교하여 위치를 보정해야 한다.

```
Odometry
    ↓
Robot Pose Prediction
    ↓
LiDAR Scan과 기존 Map 비교
    ↓
Robot Pose Correction
    ↓
보정된 위치를 기준으로 Mapping
```

이전 강의에서는 Wheel Odometry, LiDAR Odometry, ICP, Particle Filter 및 AMCL을 중심으로 Localization을 학습하였다.

이번 강의에서는 Mapping의 원리와 SLAM의 위치 보정 과정을 살펴보고, 기존 ROS 2 패키지의 설정을 수정하여 SLAM 실행 환경을 직접 구성한다.

## 2. Occupancy Grid Map

### 2-1. Occupancy Grid Map의 개념

Occupancy Grid Map은 공간을 일정한 크기의 Cell로 나누고 각 Cell의 점유 여부를 나타내는 지도이다.

각 Cell은 해당 공간에 장애물이 존재할 확률을 가진다.

| 구분 | 의미 | 시각화 |
|---|---|---|
| Free | 장애물이 없는 공간 | 흰색 |
| Occupied | 장애물이 존재하는 공간 | 검은색 |
| Unknown | 점유 여부를 판단하지 못한 공간 | 회색 |

LiDAR는 레이저가 반사된 위치뿐 아니라 레이저가 장애물에 도달하기 전까지 지나간 공간에 대한 정보도 제공할 수 있다.

```
Robot ──────────────────── Obstacle
  ●    □  □  □  □  □  □       ■

       Free Space          Occupied
```

레이저가 통과한 공간은 장애물이 존재하지 않을 가능성이 높고, 레이저가 반사된 지점은 장애물이 존재할 가능성이 높다.

아직 관측하지 못했거나 점유 여부를 판단하기 어려운 공간은 Unknown으로 표현한다.

### 2-2. LiDAR Point 누적과 Occupancy Grid Map

이전 실습에서 구현한 LiDAR Mapper는 LaserScan 데이터를 TF를 이용해 공통 좌표계로 변환하고 측정점을 누적하는 방식이었다.

| 구분 | LiDAR Point 누적 | Occupancy Grid Map |
|---|---|---|
| 데이터 | 측정된 점의 좌표 | Cell별 점유 정보 |
| 장애물 표현 | 측정점 표시 | 점유 확률 기반 분류 |
| 빈 공간 | 별도로 판단하지 않음 | Free Space로 표현 |
| 미관측 영역 | 별도로 판단하지 않음 | Unknown으로 표현 |
| 활용 | 센서 데이터 시각화 | SLAM, Navigation |

Occupancy Grid Map에서는 장애물이 관측된 위치에 점을 표시하는 것에서 나아가 공간의 점유 여부를 판단한다.

센서의 측정값에는 오차가 존재하므로 반복적으로 관측한 정보를 이용해 각 Cell의 점유 확률을 갱신한다.

## 3. Bayesian Estimation을 이용한 Mapping

### 3-1. Bayes' Theorem

Bayes 정리는 기존 확률과 새로운 관측 정보를 이용하여 확률을 갱신하는 방법이다.

**P(A｜B) = P(B｜A) × P(A) / P(B)**

| 항목 | 의미 |
|---|---|
| P(A) | 사전확률(Prior) |
| P(B｜A) | 가능도(Likelihood) |
| P(B) | 관측값이 발생할 확률 |
| P(A｜B) | 사후확률(Posterior) |

Mapping에서는 특정 Cell이 장애물일 확률을 구하기 위해 사용한다.

아직 관측하지 않은 공간에서는 장애물의 존재 여부를 알 수 없으므로 초기 확률을 0.5로 설정할 수 있다.

**P(occupied) = 0.5**

**P(free) = 0.5**

새로운 LiDAR 측정값이 들어올 때마다 이전에 계산한 사후확률을 다음 계산의 사전확률로 사용한다.

### 3-2. 점유 확률 계산

특정 Cell에서 LiDAR 반사가 감지되었다고 가정한다.

센서 모델의 예시는 다음과 같다.

| 항목 | 확률 |
|---|---:|
| 장애물이 존재할 때 반사가 감지될 확률 | 0.8 |
| 빈 공간에서 잘못된 반사가 감지될 확률 | 0.02 |
| 초기 장애물 확률 | 0.5 |

첫 번째 관측에서의 점유 확률은 다음과 같다.

**P₁ = (0.8 × 0.5) / (0.8 × 0.5 + 0.02 × 0.5) ≈ 0.9756**

두 번째 관측에서는 첫 번째 계산 결과를 사전확률로 사용한다.

**P₂ = (0.8 × 0.9756) / (0.8 × 0.9756 + 0.02 × 0.0244) ≈ 0.9994**

| 관측 횟수 | 점유 확률 |
|---|---:|
| 초기 상태 | 0.5000 |
| 첫 번째 관측 | 0.9756 |
| 두 번째 관측 | 0.9994 |

위 계산은 동일한 센서 모델과 조건부 독립 관측을 가정한 예시이다.

동일한 위치에서 장애물이 반복적으로 관측되면 점유 확률이 증가하고, 반대로 빈 공간이라는 관측이 반복되면 점유 확률이 감소한다.

## 4. 지도 데이터 표현 방식

### 4-1. 확률값 표현

각 Cell의 점유 확률을 0부터 1 사이의 실수로 표현할 수 있다.

```
0.012    0.500    0.976
0.043    0.832    0.999
```

확률을 직접 확인할 수 있지만 많은 Cell을 관리해야 하고 반복적인 확률 계산에서 수치적인 문제가 발생할 수 있다.

### 4-2. Log Space

확률을 로그 공간에서 표현하면 곱셈을 덧셈으로 변환할 수 있다.

Occupancy Grid에서는 점유 확률과 비점유 확률의 비율을 로그로 표현하는 Log Odds 방식도 사용된다.

**L(p) = log(p / (1 - p))**

| 점유 확률 | Log Odds |
|---|---|
| p = 0.5 | 0 |
| p가 1에 가까움 | 양의 큰 값 |
| p가 0에 가까움 | 음의 큰 값 |

반복적인 관측에 대한 확률 갱신을 효율적으로 처리할 수 있다.

### 4-3. Integer 표현

점유 확률을 0부터 100 사이의 정수로 표현할 수 있다.

**Occupancy Value ≈ Probability × 100**

실수 형태보다 표현의 정밀도는 감소하지만 점유 정보를 정수값으로 관리할 수 있다.

### 4-4. Trinary 방식

이번 실습에서는 Free, Occupied, Unknown의 세 가지 상태로 지도를 표현하는 Trinary 방식을 사용하였다.

```
0.0                                      1.0
 ├── Free ──┼──── Unknown ────┼─ Occupied ─┤
            │                 │
     free_thresh       occupied_thresh
```

| 분류 | OccupancyGrid 값 |
|---|---:|
| Free | 0 |
| Unknown | -1 |
| Occupied | 100 |

두 개의 Threshold를 기준으로 각 Cell의 점유 여부를 분류한다.

Navigation에서는 공간이 주행 가능한지 판단해야 하므로 이러한 방식으로 저장한 지도 정보를 활용할 수 있다.

## 5. 지도 파일 구조

SLAM Toolbox를 이용하여 작성한 지도는 PGM 파일과 YAML 파일을 함께 사용하여 저장하였다.

### 5-1. PGM(Portable Graymap)

PGM은 흑백 이미지 데이터를 저장하는 파일 형식이다.

Occupancy Grid Map의 Free, Occupied, Unknown 상태를 이미지의 색상으로 표현한다.

PGM 파일만으로는 이미지의 한 Pixel이 실제 공간에서 어느 정도의 거리를 의미하는지 알 수 없기 때문에 YAML 파일을 함께 사용한다.

### 5-2. YAML

YAML 파일은 지도 이미지의 해상도와 원점, 점유 상태 판단 기준 등을 정의한다.

실제 저장된 [world_map.yaml](./map/world_map.yaml)의 내용은 다음과 같다.

```yaml
image: world_map.pgm
mode: trinary
resolution: 0.050
origin: [-0.943, -2.071, 0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
```

| Parameter | 역할 |
|---|---|
| image | 사용할 지도 이미지 파일 |
| mode | 지도 데이터 해석 방식 |
| resolution | 한 Pixel에 대응하는 실제 거리 |
| origin | 지도 이미지의 원점 및 방향 |
| negate | 이미지 색상 해석의 반전 여부 |
| occupied_thresh | 장애물 판단 기준 |
| free_thresh | 빈 공간 판단 기준 |

### 5-3. Resolution

Resolution은 지도상의 한 Pixel이 실제 공간에서 나타내는 거리이다.

**Resolution = 0.05m/pixel**

위 설정에서는 하나의 Pixel이 실제 공간의 5cm에 해당한다.

**실제 거리 = Pixel 개수 × Resolution**

지도 해상도를 높이면 공간을 더욱 세밀하게 표현할 수 있지만 관리해야 하는 Cell 수가 증가한다.

### 5-4. Origin

Origin은 지도 이미지의 좌측 하단이 map Frame에서 어느 위치와 방향을 가지는지 정의한다.

**origin = [x, y, yaw]**

```
Map Frame

Y
↑
│        ┌─────────────────┐
│        │                 │
│        │    Map Image    │
│        │                 │
│        ●─────────────────┘
│     Map Origin
│
└────────────────────────────→ X
```

Origin과 Resolution을 이용하면 지도 이미지의 Pixel 좌표와 실제 지도 좌표계 사이의 관계를 구할 수 있다.

## 6. SLAM Toolbox를 이용한 지도 작성 및 저장

### 6-1. Gazebo 및 SLAM 실행

```bash
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

```bash
ros2 launch slam_toolbox online_async_launch.py
```

RViz2를 실행하여 RobotModel, LaserScan, TF, Map을 추가한다.

| Display | 설정 |
|---|---|
| Fixed Frame | map |
| RobotModel | /robot_description |
| LaserScan | /scan |
| Map | /map |
| TF | 좌표계 관계 확인 |

### 6-2. RViz2 설정 저장

매번 RViz2를 실행할 때마다 Display를 추가하고 설정하는 불편함을 줄이기 위해 설정 파일을 저장한다.

```
File → Save Config As
```

이번에 작성한 Launch 파일에서는 다음 설정 파일을 사용한다.

```
~/.rviz2/example.rviz
```

저장한 설정으로 RViz2를 실행하는 명령어는 다음과 같다.

```bash
rviz2 -d ~/.rviz2/example.rviz
```

### 6-3. 로봇 주행

이전 실습에서 구현한 `3_lidar` 패키지의 `simple_escape` Node를 사용하여 로봇이 장애물을 회피하며 이동하도록 한다.

```bash
ros2 run 3_lidar simple_escape
```

관측하지 못한 공간은 Teleoperation을 이용해 직접 이동하며 추가로 탐색할 수 있다.

```bash
ros2 run turtlebot3_teleop teleop_keyboard
```

기존 장애물 회피 알고리즘은 미탐색 영역을 판단하고 목적지를 설정하는 탐사 알고리즘이 아니므로 전체 공간의 탐색을 보장하지는 않는다.

### 6-4. 지도 저장

Workspace에 지도 관리용 디렉토리를 생성한다.

```bash
cd ~/robot_navigation/colcon_ws
mkdir -p map
```

작성한 지도는 `nav2_map_server` 패키지의 `map_saver_cli`를 이용해 저장한다.

```bash
ros2 run nav2_map_server map_saver_cli -f ~/robot_navigation/colcon_ws/map/world_map
```

`-f` 뒤에는 저장 경로와 파일 이름을 지정한다.

### 6-5. 실제 저장된 지도 파일

```
map/
├── world_map.pgm
├── world_map.yaml
├── world_map_0.1.pgm
├── world_map_0.1.yaml
├── custom_world.pgm
└── custom_world.yaml
```

| Map | Resolution | Origin |
|---|---:|---|
| [world_map](./map/world_map.yaml) | 0.05 | [-0.943, -2.071, 0] |
| [world_map_0.1](./map/world_map_0.1.yaml) | 0.10 | [-0.971, -2.083, 0] |
| [custom_world](./map/custom_world.yaml) | 0.05 | [-2.383, -2.378, 0] |

세 지도 모두 Trinary 방식을 사용하며 점유 상태 판단 기준은 다음과 같다.

```yaml
mode: trinary
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
```

## 7. SLAM Toolbox의 지도 해상도 변경

### 7-1. 원본 설정 파일

SLAM Toolbox의 기본 설정은 다음 파일에서 관리한다.

```
/opt/ros/jazzy/share/slam_toolbox/config/mapper_params_online_async.yaml
```

해당 파일에는 지도 해상도, 좌표계, LaserScan Topic, Scan Matching, Loop Closure 등의 설정이 포함되어 있다.

실습 중 시스템 파일을 직접 수정하기 전에 원본 파일을 백업한다.

```bash
cd /opt/ros/jazzy/share/slam_toolbox/config

sudo cp mapper_params_online_async.yaml mapper_params_online_async.yaml.backup
sudo nano mapper_params_online_async.yaml
```

### 7-2. Resolution 변경

기본 Resolution인 0.05를 0.1과 0.01로 변경하여 지도 표현의 차이를 확인하였다.

```yaml
resolution: 0.1
```

```yaml
resolution: 0.01
```

동일한 10m × 10m 공간을 지도에 표현한다고 가정하면 다음과 같다.

| Resolution | Cell 크기 | 전체 Cell 개수 |
|---|---:|---:|
| 0.10 | 10cm | 10,000 |
| 0.05 | 5cm | 40,000 |
| 0.01 | 1cm | 1,000,000 |

**전체 Cell 수 = (가로 길이 / Resolution) × (세로 길이 / Resolution)**

Resolution을 0.05에서 0.01로 변경하면 한 변을 표현하는 Cell 수가 5배 증가하고 전체 Cell 수는 25배 증가한다.

지도 해상도를 높이는 것만으로 센서의 측정 정확도가 향상되는 것은 아니므로 센서 성능과 연산량을 함께 고려해야 한다.

최종 Custom Config에서는 Resolution을 0.05로 설정하였다.

## 8. SLAM Cycle

### 8-1. Prediction과 Update

Prediction에서는 Odometry를 이용하여 로봇의 현재 위치를 예측한다.

Prediction만 반복할 경우 이동 과정에서 발생하는 오차가 누적되므로 실제 로봇의 위치에 대한 불확실성이 증가할 수 있다.

```
Initial Pose
     ↓
Odometry Prediction
     ↓
Uncertainty 증가
     ↓
Scan Matching
     ↓
Pose Correction
     ↓
Uncertainty 감소
```

Update에서는 현재 센서 측정값과 기존 지도 정보를 비교하여 예측한 위치를 보정한다.

### 8-2. Prediction과 Optimization의 주기

Odometry를 이용한 위치 예측과 Scan Matching을 이용한 위치 보정은 서로 다른 주기로 수행될 수 있다.

| 구분 | 역할 | 특징 |
|---|---|---|
| Prediction | 현재 위치 예측 | 비교적 높은 주기로 수행 가능 |
| Optimization | 위치 및 지도 정보 보정 | 상대적으로 많은 연산 필요 |

Odometry는 로봇의 움직임을 지속적으로 추정하고 SLAM은 환경 관측 정보를 이용하여 누적된 위치 오차를 보정한다.

### 8-3. Localization과 Mapping

SLAM의 기본적인 처리 흐름은 다음과 같다.

```
Previous Pose & Map
         ↓
Odometry Prediction
         ↓
Predicted Pose
         ↓
Scan-to-Map Matching
         ↓
Pose Correction
         ↓
Mapping
         ↓
Updated Pose & Map
         ↓
Next Cycle
```

잘못된 로봇 위치를 기준으로 새로운 센서 데이터를 지도에 반영하면 지도가 왜곡될 수 있다.

따라서 위치를 보정하고 해당 위치를 기준으로 환경 정보를 지도에 반영하는 과정이 중요하다.

실제 Graph-based SLAM에서는 이전에 계산한 Pose까지 다시 최적화하여 지도 전체의 오차를 줄이기도 한다.

## 9. Nav2 및 AMCL을 이용한 Localization

### 9-1. SLAM과 AMCL

SLAM을 이용하여 환경의 지도를 작성한 이후에는 저장된 지도를 이용해 로봇의 위치를 추정할 수 있다.

| 구분 | SLAM | AMCL |
|---|---|---|
| 지도 | 작성 및 갱신 | 기존 지도 사용 |
| 위치 추정 | O | O |
| 지도 작성 | O | X |
| 주요 목적 | 미지 환경의 지도 작성 및 위치 추정 | 알려진 환경에서의 위치 추정 |

AMCL은 이전 강의에서 학습한 Particle Filter를 이용하여 지도상에서 로봇의 위치를 추정한다.

### 9-2. Nav2 Bringup

Bringup은 시스템 실행에 필요한 Node와 초기 설정 등을 구성하는 과정이다.

저장된 지도 정보를 이용하여 Nav2를 실행할 수 있다.

```bash
ros2 launch nav2_bringup bringup_launch.py \
    map:=$HOME/robot_navigation/colcon_ws/map/world_map.yaml \
    use_sim_time:=true
```

지도 파일을 지정할 때 PGM 이미지가 아닌 YAML 파일의 경로를 사용한다.

`use_sim_time`은 Gazebo의 시뮬레이션 시간을 사용하기 위한 설정이다.

### 9-3. QoS Durability

Nav2를 먼저 실행하고 RViz2를 나중에 실행하면 `/map` Topic이 존재하더라도 지도가 표시되지 않을 수 있다.

```bash
ros2 topic info /map -v
```

Publisher와 Subscriber의 Durability 설정을 확인한다.

| Durability | 특징 |
|---|---|
| Volatile | 구독 이전에 발행된 데이터를 일반적으로 전달받지 않음 |
| Transient Local | Publisher가 보존한 데이터를 늦게 연결된 Subscriber에도 전달 가능 |

RViz2의 Map Display에서 Durability Policy를 Transient Local로 설정하면 이에 대응하는 Publisher로부터 기존 지도 데이터를 전달받을 수 있다.

Topic 이름과 Message Type뿐 아니라 QoS의 호환 여부도 확인해야 한다.

### 9-4. Initial Pose 설정

AMCL을 실행한 뒤 RViz2에서 로봇의 초기 위치와 방향을 설정한다.

```
RViz2 → 2D Pose Estimate
```

화살표의 시작점은 로봇의 초기 위치이며 화살표 방향은 로봇의 초기 Orientation에 해당한다.

실제 Gazebo 환경에서 로봇이 존재하는 위치와 최대한 일치하도록 설정한다.

### 9-5. Particle Cloud

RViz2에서 AMCL의 위치 가설과 추정 결과를 확인한다.

| Display | Topic |
|---|---|
| ParticleCloud | /particle_cloud |
| PoseWithCovariance | /amcl_pose |

Particle은 위치뿐 아니라 방향도 포함하는 로봇 Pose의 가설이다.

로봇이 이동하면서 새로운 센서 관측값을 얻으면 Particle의 가중치와 분포가 변경된다.

ParticleCloud가 표시되지 않을 경우 해당 Topic의 Reliability 설정도 확인한다.

## 10. SLAM 및 Localization의 한계

### 10-1. 대칭적인 환경

서로 다른 위치에서도 유사한 LiDAR Scan이 측정되는 경우 로봇의 위치를 구분하기 어렵다.

```
┌──────────┐       ┌──────────┐
│          │       │          │
│ Robot A  │       │ Pose B   │
│          │       │          │
└──────────┘       └──────────┘

 실제 위치           잘못된 위치 가설
```

TurtleBot3 World와 같이 대칭성이 높은 환경에서는 초기 위치를 잘못 설정했을 때 AMCL이 잘못된 위치로 수렴할 수 있다.

대칭성이 상대적으로 낮은 DQN Stage 4 환경에서도 Localization을 실습하였다.

```bash
ros2 launch turtlebot3_gazebo turtlebot3_dqn_stage4.launch.py
```

대칭성이 낮은 환경에서는 로봇이 이동하면서 서로 다른 환경 정보를 얻을 수 있으므로 위치 가설을 구분하기 상대적으로 쉽다.

### 10-2. 고속 주행 및 회전

로봇의 이동 속도와 회전 속도가 커지면 연속된 LiDAR Scan 사이의 위치 변화도 커진다.

두 Scan의 중첩 영역이 감소하거나 위치 예측 오차가 커지면 Scan Matching이 불안정해질 수 있다.

```
빠른 이동 및 회전
        ↓
Scan 사이의 위치 변화 증가
        ↓
Scan Matching 불안정
        ↓
Localization Error
        ↓
Map Distortion
```

로봇의 주행 속도를 설정할 때에는 센서의 측정 주기와 SLAM의 처리 성능도 고려해야 한다.

### 10-3. 센서 Noise

LiDAR의 측정 오차가 증가하면 동일한 환경을 관측하더라도 서로 다른 Scan 결과가 생성될 수 있다.

Gazebo에서는 센서 모델의 Noise 설정을 직접 변경하여 이러한 상황을 실험할 수 있다.

## 11. 5_slam 패키지

[5_slam 패키지](./5_slam/)

SLAM 실행 환경을 구성하고 Random Motion 및 센서 Noise가 지도 작성에 미치는 영향을 확인하기 위한 패키지이다.

### 11-1. 패키지 구조

```
5_slam/
├── 5_slam/
│   ├── __init__.py
│   └── random_motion.py
├── launch/
│   └── my_slam.launch.py
├── resource/
├── package.xml
├── setup.cfg
└── setup.py
```

### 11-2. random_motion.py

[random_motion.py](./5_slam/5_slam/random_motion.py)는 일정한 선속도로 전진하면서 각속도를 불규칙하게 변경하는 Node이다.

```python
self.pub = self.create_publisher(
    TwistStamped,
    '/cmd_vel',
    10
)

self.timer = self.create_timer(0.2, self.update)
```

```python
def update(self):
    msg = TwistStamped()

    msg.twist.linear.x = 0.3
    msg.twist.angular.z = random.uniform(-2.5, 1.8)

    self.pub.publish(msg)
```

| 항목 | 설정값 |
|---|---|
| 선속도 | 0.3m/s |
| 각속도 | -2.5 ~ 1.8rad/s |
| Timer | 0.2초 |
| 발행 주기 | 5Hz |
| Topic | /cmd_vel |
| Message Type | TwistStamped |

선속도는 고정되어 있으며 각속도만 무작위로 변경된다.

일정하게 이동하는 상황보다 불규칙한 회전이 발생하는 환경에서 SLAM의 위치 추정 및 정합 성능이 어떻게 달라지는지 확인하기 위한 코드이다.

```bash
ros2 run 5_slam random_motion
```

Random Motion 실습 시 기존 장애물 회피 Node나 Teleop 등 다른 `/cmd_vel` Publisher의 실행 여부를 확인해야 한다.

### 11-3. LiDAR Noise 변경

**수정한 원본 파일 경로**

```
/opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf
```

`model.sdf`는 Gazebo에서 사용하는 TurtleBot3 Burger의 물리적 구조와 센서 설정 등을 정의한다.

LiDAR 센서의 Noise를 변경하기 위해 GPU LiDAR 설정 부분의 `stddev` 항목을 수정하였다.

먼저 원본 파일을 백업한다.

```bash
cd /opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger

sudo cp model.sdf model.sdf.backup
sudo nano model.sdf
```

기존 설정:

```xml
<stddev>0.01</stddev>
```

실험을 위한 변경 설정:

```xml
<stddev>0.3</stddev>
```

| 설정 | 기존 | 변경 |
|---|---:|---:|
| Standard Deviation | 0.01 | 0.3 |
| 센서 Noise | 비교적 작음 | 크게 증가 |

Standard Deviation이 증가하면 LiDAR 측정값의 분산도 증가한다.

Noise가 포함된 Scan을 사용하면 Scan Matching과 지도 작성의 정확도가 감소할 수 있다.

실험 이후에는 원래 설정으로 복구한다.

```bash
sudo cp model.sdf.backup model.sdf
```

최종 `8_custom_config`에 저장된 모델의 LiDAR Standard Deviation은 0.01이다.

### 11-4. my_slam.launch.py

[my_slam.launch.py](./5_slam/launch/my_slam.launch.py)는 SLAM을 수행하기 위해 필요한 프로그램들을 하나의 명령어로 실행하도록 구성한 Launch 파일이다.

```
my_slam.launch.py
├── TurtleBot3 모델 설정
├── Gazebo World 실행
├── SLAM Toolbox 실행
├── RViz2 실행
└── 장애물 회피 Node 실행
```

참조하는 기존 Launch 파일의 원본 경로는 다음과 같다.

**Gazebo World Launch**

```
/opt/ros/jazzy/share/turtlebot3_gazebo/launch/turtlebot3_world.launch.py
```

**SLAM Toolbox Launch**

```
/opt/ros/jazzy/share/slam_toolbox/launch/online_async_launch.py
```

**RViz2 설정**

```
~/.rviz2/example.rviz
```

### 11-5. Launch 파일의 주요 구성 요소

| 구성 요소 | 역할 |
|---|---|
| SetEnvironmentVariable | TurtleBot3 모델 환경 변수 설정 |
| FindPackageShare | ROS 2 패키지의 Share 경로 탐색 |
| PathJoinSubstitution | 패키지 경로와 파일 경로 연결 |
| IncludeLaunchDescription | 다른 Launch 파일 포함 |
| PythonLaunchDescriptionSource | Python Launch 파일 지정 |
| ExecuteProcess | 외부 프로세스 실행 |
| LaunchDescription | 실행할 Action들을 구성 |

TurtleBot3 모델을 Launch 내부에서 설정한다.

```python
set_model = SetEnvironmentVariable(
    name='TURTLEBOT3_MODEL',
    value='burger'
)
```

Gazebo 실행을 위해 기존 TurtleBot3 Launch 파일을 포함한다.

```python
gazebo = IncludeLaunchDescription(
    PythonLaunchDescriptionSource(
        PathJoinSubstitution([
            FindPackageShare('turtlebot3_gazebo'),
            'launch',
            'turtlebot3_world.launch.py'
        ])
    )
)
```

SLAM Toolbox도 동일한 방식으로 실행한다.

```python
slam_toolbox = IncludeLaunchDescription(
    PythonLaunchDescriptionSource(
        PathJoinSubstitution([
            FindPackageShare('slam_toolbox'),
            'launch',
            'online_async_launch.py'
        ])
    )
)
```

RViz2는 저장한 설정 파일을 사용하도록 구성하였다.

```python
rviz = ExecuteProcess(
    cmd=[
        'rviz2',
        '-d',
        os.path.expanduser('~/.rviz2/example.rviz')
    ],
    output='screen'
)
```

장애물 회피 Node는 별도의 GNOME Terminal에서 실행하도록 구성하였다.

마지막으로 실행할 Action들을 `LaunchDescription`에 포함한다.

```python
return LaunchDescription([
    set_model,
    gazebo,
    slam_toolbox,
    rviz,
    navigate,
])
```

LaunchDescription에 Action을 나열한다고 해서 각 프로세스의 초기화가 반드시 순차적으로 완료되는 것은 아니다.

### 11-6. setup.py

[setup.py](./5_slam/setup.py)에는 Launch 파일을 설치 대상으로 등록한다.

```python
(
    'share/' + package_name + '/launch',
    ['launch/my_slam.launch.py']
),
```

Python Node인 `random_motion.py`는 `console_scripts`에 등록하여 실행할 수 있도록 구성하였다.

Launch 파일은 `generate_launch_description()`을 사용하고 `ros2 launch`로 실행하므로 일반 Python Node와 등록 방식이 다르다.

현재 `setup.py`에는 `my_slam.launch`에 대한 불필요한 Entry Point도 남아 있다. 해당 Launch 파일을 실행하는 데에는 `data_files` 등록만 필요하다.

### 11-7. 빌드 및 실행

```bash
cd ~/robot_navigation/colcon_ws

colcon build --packages-select 5_slam
source install/setup.bash
```

```bash
ros2 launch 5_slam my_slam.launch.py
```

## 12. SLAM Front-end와 Back-end

SLAM은 센서 측정값을 처리하는 Front-end와 상태 및 제약 관계를 최적화하는 Back-end로 구분할 수 있다.

```
Sensor Data
     ↓
Front-end
├── Feature Extraction
├── Scan Matching
├── Relative Motion Estimation
└── Constraint 생성
     ↓
Back-end
├── Graph Optimization
└── 누적 오차 보정
     ↓
Optimized Pose & Map
```

### 12-1. Front-end

LiDAR, Camera, Encoder 등의 센서 데이터를 처리하여 로봇의 상대적인 움직임과 주변 환경의 관측 관계를 추정한다.

이전에 학습한 ICP와 같은 Scan Matching 알고리즘도 Front-end에 활용될 수 있다.

### 12-2. Back-end

Front-end를 통해 얻은 상태와 제약 관계를 이용하여 전체적인 오차를 줄이는 Optimization을 수행한다.

현재 로봇의 위치뿐 아니라 이전에 추정한 Pose까지 함께 보정할 수 있다.

## 13. Factor Graph와 Loop Closure

### 13-1. Factor Graph

Factor Graph는 추정해야 하는 상태와 상태 사이의 제약 관계를 그래프로 표현하는 방법이다.

```
P0 ── [f01] ── P1 ── [f12] ── P2
                │               │
             [f1L]           [f2L]
                │               │
                └────── L ──────┘
```

| 구성 | 의미 |
|---|---|
| P0, P1, P2 | 로봇의 Pose |
| L | Landmark |
| f01, f12 | Pose 사이의 이동 제약 |
| f1L, f2L | Landmark 관측 제약 |

로봇이 이동하면서 새로운 Pose와 관측 관계가 추가된다.

Back-end에서는 각 제약 관계가 최대한 일치하도록 전체 상태를 최적화한다.

### 13-2. Loop Closure

로봇이 장시간 이동하면 Odometry와 Scan Matching에서 발생한 오차가 누적된다.

이전에 방문했던 장소로 돌아오더라도 추정된 위치는 처음 위치와 일치하지 않을 수 있다.

```
Before Loop Closure

P0 ─────────── P1
                │
                │
P4' ─── P3 ─── P2

P4'의 실제 위치는 P0와 동일
```

같은 장소를 다시 방문했다는 사실을 인식하면 이전 Pose와 현재 Pose 사이에 새로운 제약 관계를 추가할 수 있다.

```
Revisit Previous Place
          ↓
Loop Detection
          ↓
Loop Constraint 추가
          ↓
Graph Optimization
          ↓
Trajectory & Map Correction
```

Loop Closure는 현재 위치만 보정하는 것이 아니라 이전 경로의 누적 오차까지 줄이는 데 활용된다.

다만 대칭적인 환경에서는 서로 다른 장소를 동일한 장소로 판단할 가능성이 존재한다.

## 14. 6_gazebo 패키지와 Custom World

[6_gazebo 패키지](./6_gazebo/)

### 14-1. Custom World를 사용하는 이유

기본 TurtleBot3 World는 대칭적인 구조가 존재하기 때문에 Localization 과정에서 서로 다른 위치의 관측 결과가 유사하게 나타날 수 있다.

이번 실습에서는 장애물의 위치와 공간의 구조를 다르게 구성한 Custom World를 사용하였다.

![Custom World](./custom_world.png)

Custom World 파일과 해당 환경에 대한 PGM, YAML 지도 파일은 강사님께서 제공한 파일을 사용하였다.

### 14-2. 패키지 구조

```
6_gazebo/
├── 6_gazebo/
│   └── __init__.py
├── launch/
│   └── my_world.launch.py
├── worlds/
│   └── custom_world.world
├── resource/
├── package.xml
├── setup.cfg
└── setup.py
```

### 14-3. custom_world.world

[custom_world.world](./6_gazebo/worlds/custom_world.world)는 Gazebo에서 사용할 환경을 정의하는 파일이다.

World 파일에는 다음과 같은 정보가 포함될 수 있다.

- 환경 및 장애물 모델
- 물체의 위치와 방향
- 물체의 크기 및 형태
- 충돌 정보
- 물리적 특성 및 시각적 표현

World 파일은 로봇이 존재하는 환경을 정의하며, 로봇 자체의 센서 및 구동 설정은 별도의 Model 파일에서 관리한다.

### 14-4. my_world.launch.py의 원본 경로

**원본 파일**

```
/opt/ros/jazzy/share/turtlebot3_gazebo/launch/turtlebot3_world.launch.py
```

**복사 및 수정한 파일**

```
~/robot_navigation/colcon_ws/src/6_gazebo/launch/my_world.launch.py
```

기본 TurtleBot3 World를 실행하는 기존 Launch 파일을 복사하여 현재 패키지에서 관리하는 Custom World를 실행하도록 수정하였다.

### 14-5. my_world.launch.py 수정 내용

기존 Launch 파일은 `turtlebot3_gazebo` 패키지에 존재하는 World 파일을 사용한다.

이를 `6_gazebo` 패키지의 World 파일을 사용하도록 수정하였다.

실제 [my_world.launch.py](./6_gazebo/launch/my_world.launch.py)의 코드:

```python
world = os.path.join(
    get_package_share_directory('6_gazebo'),
    'worlds',
    'custom_world.world'
)
```

`get_package_share_directory()`는 해당 ROS 2 패키지의 설치된 Share 디렉토리를 반환한다.

`os.path.join()`을 이용하면 패키지의 설치 경로와 하위 디렉토리 및 파일명을 하나의 경로로 연결할 수 있다.

이번 수정에서는 World 파일 경로를 변경하였으며 기존 Gazebo 실행 및 로봇 생성 구조는 유지하였다.

### 14-6. my_world.launch.py 내부 실행 구조

```
my_world.launch.py
├── 6_gazebo/worlds/custom_world.world
├── ros_gz_sim/launch/gz_sim.launch.py
│   ├── Gazebo Server
│   └── Gazebo Client
├── turtlebot3_gazebo/launch/
│   ├── robot_state_publisher.launch.py
│   └── spawn_turtlebot3.launch.py
└── GZ_SIM_RESOURCE_PATH 설정
```

| 구성 요소 | 역할 |
|---|---|
| Gazebo Server | 물리 시뮬레이션 실행 |
| Gazebo Client | 시뮬레이션 환경 시각화 |
| Robot State Publisher | 로봇 모델 및 관절 상태에 따른 TF 제공 |
| Spawn Launch | Gazebo 내부에 로봇 생성 |
| GZ_SIM_RESOURCE_PATH | Gazebo 모델 리소스 탐색 경로 |

로봇의 초기 위치는 다음과 같이 설정되어 있다.

```python
x_pose = LaunchConfiguration('x_pose', default='-2.0')
y_pose = LaunchConfiguration('y_pose', default='-0.5')
```

World를 변경하더라도 Spawn Launch가 기존 패키지를 참조하므로 이 단계에서는 기본 TurtleBot3 모델을 사용한다.

### 14-7. setup.py

Launch 파일과 World 파일을 설치 대상으로 등록한다.

```python
(
    'share/' + package_name + '/launch',
    ['launch/my_world.launch.py']
),
(
    'share/' + package_name + '/worlds',
    ['worlds/custom_world.world']
),
```

World 파일이 소스 디렉토리에 존재하더라도 설치 대상으로 등록하지 않으면 `get_package_share_directory()`를 이용하여 파일을 찾지 못할 수 있다.

### 14-8. 빌드 및 실행

```bash
cd ~/robot_navigation/colcon_ws

colcon build --packages-select 6_gazebo
source install/setup.bash
```

```bash
ros2 launch 6_gazebo my_world.launch.py
```

## 15. Sensor Fusion 및 EKF 적용 시도

[7_sensor_fusion 패키지](./7_sensor_fusion/)

### 15-1. Sensor Fusion의 필요성

각 센서는 서로 다른 측정 특성과 오차를 가진다.

| Sensor | 측정 정보 | 한계 |
|---|---|---|
| Encoder | 바퀴 회전량 | Wheel Slip 및 헛바퀴 |
| LiDAR | 환경까지의 거리 | Noise 및 정합 오차 |
| IMU | 가속도 및 각속도 | Bias 및 Drift |

로봇이 벽에 충돌한 상태에서도 바퀴가 계속 회전하면 Encoder는 로봇이 이동하고 있다고 판단할 수 있다.

하지만 실제 로봇의 위치는 거의 변화하지 않는다.

Sensor Fusion은 여러 센서의 정보를 이용해 이러한 상태 추정 오차를 줄이기 위한 방법이다.

### 15-2. EKF 설정

이번 실습에서는 `robot_localization` 패키지의 EKF(Extended Kalman Filter)를 이용하여 Wheel Odometry와 IMU 정보를 결합하는 것을 시도하였다.

```
Wheel Odometry ──┐
                  ├── EKF → Filtered Odometry
IMU ──────────────┘
```

**원본 설정 파일 경로**

```
/opt/ros/jazzy/share/robot_localization/params/ekf.yaml
```

**복사한 파일 경로**

```
~/robot_navigation/colcon_ws/src/7_sensor_fusion/config/ekf.yaml
```

실제 [ekf.yaml](./7_sensor_fusion/config/ekf.yaml)에서 선택한 센서 정보는 다음과 같다.

| Sensor | 사용한 상태 변수 |
|---|---|
| Wheel Odometry | x, y, vx, vy |
| IMU | vyaw, ax |

주요 설정:

```yaml
frequency: 30.0
sensor_timeout: 0.1
two_d_mode: true

map_frame: map
odom_frame: odom
base_link_frame: base_footprint
world_frame: odom

publish_tf: true

odom0: /odom
imu0: /imu

imu0_remove_gravitational_acceleration: true
use_control: false
```

### 15-3. Sensor Fusion Launch 구성

```
7_sensor_fusion/
├── config/
│   └── ekf.yaml
├── launch/
│   └── sensor_fusion_slam.launch.py
├── package.xml
└── setup.py
```

기존 `5_slam/launch/my_slam.launch.py`를 복사하고 EKF Node를 추가하였다.

```python
ekf_config_path = PathJoinSubstitution([
    FindPackageShare('7_sensor_fusion'),
    'config',
    'ekf.yaml'
])

robot_localization_node = Node(
    package='robot_localization',
    executable='ekf_node',
    name='ekf_filter_node',
    output='screen',
    parameters=[ekf_config_path],
)
```

Gazebo와 EKF에서 동일한 Odometry 관련 TF를 중복 발행하지 않도록 다음 시스템 파일의 설정도 확인하고 수정하였다.

```
/opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf

/opt/ros/jazzy/share/turtlebot3_gazebo/params/turtlebot3_burger_bridge.yaml
```

### 15-4. 실습 중단 및 기존 SLAM 방식으로 전환

IMU는 충돌 순간의 가속도 변화를 측정할 수 있지만 가속도 정보만으로 정지 상태와 등속 운동을 완전히 구분하기는 어렵다.

또한 EKF를 적용하려면 Odometry 입력, TF 발행 주체 및 시뮬레이션 시간 등의 설정을 함께 확인해야 한다.

이번 강의에서는 Sensor Fusion의 설정과 적용을 시도하였으나 충분한 구현 및 검증 시간을 확보하기 어려워 해당 실습을 중단하였다.

이후 기존 Gazebo 설정을 복구하고 일반 SLAM 방식으로 실습을 진행하였다.

`7_sensor_fusion` 패키지는 실습 과정에서 작성한 코드로 남겨두었으며, 최종 `8_custom_config`의 Launch 구조에서는 EKF Node를 실행하지 않는다.

## 16. SLAM Toolbox의 Scan 처리 기준 변경

Sensor Fusion 실습 이후 SLAM Toolbox의 Scan 처리 기준을 조절하여 위치 보정 기회를 늘리는 방향으로 실습을 진행하였다.

### 16-1. 수정 대상 파일

```
/opt/ros/jazzy/share/slam_toolbox/config/mapper_params_online_async.yaml
```

이 파일에서 로봇의 이동 거리, 회전량 및 Scan 처리 시간 간격과 관련된 Parameter를 변경하였다.

### 16-2. 주요 변경값

최종 [mapper_params_online_async.yaml](./8_custom_config/config/mapper_params_online_async.yaml)에 저장된 값은 다음과 같다.

```yaml
minimum_time_interval: 0.1
minimum_travel_distance: 0.05
minimum_travel_heading: 0.05
```

| Parameter | 설정값 | 의미 |
|---|---:|---|
| minimum_time_interval | 0.1 | Scan 처리 최소 시간 간격 0.1초 |
| minimum_travel_distance | 0.05 | 최소 이동 거리 기준 5cm |
| minimum_travel_heading | 0.05 | 최소 회전량 기준 약 2.86° |

기존보다 Scan 처리 조건을 완화하여 로봇이 이동하거나 회전할 때 환경 관측 정보를 이용한 위치 보정 기회를 늘리고자 하였다.

```
Odometry Prediction
         ↓
Scan Matching
         ↓
Odometry Prediction
         ↓
Scan Matching
```

### 16-3. 센서 주기와 SLAM 처리 주기

최종 로봇 모델의 `model.sdf`에는 LiDAR 측정 주기가 다음과 같이 설정되어 있다.

```xml
<update_rate>5</update_rate>
```

따라서 LiDAR는 시뮬레이션 시간 기준으로 초당 약 5회의 Scan을 생성하도록 설정되어 있다.

`minimum_time_interval`을 0.1초로 설정하더라도 새로운 LiDAR 데이터가 초당 10회 생성되는 것은 아니다.

실제 Scan 처리 주기는 센서의 측정 주기, 이동 거리, 회전량, 처리 성능 등의 영향을 함께 받는다.

Scan 처리 조건을 완화하면 위치 보정 기회를 늘릴 수 있지만 연산량도 증가할 수 있으며 모든 위치 추정 오류를 해결할 수 있는 것은 아니다.

---

## 17. ROS 2 시스템 파일과 Custom Config

이번 실습에서는 Parameter의 동작을 확인하기 위해 `/opt/ros/jazzy/share/` 내부의 파일들을 직접 수정하였다.

하지만 실제 프로젝트를 개발할 때에는 시스템 파일을 직접 수정하는 방식보다 필요한 파일을 자체 패키지에서 관리하는 방식이 적절하다.

### 17-1. 시스템 파일을 직접 수정하는 방식의 문제점

**재현성 문제**

현재 컴퓨터의 시스템 파일을 수정하더라도 변경된 내용은 자체 개발 패키지에 포함되지 않는다.

GitHub에 개발한 코드만 Push하면 다른 컴퓨터에서는 기본 시스템 설정을 사용하게 되므로 동일한 실행 결과를 얻기 어려울 수 있다.

**패키지 업데이트 문제**

ROS 2 패키지 업데이트 또는 재설치 과정에서 직접 수정한 시스템 파일이 원래 설정이나 새로운 설정으로 교체될 수 있다.

**설정 관리 문제**

어떤 파일을 수정했는지 확인하기 어렵고 실험 환경을 다시 구성할 때 기존 변경 내용을 찾기 어려워진다.

### 17-2. 자체 패키지에서 설정 관리

필요한 Launch, Config, Model 파일을 자체 패키지로 가져온 뒤 해당 파일을 참조하도록 경로를 수정한다.

```
기존 방식

Launch
  ↓
/opt/ros/jazzy/share/
  ↓
시스템 설정 파일
```

```
변경 방식

Custom Launch
  ↓
8_custom_config
├── launch/
├── config/
└── models/
```

중요한 것은 파일을 복사하는 작업 자체가 아니라 **복사한 파일을 실제 프로그램이 사용하도록 참조 경로를 변경하는 것**이다.

파일을 수정하더라도 Launch가 기존 시스템 파일을 참조하고 있다면 자체 패키지의 변경 내용은 적용되지 않는다.

이러한 설정 관리 구조를 구현하기 위해 `8_custom_config` 패키지를 구성하였다.

---

## 18. 8_custom_config 패키지 구성

[8_custom_config 패키지](./8_custom_config/)

### 18-1. 패키지 생성

```bash
cd ~/robot_navigation/colcon_ws/src

ros2 pkg create 8_custom_config --build-type ament_python
```

```bash
cd 8_custom_config
mkdir -p launch config models
```

| Directory | 역할 |
|---|---|
| launch | 프로그램 실행 및 파일 간 연결 관계 관리 |
| config | SLAM 및 센서 관련 Parameter 관리 |
| models | 로봇 모델과 센서, 물리적 특성 관리 |

### 18-2. Launch 파일의 원본 경로

기존 실습 패키지와 ROS 2 시스템 패키지에서 필요한 Launch 파일을 가져왔다.

**① my_slam.launch.py**

원본:

```
~/robot_navigation/colcon_ws/src/5_slam/launch/my_slam.launch.py
```

변경 후:

```
8_custom_config/launch/custom_slam.launch.py
```

Gazebo, SLAM Toolbox, RViz2 및 주행 Node를 한 번에 실행하기 위해 가져왔다.

**② my_world.launch.py**

최초 원본:

```
/opt/ros/jazzy/share/turtlebot3_gazebo/launch/turtlebot3_world.launch.py
```

6번 패키지에서 수정한 파일:

```
~/robot_navigation/colcon_ws/src/6_gazebo/launch/my_world.launch.py
```

최종 변경 후:

```
8_custom_config/launch/my_world_edit.launch.py
```

Custom World를 실행하고 자체 Spawn Launch를 참조하기 위해 가져왔다.

**③ online_async_launch.py**

원본:

```
/opt/ros/jazzy/share/slam_toolbox/launch/online_async_launch.py
```

변경 후:

```
8_custom_config/launch/online_async_custom.launch.py
```

SLAM Toolbox에서 자체 패키지의 YAML 설정을 읽도록 변경하기 위해 가져왔다.

**④ spawn_turtlebot3.launch.py**

원본:

```
/opt/ros/jazzy/share/turtlebot3_gazebo/launch/spawn_turtlebot3.launch.py
```

변경 후:

```
8_custom_config/launch/spawn_my_burger.launch.py
```

Gazebo에서 로봇을 생성할 때 자체 패키지의 로봇 모델을 사용하도록 변경하기 위해 가져왔다.

**⑤ sensor_fusion_slam.launch.py**

원본:

```
~/robot_navigation/colcon_ws/src/7_sensor_fusion/launch/sensor_fusion_slam.launch.py
```

초기에는 해당 파일도 가져왔으나 Sensor Fusion 실습을 중단하면서 최종 Custom Config의 Launch 구성에서는 제외하였다.

### 18-3. Config 파일의 원본 경로

**① mapper_params_online_async.yaml**

원본:

```
/opt/ros/jazzy/share/slam_toolbox/config/mapper_params_online_async.yaml
```

복사 위치:

```
8_custom_config/config/mapper_params_online_async.yaml
```

지도 해상도, Scan Matching, Loop Closure 등의 SLAM 관련 설정을 자체 패키지에서 관리하기 위한 파일이다.

**② turtlebot3_burger_bridge.yaml**

원본:

```
/opt/ros/jazzy/share/turtlebot3_gazebo/params/turtlebot3_burger_bridge.yaml
```

복사 위치:

```
8_custom_config/config/turtlebot3_burger_bridge.yaml
```

Gazebo와 ROS 2 사이의 Topic 및 Message 전달 관계를 관리하기 위해 가져온 파일이다.

**③ ekf.yaml**

최초 원본:

```
/opt/ros/jazzy/share/robot_localization/params/ekf.yaml
```

7번 패키지에서 수정한 파일:

```
~/robot_navigation/colcon_ws/src/7_sensor_fusion/config/ekf.yaml
```

최종 복사 위치:

```
8_custom_config/config/ekf.yaml
```

Sensor Fusion 설정을 관리하기 위해 가져온 파일이지만 이번 최종 실행 구성에서는 사용하지 않는다.

### 18-4. Model 파일의 원본 경로

TurtleBot3 Burger의 모델 디렉토리 전체를 가져왔다.

**원본 경로**

```
/opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger/
```

```bash
cp -r /opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger models/
```

`cp -r`은 디렉토리 내부의 파일을 포함하여 재귀적으로 복사할 때 사용한다.

복사한 모델의 구조는 다음과 같다.

```
models/
└── turtlebot3_burger/
    ├── model-1_4.sdf
    ├── model.config
    └── model.sdf
```

| 파일 | 역할 |
|---|---|
| model.sdf | 현재 Spawn Launch에서 참조하는 로봇 모델 |
| model-1_4.sdf | 다른 SDF 형식 버전의 모델 파일 |
| model.config | 모델 정보와 SDF 파일 관련 설정 |

실제 `spawn_my_burger.launch.py`에서는 `model.sdf`를 직접 지정하여 사용한다.

### 18-5. 최종 패키지 구조

```
8_custom_config/
├── 8_custom_config/
│   └── __init__.py
│
├── launch/
│   ├── custom_slam.launch.py
│   ├── my_world_edit.launch.py
│   ├── online_async_custom.launch.py
│   └── spawn_my_burger.launch.py
│
├── config/
│   ├── ekf.yaml
│   ├── mapper_params_online_async.yaml
│   └── turtlebot3_burger_bridge.yaml
│
├── models/
│   └── turtlebot3_burger/
│       ├── model-1_4.sdf
│       ├── model.config
│       └── model.sdf
│
├── resource/
├── package.xml
├── setup.cfg
└── setup.py
```

최종적으로 Launch 파일 4개, YAML 파일 3개 및 TurtleBot3 Burger 모델 파일을 관리한다.

Custom World 파일은 `8_custom_config`로 복사하지 않고 기존 `6_gazebo` 패키지의 World 파일을 참조하도록 구성하였다.

---

## 19. custom_slam.launch.py

[custom_slam.launch.py](./8_custom_config/launch/custom_slam.launch.py)

### 19-1. 파일의 역할

전체 SLAM 시스템을 한 번에 실행하기 위한 최상위 Launch 파일이다.

기존 `my_slam.launch.py`에서는 시스템 패키지의 Gazebo 및 SLAM Launch를 직접 사용하였다.

```
my_slam.launch.py
├── turtlebot3_gazebo/
│   └── turtlebot3_world.launch.py
└── slam_toolbox/
    └── online_async_launch.py
```

하지만 이러한 구조에서는 자체 패키지로 가져온 Launch 파일과 설정 파일이 사용되지 않는다.

따라서 Gazebo와 SLAM Toolbox의 Launch 참조 경로를 변경하였다.

### 19-2. Gazebo 참조 경로 변경

변경 전:

```python
PathJoinSubstitution([
    FindPackageShare('turtlebot3_gazebo'),
    'launch',
    'turtlebot3_world.launch.py'
])
```

변경 후:

```python
PathJoinSubstitution([
    FindPackageShare('8_custom_config'),
    'launch',
    'my_world_edit.launch.py'
])
```

이제 기존 TurtleBot3 World Launch가 아니라 직접 수정한 `my_world_edit.launch.py`를 실행한다.

### 19-3. SLAM Toolbox 참조 경로 변경

변경 전:

```python
PathJoinSubstitution([
    FindPackageShare('slam_toolbox'),
    'launch',
    'online_async_launch.py'
])
```

변경 후:

```python
PathJoinSubstitution([
    FindPackageShare('8_custom_config'),
    'launch',
    'online_async_custom.launch.py'
])
```

이를 통해 직접 관리하는 SLAM Parameter를 사용할 수 있도록 연결한다.

### 19-4. 최종 실행 구조

```
custom_slam.launch.py
├── TURTLEBOT3_MODEL = burger
├── my_world_edit.launch.py
├── online_async_custom.launch.py
├── RViz2
│   └── ~/.rviz2/example.rviz
└── GNOME Terminal
    └── 3_lidar의 장애물 회피 Node
```

기존 RViz2 및 주행 Node 실행 구조는 유지하였으며 Sensor Fusion Node는 포함하지 않았다.

---

## 20. my_world_edit.launch.py

[my_world_edit.launch.py](./8_custom_config/launch/my_world_edit.launch.py)

### 20-1. 파일의 역할

Gazebo에서 Custom World를 실행하고 해당 환경에 TurtleBot3를 생성하는 Launch 파일이다.

기존 `6_gazebo`의 `my_world.launch.py`를 가져와 로봇 생성에 사용하는 Spawn Launch의 경로를 변경하였다.

### 20-2. Launch 디렉토리 구분

기존 시스템 패키지의 Launch 디렉토리는 유지하고 현재 패키지의 Launch 디렉토리를 별도로 추가하였다.

```python
launch_file_dir = os.path.join(
    get_package_share_directory('turtlebot3_gazebo'),
    'launch'
)

launch_file_dir2 = os.path.join(
    get_package_share_directory('8_custom_config'),
    'launch'
)
```

| 변수 | 참조하는 패키지 |
|---|---|
| launch_file_dir | turtlebot3_gazebo |
| launch_file_dir2 | 8_custom_config |

기존 디렉토리 변수를 모두 변경하지 않은 이유는 Robot State Publisher 등 시스템 패키지에서 그대로 사용하는 파일이 존재하기 때문이다.

### 20-3. World 파일 참조

Custom World는 기존 `6_gazebo` 패키지의 파일을 그대로 사용한다.

```python
world = os.path.join(
    get_package_share_directory('6_gazebo'),
    'worlds',
    'custom_world.world'
)
```

따라서 `8_custom_config`를 실행하기 위해서는 `6_gazebo` 패키지도 빌드 및 설치되어 있어야 한다.

### 20-4. Spawn Launch 변경

변경 전:

```python
os.path.join(
    launch_file_dir,
    'spawn_turtlebot3.launch.py'
)
```

변경 후:

```python
os.path.join(
    launch_file_dir2,
    'spawn_my_burger.launch.py'
)
```

기존 Spawn Launch 대신 직접 수정한 Spawn Launch를 실행한다.

### 20-5. Robot State Publisher

Robot State Publisher는 기존 시스템 패키지의 Launch 파일을 그대로 사용한다.

```python
os.path.join(
    launch_file_dir,
    'robot_state_publisher.launch.py'
)
```

Gazebo의 모델 리소스 탐색 경로 역시 기존 `turtlebot3_gazebo/models` 경로를 사용한다.

### 20-6. 최종 연결 관계

```
my_world_edit.launch.py
├── 6_gazebo/worlds/custom_world.world
├── ros_gz_sim/launch/gz_sim.launch.py
├── turtlebot3_gazebo/launch/
│   └── robot_state_publisher.launch.py
└── 8_custom_config/launch/
    └── spawn_my_burger.launch.py
```

World 실행 구조는 기존 패키지에서 활용하고 로봇을 생성하는 Launch만 자체 패키지의 파일로 변경하였다.

---

## 21. spawn_my_burger.launch.py

[spawn_my_burger.launch.py](./8_custom_config/launch/spawn_my_burger.launch.py)

### 21-1. 파일의 역할

Gazebo에서 TurtleBot3 모델을 생성하고 Gazebo와 ROS 2 사이의 Bridge를 실행하는 Launch 파일이다.

주요 역할은 다음과 같다.

- TurtleBot3 모델 확인
- 로봇 모델 파일 경로 설정
- 로봇 초기 위치 설정
- Gazebo 내부에 로봇 생성
- ROS-Gazebo Bridge 실행

### 21-2. 로봇 모델 설정

```python
TURTLEBOT3_MODEL = os.environ['TURTLEBOT3_MODEL']

model_folder = 'turtlebot3_' + TURTLEBOT3_MODEL
```

최상위 Launch에서 `TURTLEBOT3_MODEL`을 `burger`로 설정하였으므로 다음 모델 폴더를 사용하게 된다.

```
turtlebot3_burger
```

### 21-3. SDF 파일의 참조 경로 변경

기존에는 시스템 패키지에 설치된 모델 파일을 사용하였다.

```
/opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf
```

이를 자체 패키지의 모델 파일을 참조하도록 변경하였다.

```python
urdf_path = os.path.join(
    get_package_share_directory('8_custom_config'),
    'models',
    model_folder,
    'model.sdf'
)
```

변수명은 `urdf_path`이지만 실제 참조하는 파일은 SDF 형식의 `model.sdf`이다.

최종적으로 다음 파일을 사용한다.

```
8_custom_config/models/turtlebot3_burger/model.sdf
```

이제 LiDAR Noise, 센서 설정 및 물리 모델의 설정을 자체 패키지에서 관리할 수 있다.

### 21-4. 로봇 생성

```python
start_gazebo_ros_spawner_cmd = Node(
    package='ros_gz_sim',
    executable='create',
    arguments=[
        '-name', TURTLEBOT3_MODEL,
        '-file', urdf_path,
        '-x', x_pose,
        '-y', y_pose,
        '-z', '0.01'
    ],
    output='screen',
)
```

`ros_gz_sim`의 `create` Executable을 이용해 지정한 모델을 Gazebo에 생성한다.

초기 위치는 상위 Launch인 `my_world_edit.launch.py`에서 전달받는다.

### 21-5. Bridge 설정

Gazebo와 ROS 2는 서로 다른 통신 및 Message 구조를 사용하기 때문에 데이터를 전달하기 위한 Bridge가 필요하다.

현재 코드의 Bridge 설정 경로는 다음과 같다.

```python
bridge_params = os.path.join(
    get_package_share_directory('turtlebot3_gazebo'),
    'params',
    model_folder+'_bridge.yaml'
)
```

해당 설정을 이용하여 Bridge Node를 실행한다.

```python
start_gazebo_ros_bridge_cmd = Node(
    package='ros_gz_bridge',
    executable='parameter_bridge',
    arguments=[
        '--ros-args',
        '-p',
        f'config_file:={bridge_params}',
    ],
    output='screen',
)
```

현재 저장된 코드에서는 로봇 모델의 참조 경로만 자체 패키지로 변경하였으며 Bridge 설정은 기존 시스템 패키지를 사용하고 있다.

```
spawn_my_burger.launch.py
├── 자체 패키지
│   └── models/turtlebot3_burger/model.sdf
└── 시스템 패키지
    └── turtlebot3_gazebo/params/
        └── turtlebot3_burger_bridge.yaml
```

Bridge YAML 파일은 `8_custom_config/config`에도 복사되어 있지만 현재 Launch에서는 참조하지 않는다.

TurtleBot3 Burger가 아닌 모델을 사용하는 경우에는 Camera Image Bridge도 추가로 실행하도록 구성되어 있다. 이번 실습에서는 Burger 모델을 사용하므로 해당 Image Bridge는 실행하지 않는다.

---

## 22. online_async_custom.launch.py

[online_async_custom.launch.py](./8_custom_config/launch/online_async_custom.launch.py)

### 22-1. 파일의 역할

SLAM Toolbox를 실행하고 지도 작성과 위치 추정에 필요한 Parameter를 불러오는 Launch 파일이다.

원본 파일:

```
/opt/ros/jazzy/share/slam_toolbox/launch/online_async_launch.py
```

기존 SLAM Toolbox의 실행 구조는 유지하고 YAML 파일의 참조 경로를 변경하였다.

### 22-2. SLAM Parameter 경로 수정

기존에는 SLAM Toolbox 패키지 내부의 설정 파일을 사용하였다.

```
/opt/ros/jazzy/share/slam_toolbox/config/mapper_params_online_async.yaml
```

이를 자체 패키지에서 관리하는 YAML 파일로 변경하였다.

```python
declare_slam_params_file_cmd = DeclareLaunchArgument(
    'slam_params_file',
    default_value=os.path.join(
        get_package_share_directory("8_custom_config"),
        'config',
        'mapper_params_online_async.yaml'
    ),
    description='Full path to the ROS2 parameters file to use for the slam_toolbox node'
)
```

`slam_params_file`의 기본 경로가 자체 패키지의 Config 파일을 가리키도록 변경한 것이다.

### 22-3. LifecycleNode

SLAM Toolbox는 `LifecycleNode`를 이용하여 실행한다.

```python
start_async_slam_toolbox_node = LifecycleNode(
    parameters=[
        slam_params_file,
        {
            'use_lifecycle_manager': use_lifecycle_manager,
            'use_sim_time': use_sim_time
        }
    ],
    package='slam_toolbox',
    executable='async_slam_toolbox_node',
    name='slam_toolbox',
    output='screen',
    namespace=''
)
```

실제 SLAM 알고리즘을 새롭게 구현하는 것이 아니라 기존 SLAM Toolbox의 Executable을 실행하면서 자체 설정 파일을 전달한다.

### 22-4. Lifecycle 관련 설정

| Launch Argument | 기본값 | 역할 |
|---|---|---|
| autostart | true | 자동 초기화 및 활성화 |
| use_lifecycle_manager | false | 외부 Lifecycle Manager 사용 여부 |
| use_sim_time | true | 시뮬레이션 시간 사용 |
| slam_params_file | 자체 YAML 경로 | SLAM Parameter 파일 지정 |

기본 설정에서는 외부 Lifecycle Manager를 사용하지 않고 Configure 및 Activate 과정이 자동으로 진행되도록 구성되어 있다.

```
LifecycleNode
      ↓
Configure
      ↓
Inactive
      ↓
Activate
      ↓
Active
```

### 22-5. 최종 연결 관계

```
online_async_custom.launch.py
              ↓
8_custom_config/config/
mapper_params_online_async.yaml
              ↓
slam_toolbox/
async_slam_toolbox_node
              ↓
Mapping & Localization
```

이후 지도 해상도와 Scan Matching 등의 설정을 변경할 때 시스템 파일이 아닌 자체 패키지의 YAML 파일을 수정할 수 있다.

---

## 23. Custom Config의 Config 및 Model 파일

### 23-1. mapper_params_online_async.yaml

[mapper_params_online_async.yaml](./8_custom_config/config/mapper_params_online_async.yaml)

SLAM Toolbox에서 사용할 좌표계, 센서 Topic, 지도 해상도 및 Optimization 관련 Parameter를 관리한다.

**좌표계 및 센서 설정**

```yaml
odom_frame: odom
map_frame: map
base_frame: base_footprint
scan_topic: /scan
mode: mapping
```

| Parameter | 역할 |
|---|---|
| odom_frame | 상대 이동 추정 좌표계 |
| map_frame | 지도 기준 좌표계 |
| base_frame | 로봇의 기준 좌표계 |
| scan_topic | 입력 LaserScan Topic |
| mode | SLAM 동작 모드 |

**지도 및 Scan 처리 설정**

```yaml
transform_publish_period: 0.02
map_update_interval: 5.0
resolution: 0.05

minimum_time_interval: 0.1
minimum_travel_distance: 0.05
minimum_travel_heading: 0.05

transform_timeout: 0.2
tf_buffer_duration: 30.0
```

| Parameter | 설정값 | 역할 |
|---|---:|---|
| transform_publish_period | 0.02 | Transform 발행 주기 |
| map_update_interval | 5.0 | 지도 갱신 간격 |
| resolution | 0.05 | 지도 해상도 |
| minimum_time_interval | 0.1 | Scan 처리 최소 시간 간격 |
| minimum_travel_distance | 0.05 | 최소 이동 거리 기준 |
| minimum_travel_heading | 0.05 | 최소 회전량 기준 |
| transform_timeout | 0.2 | Transform 대기 시간 |
| tf_buffer_duration | 30.0 | TF Buffer 유지 시간 |

**Scan Matching 및 Loop Closure 설정**

```yaml
use_scan_matching: true
use_scan_barycenter: true
scan_buffer_size: 10

do_loop_closing: true
loop_search_maximum_distance: 3.0
loop_match_minimum_chain_size: 10
```

Scan Matching을 이용하여 위치를 추정하고 Loop Closure를 통해 이전에 방문한 장소와의 제약 관계를 활용한다.

**Optimization Solver**

```yaml
solver_plugin: solver_plugins::CeresSolver
ceres_linear_solver: SPARSE_NORMAL_CHOLESKY
ceres_preconditioner: SCHUR_JACOBI
ceres_trust_strategy: LEVENBERG_MARQUARDT
```

CeresSolver를 이용하여 SLAM에서 구성한 제약 관계를 최적화하도록 설정되어 있다.

### 23-2. turtlebot3_burger_bridge.yaml

[turtlebot3_burger_bridge.yaml](./8_custom_config/config/turtlebot3_burger_bridge.yaml)

Gazebo와 ROS 2 사이에서 전달할 Topic 및 Message Type과 데이터 전달 방향을 정의한다.

```
Gazebo Sensor / Plugin
          ↕
Gazebo Transport
          ↕
ROS-Gazebo Bridge
          ↕
ROS 2 Topics
```

실제 복사한 YAML 파일에는 다음 Topic들이 등록되어 있다.

| Topic | ROS 2 Message Type | 방향 |
|---|---|---|
| clock | rosgraph_msgs/msg/Clock | Gazebo → ROS 2 |
| joint_states | sensor_msgs/msg/JointState | Gazebo → ROS 2 |
| odom | nav_msgs/msg/Odometry | Gazebo → ROS 2 |
| tf | tf2_msgs/msg/TFMessage | Gazebo → ROS 2 |
| cmd_vel | geometry_msgs/msg/TwistStamped | ROS 2 → Gazebo |
| imu | sensor_msgs/msg/Imu | Gazebo → ROS 2 |
| scan | sensor_msgs/msg/LaserScan | Gazebo → ROS 2 |

예를 들어 LiDAR 데이터의 연결은 다음과 같이 설정되어 있다.

```yaml
- ros_topic_name: "scan"
  gz_topic_name: "scan"
  ros_type_name: "sensor_msgs/msg/LaserScan"
  gz_type_name: "gz.msgs.LaserScan"
  direction: GZ_TO_ROS
```

Gazebo의 LiDAR 데이터를 ROS 2의 LaserScan Message로 전달하도록 정의한 것이다.

반대로 `/cmd_vel`은 ROS 2에서 발행한 속도 명령을 Gazebo의 구동 시스템으로 전달한다.

현재 Spawn Launch는 시스템 패키지의 Bridge 설정을 참조하고 있으므로 위 자체 YAML 파일은 복사 및 설치 대상으로만 관리하고 있다.

### 23-3. model.sdf

[model.sdf](./8_custom_config/models/turtlebot3_burger/model.sdf)

Gazebo에서 사용할 로봇의 물리 모델 및 센서 설정을 정의한다.

- 로봇 몸체 및 바퀴 구조
- 센서 장착 위치
- 충돌 및 물리 정보
- LiDAR 측정 주기와 Noise
- IMU 측정 주기와 Noise
- Differential Drive Plugin
- Odometry 및 TF 발행 설정

최종 모델 파일에서 확인한 주요 설정:

| 항목 | 설정값 |
|---|---:|
| LiDAR Update Rate | 5Hz |
| LiDAR Noise Standard Deviation | 0.01 |
| IMU Update Rate | 200Hz |
| Odometry Publisher Frequency | 30Hz |

LiDAR 센서의 Noise 설정은 다음과 같다.

```xml
<noise>
    <type>gaussian</type>
    <mean>0.0</mean>
    <stddev>0.01</stddev>
</noise>
```

Differential Drive Plugin에서는 Odometry와 TF 관련 설정을 관리한다.

```xml
<odom_topic>odom</odom_topic>
<frame_id>odom</frame_id>
<odom_publisher_frequency>30</odom_publisher_frequency>
<tf_topic>/tf</tf_topic>
```

최종 Custom Config에서는 EKF를 사용하지 않으므로 Gazebo의 기존 Odometry 및 TF 발행 구조를 유지한다.

### 23-4. ekf.yaml

[ekf.yaml](./8_custom_config/config/ekf.yaml)

7번 Sensor Fusion 패키지에서 작성한 설정 파일을 가져온 것이다.

최종 Custom SLAM Launch에는 EKF Node가 포함되지 않으므로 이번 실행 구조에서는 사용하지 않는다.

---

## 24. Custom Config 전체 파일 연결 관계

이번 실습에서 가장 중요한 부분은 각각의 파일이 어떤 역할을 하며 어떤 파일을 참조하는지 파악하는 것이다.

### 24-1. Launch 및 설정 파일 연결 구조

```mermaid
flowchart TD
    A["custom_slam.launch.py"]

    A --> B["my_world_edit.launch.py"]
    A --> C["online_async_custom.launch.py"]
    A --> D["RViz2<br/>example.rviz"]
    A --> E["3_lidar<br/>Obstacle Avoidance"]

    B --> F["6_gazebo<br/>custom_world.world"]
    B --> G["ros_gz_sim<br/>gz_sim.launch.py"]
    B --> H["turtlebot3_gazebo<br/>robot_state_publisher.launch.py"]
    B --> I["spawn_my_burger.launch.py"]

    I --> J["8_custom_config<br/>model.sdf"]
    I --> K["turtlebot3_gazebo<br/>bridge.yaml"]

    C --> L["8_custom_config<br/>mapper_params_online_async.yaml"]
    C --> M["async_slam_toolbox_node"]

    L -. Parameter .-> M
```

### 24-2. 파일별 역할과 참조 관계

| 파일 | 역할 | 참조 대상 |
|---|---|---|
| custom_slam.launch.py | 전체 실행 관리 | World Launch, SLAM Launch, RViz2, 주행 Node |
| my_world_edit.launch.py | Gazebo 환경 실행 | World 파일, Gazebo Launch, Robot State Publisher, Spawn Launch |
| spawn_my_burger.launch.py | 로봇 생성 및 Bridge 실행 | SDF 모델, 시스템 Bridge YAML |
| online_async_custom.launch.py | SLAM Toolbox 실행 | 자체 SLAM Parameter |
| custom_world.world | 시뮬레이션 환경 정의 | 6_gazebo에서 관리 |
| model.sdf | 로봇 및 센서 모델 정의 | 8_custom_config에서 관리 |
| mapper_params_online_async.yaml | SLAM 관련 설정 | SLAM Toolbox Node에서 사용 |
| turtlebot3_burger_bridge.yaml | Gazebo와 ROS 2 간 통신 설정 | 자체 복사본은 현재 미사용 |
| ekf.yaml | EKF Sensor Fusion 설정 | 최종 Launch에서 미사용 |

### 24-3. ROS 2 데이터 흐름

```mermaid
flowchart TD
    A["Obstacle Avoidance Node"]
    B["ROS-Gazebo Bridge"]
    C["Gazebo TurtleBot3"]
    D["LiDAR"]
    E["Differential Drive"]
    F["SLAM Toolbox"]
    G["Occupancy Grid Map"]
    H["map → odom TF"]
    I["RViz2"]

    A -->|"/cmd_vel"| B
    B --> C

    C --> D
    C --> E

    D --> B
    E --> B

    B -->|"/scan"| A
    B -->|"/scan"| F
    B -->|"Odometry 관련 TF"| F

    F --> G
    F --> H

    G --> I
    H --> I
```

장애물 회피 Node에서 속도 명령을 발행하면 ROS-Gazebo Bridge를 통해 Gazebo의 로봇으로 전달된다.

로봇이 이동하면서 생성한 LiDAR와 Odometry 정보는 다시 ROS 2로 전달된다.

SLAM Toolbox는 LaserScan 및 Odometry 관련 TF를 이용하여 위치 추정과 지도 작성을 수행한다.

RViz2에서는 작성된 지도와 로봇의 위치, 센서 데이터를 확인할 수 있다.

### 24-4. 파일 경로 탐색 방식

이번 Launch 파일에서는 두 가지 패키지 경로 탐색 방식을 사용하였다.

**FindPackageShare와 PathJoinSubstitution**

```python
PathJoinSubstitution([
    FindPackageShare('8_custom_config'),
    'launch',
    'my_world_edit.launch.py'
])
```

Launch 시스템에서 실행 과정에 필요한 경로를 평가하는 Substitution 방식이다.

**get_package_share_directory와 os.path.join**

```python
os.path.join(
    get_package_share_directory('8_custom_config'),
    'config',
    'mapper_params_online_async.yaml'
)
```

Python 코드에서 패키지의 설치 경로를 직접 구한 뒤 파일 경로를 연결하는 방식이다.

| 파일 | 사용 방식 |
|---|---|
| my_slam.launch.py | FindPackageShare, PathJoinSubstitution |
| sensor_fusion_slam.launch.py | FindPackageShare, PathJoinSubstitution |
| custom_slam.launch.py | FindPackageShare, PathJoinSubstitution |
| my_world.launch.py | get_package_share_directory, os.path.join |
| my_world_edit.launch.py | get_package_share_directory, os.path.join |
| spawn_my_burger.launch.py | get_package_share_directory, os.path.join |
| online_async_custom.launch.py | get_package_share_directory, os.path.join |

두 방식 모두 특정 컴퓨터의 설치 경로를 직접 작성하는 것보다 패키지 위치를 기준으로 파일을 찾기 편하다.

---

## 25. setup.py와 glob()

[8_custom_config/setup.py](./8_custom_config/setup.py)

### 25-1. data_files

ROS 2의 Python 패키지에서 Launch, YAML, SDF 등의 파일은 일반 Python Node와 다르게 관리한다.

`setup.py`의 `data_files`는 빌드 및 설치 과정에서 패키지의 Share 디렉토리에 함께 설치할 파일을 정의한다.

각 항목은 다음과 같은 Tuple 구조를 가진다.

```
(설치할 경로, 설치할 파일 목록)
```

기존에는 파일명을 하나씩 직접 작성하였다.

```python
(
    'share/' + package_name + '/launch',
    [
        'launch/custom_slam.launch.py',
        'launch/my_world_edit.launch.py',
        'launch/online_async_custom.launch.py',
        'launch/spawn_my_burger.launch.py'
    ]
),
```

파일이 추가될 때마다 `setup.py`를 수정해야 한다는 불편함이 존재한다.

### 25-2. glob()

`glob()`은 특정 패턴과 일치하는 파일이나 디렉토리 경로를 찾아 리스트로 반환하는 함수이다.

```python
from glob import glob
```

```python
glob('launch/*.launch.py')
```

위 코드는 `launch` 디렉토리에서 `.launch.py`로 끝나는 항목들을 찾아 리스트로 반환한다.

따라서 파일명을 하나씩 직접 등록하지 않아도 해당 패턴에 일치하는 파일을 설치 대상에 포함할 수 있다.

### 25-3. Wildcard

Wildcard는 특정 문자열의 패턴을 표현하기 위해 사용한다.

| Pattern | 의미 |
|---|---|
| *.py | .py로 끝나는 항목 |
| *.launch.py | .launch.py로 끝나는 항목 |
| *.yaml | .yaml로 끝나는 항목 |
| * | 이름과 확장자에 관계없이 해당 패턴에 일치하는 항목 |

`glob()`뿐 아니라 `.gitignore`와 파일 관리 명령어 등에서도 Wildcard가 사용된다.

### 25-4. 실제 setup.py의 data_files 구성

```python
from setuptools import find_packages, setup
from glob import glob

package_name = '8_custom_config'
```

```python
data_files=[
    ('share/ament_index/resource_index/packages',
        ['resource/' + package_name]),

    ('share/' + package_name,
        ['package.xml']),

    ('share/' + package_name + '/launch',
        glob('launch/*.launch.py')),

    ('share/' + package_name + '/config',
        glob('config/*.yaml')),

    ('share/' + package_name + '/models/turtlebot3_burger',
        glob('models/turtlebot3_burger/*')),
],
```

| glob Pattern | 설치 대상 |
|---|---|
| launch/*.launch.py | Launch 파일 4개 |
| config/*.yaml | Config 파일 3개 |
| models/turtlebot3_burger/* | 로봇 모델 파일 3개 |

빌드 이후 각 파일은 패키지의 설치 디렉토리에서 관리된다.

```
install/8_custom_config/share/8_custom_config/
├── launch/
├── config/
└── models/
    └── turtlebot3_burger/
```

Launch에서 `get_package_share_directory('8_custom_config')`를 사용하면 해당 설치 경로를 찾을 수 있다.

현재 패키지에는 별도로 실행할 Python Node가 없으므로 `console_scripts`는 비어 있다.

### 25-5. 직접 등록과 glob() 비교

| 구분 | 직접 파일명 등록 | glob() |
|---|---|---|
| 파일 추가 | setup.py 수정 필요 | 패턴에 일치하면 자동 포함 |
| 관리 편의성 | 파일이 많아지면 불편 | 비교적 편리 |
| 설치 대상 확인 | 명확함 | 패턴 결과 확인 필요 |
| 디버깅 | 누락된 파일 확인이 쉬움 | 의도하지 않은 파일 포함 가능 |

`glob()`을 사용하면 파일 관리가 편리하지만 개발 중인 파일이나 불필요한 파일도 패턴에 일치하면 설치 대상에 포함될 수 있다.

특히 `glob('models/turtlebot3_burger/*')`는 확장자를 제한하지 않기 때문에 해당 디렉토리에 존재하는 백업 파일도 함께 포함될 수 있다.

또한 일반적인 `*` 패턴은 하위 디렉토리의 내부 파일까지 재귀적으로 처리하지 않는다.

편의성뿐 아니라 실제로 어떤 파일이 설치되는지 확인하는 과정이 필요하다.

---

## 26. 시스템 설정 복구 및 Custom Config 실행

### 26-1. 시스템 파일 복구

실습을 위해 수정했던 시스템 파일은 백업한 원본을 이용하여 복구한다.

**SLAM Toolbox 설정**

```bash
cd /opt/ros/jazzy/share/slam_toolbox/config

sudo cp mapper_params_online_async.yaml.backup mapper_params_online_async.yaml
```

**TurtleBot3 모델**

```bash
cd /opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger

sudo cp model.sdf.backup model.sdf
```

**Bridge 설정**

```bash
cd /opt/ros/jazzy/share/turtlebot3_gazebo/params

sudo cp turtlebot3_burger_bridge.yaml.backup turtlebot3_burger_bridge.yaml
```

복구할 때에는 실제 생성한 백업 파일명과 원본 내용을 확인한 뒤 적용한다.

이후 SLAM Parameter와 로봇 모델을 변경할 때에는 자체 패키지 내부의 파일을 수정하도록 구성하였다.

### 26-2. 패키지 빌드

```bash
cd ~/robot_navigation/colcon_ws
```

```bash
colcon build --packages-select 3_lidar 6_gazebo 8_custom_config
```

```bash
source install/setup.bash
```

`8_custom_config`는 `6_gazebo`의 World 파일을 참조하고 `3_lidar`의 주행 Node를 실행하므로 두 패키지도 함께 사용할 수 있는 상태여야 한다.

### 26-3. Custom SLAM 실행

```bash
ros2 launch 8_custom_config custom_slam.launch.py
```

실행하고자 하는 시스템은 다음과 같다.

```
Custom World
     +
Custom TurtleBot3 Model
     +
Custom SLAM Parameter
     +
Obstacle Avoidance
     +
RViz2
```

### 26-4. 패키지 설치 경로 확인

```bash
ros2 pkg prefix --share 8_custom_config
```

```bash
ls install/8_custom_config/share/8_custom_config/
```

설정 파일이 소스 디렉토리에 존재하는 것뿐 아니라 설치 디렉토리에도 정상적으로 포함되었는지 확인한다.

### 26-5. 실행 상태 확인

```bash
ros2 node list
ros2 topic list
```

```bash
ros2 topic info /scan -v
ros2 topic info /odom -v
ros2 topic info /cmd_vel -v
ros2 topic info /map -v
```

TF Tree를 확인하는 명령어:

```bash
ros2 run tf2_tools view_frames
```

파일을 수정한 이후 변경 내용이 반영되지 않는다면 다음 항목을 확인한다.

- Launch에서 참조하는 패키지 이름과 파일명
- Config 및 Model 파일의 실제 저장 위치
- setup.py의 data_files 등록 여부
- glob() 패턴과 실제 설치 파일
- colcon build 및 source 실행 여부
- Publisher와 Subscriber의 Message Type 및 QoS
- TF Tree의 연결 관계

---

## 27. 실제 구현의 한계 및 개선 사항

### 27-1. Bridge 설정의 참조 경로

현재 `spawn_my_burger.launch.py`에서는 Bridge 설정을 기존 `turtlebot3_gazebo` 패키지에서 가져온다.

```python
bridge_params = os.path.join(
    get_package_share_directory('turtlebot3_gazebo'),
    'params',
    model_folder+'_bridge.yaml'
)
```

자체 패키지의 Bridge 설정까지 사용하려는 경우 다음과 같이 변경할 수 있다.

```python
bridge_params = os.path.join(
    get_package_share_directory('8_custom_config'),
    'config',
    model_folder+'_bridge.yaml'
)
```

현재 구현에서는 SDF 모델과 SLAM Parameter의 자체 관리가 이루어졌으며 Bridge의 자체 설정 연결은 추가 개선 사항으로 남아 있다.

### 27-2. 주행 Node의 Executable 이름

현재 SLAM 관련 Launch 파일에서는 다음 명령어를 사용하고 있다.

```bash
ros2 run 3_lidar simple_escape.py
```

하지만 [3_lidar/setup.py](../20261128/3_lidar/setup.py)에 등록된 Entry Point는 다음과 같다.

```python
'simple_escape = 3_lidar.simple_escape:main'
```

`ros2 run`에서는 Python 파일명이 아니라 Entry Point에 등록된 Executable 이름을 사용해야 한다.

따라서 현재 저장소의 `setup.py`를 기준으로 실행 명령어는 다음과 같이 구성하는 것이 맞다.

```bash
ros2 run 3_lidar simple_escape
```

확인이 필요한 파일:

- `5_slam/launch/my_slam.launch.py`
- `7_sensor_fusion/launch/sensor_fusion_slam.launch.py`
- `8_custom_config/launch/custom_slam.launch.py`

### 27-3. Launch 파일의 Entry Point

`5_slam/setup.py`에는 다음 Entry Point가 등록되어 있다.

```python
'my_slam.launch = launch.my_slam.launch:main'
```

`my_slam.launch.py`는 `main()`이 아닌 `generate_launch_description()`을 사용하는 Launch 파일이다.

이미 `data_files`에 등록되어 있으므로 해당 Entry Point는 제거할 수 있다.

일반 Python Node와 Launch 파일의 등록 및 실행 방식을 구분하여 관리해야 한다.

### 27-4. 패키지 의존성

현재 `8_custom_config`는 자체 패키지의 파일뿐 아니라 여러 외부 패키지의 기능을 사용한다.

```
8_custom_config
├── 6_gazebo
├── 3_lidar
├── turtlebot3_gazebo
├── ros_gz_sim
├── ros_gz_bridge
├── slam_toolbox
└── rviz2
```

현재 `package.xml`에는 실제 Launch에서 사용하는 일부 외부 패키지의 의존성이 명시되어 있지 않다.

기존 개발 환경에 해당 패키지가 모두 설치되어 있다면 실행할 수 있지만 다른 환경에서도 재현할 수 있도록 필요한 실행 의존성을 추가로 관리할 필요가 있다.

또한 RViz2 설정과 주행 Node 실행 명령어가 개인 홈 디렉토리의 경로를 참조하고 있으므로 다른 컴퓨터에서는 해당 경로를 확인해야 한다.

---

## 28. 실습 파일 및 원본 경로 정리

### SLAM Toolbox

```
/opt/ros/jazzy/share/slam_toolbox/
├── launch/
│   └── online_async_launch.py
└── config/
    └── mapper_params_online_async.yaml
```

| 원본 파일 | 수정 및 활용 내용 |
|---|---|
| online_async_launch.py | 자체 SLAM Parameter를 참조하도록 수정 |
| mapper_params_online_async.yaml | 지도 해상도 및 Scan 처리 기준 변경 |

### TurtleBot3 Gazebo

```
/opt/ros/jazzy/share/turtlebot3_gazebo/
├── launch/
│   ├── turtlebot3_world.launch.py
│   └── spawn_turtlebot3.launch.py
├── params/
│   └── turtlebot3_burger_bridge.yaml
└── models/
    └── turtlebot3_burger/
        ├── model-1_4.sdf
        ├── model.config
        └── model.sdf
```

| 원본 파일 | 수정 및 활용 내용 |
|---|---|
| turtlebot3_world.launch.py | Custom World 및 자체 Spawn Launch 연결 |
| spawn_turtlebot3.launch.py | 자체 TurtleBot3 모델을 참조하도록 변경 |
| turtlebot3_burger_bridge.yaml | Gazebo와 ROS 2의 통신 설정 분석 및 복사 |
| model.sdf | LiDAR Noise, 센서 및 구동 설정 실습 |

### Robot Localization

```
/opt/ros/jazzy/share/robot_localization/
└── params/
    └── ekf.yaml
```

| 원본 파일 | 수정 및 활용 내용 |
|---|---|
| ekf.yaml | Wheel Odometry 및 IMU 기반 Sensor Fusion 설정 시도 |

Sensor Fusion은 이번 실습에서 중단하였으므로 최종 SLAM 실행 구성에는 포함하지 않았다.

## 29. 실습 패키지 정리

| Package | 주요 내용 |
|---|---|
| [5_slam](./5_slam/) | Random Motion, SLAM 실행 자동화, 센서 Noise 실습 |
| [6_gazebo](./6_gazebo/) | Custom World 구성 및 Gazebo Launch 수정 |
| [7_sensor_fusion](./7_sensor_fusion/) | EKF 기반 Sensor Fusion 적용 시도 |
| [8_custom_config](./8_custom_config/) | 자체 Launch, Config, Model 파일 관리 |
| [map](./map/) | 작성한 지도 및 해상도 변경 결과 |

```
5_slam
 └── SLAM 실행 구조 구성
          │
6_gazebo  │
 └── Custom World 실행
          │
          ▼
8_custom_config
 ├── 기존 Launch 구조 활용
 ├── Custom World 연결
 ├── 자체 SLAM Parameter 적용
 └── 자체 TurtleBot3 모델 적용

7_sensor_fusion
 └── EKF 적용 시도 후 실습 중단
     최종 Custom SLAM 실행에서 제외
```

## 30. 학습 내용 정리

Occupancy Grid Map에서는 LiDAR 측정점을 단순히 누적하는 것이 아니라 각 공간의 점유 확률을 계산하여 장애물과 빈 공간을 구분한다.

SLAM에서는 Odometry를 통해 위치를 예측하고 Scan Matching과 Optimization을 이용하여 위치 오차를 보정하면서 지도를 작성한다.

대칭적인 환경, 불규칙한 회전 및 센서 Noise 등은 Scan Matching과 Localization의 성능에 영향을 줄 수 있다. 지도 해상도와 Scan 처리 기준 역시 센서 성능 및 연산량을 고려하여 설정해야 한다.

이번 실습에서는 기존 ROS 2 패키지를 사용하면서 Parameter의 변경이 로봇의 동작과 지도 작성에 어떤 영향을 주는지 확인하였다.

처음에는 시스템 파일을 직접 수정하였으나 이후에는 필요한 파일을 자체 패키지로 가져오고 참조 경로를 변경하여 관리하도록 구성하였다.

특히 Launch 파일을 수정할 때 어떤 패키지의 파일을 참조하는지, 해당 파일은 실제로 어떤 Node를 실행하고 어떤 설정을 불러오는지 확인하는 과정이 중요했다.

파일을 복사하거나 setup.py에 등록하는 것만으로는 설정이 적용되지 않으며 실제 Launch에서 해당 파일을 참조해야 한다.

ROS 2 개발에서는 알고리즘 구현뿐 아니라 패키지 간 의존 관계, Launch 실행 구조, 설정 파일 및 모델의 관리, 빌드와 설치 과정에 대한 이해도 필요하다는 것을 확인하였다.
