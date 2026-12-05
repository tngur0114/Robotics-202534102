# [4주차 - 12/05] Mapping, SLAM Optimization, Sensor Fusion 및 ROS2 패키지 커스터마이징

## 학습 내용

- Occupancy Grid Map과 Bayesian Estimation
- 지도 데이터 표현 방식과 PGM, YAML 파일
- SLAM Toolbox를 이용한 지도 작성 및 저장
- 지도 해상도에 따른 데이터 크기와 정밀도 변화
- SLAM의 Prediction, Update, Mapping Cycle
- Nav2와 AMCL을 이용한 Localization
- 대칭 구조, 고속 주행, 센서 Noise에 따른 SLAM 실패
- SLAM Front-end, Back-end, Factor Graph, Loop Closure
- Launch 파일을 이용한 SLAM 실행 환경 구성
- Gazebo Custom World 생성 및 실행
- EKF 기반 Sensor Fusion
- SLAM Toolbox의 위치 보정 주기 조절
- 외부 패키지의 설정 파일 분석 및 커스터마이징
- Custom Config 패키지의 파일 구조와 의존 관계
- setup.py의 data_files, glob() 및 Wildcard

## 1. SLAM 및 Localization 복습

SLAM은 로봇의 위치 추정(Localization)과 지도 작성(Mapping)을 함께 수행하는 기술이다.

지도를 작성하려면 로봇의 현재 위치를 알아야 하고, 로봇의 위치를 정확하게 추정하려면 주변 환경의 지도 정보가 필요하다.

Odometry만으로 위치를 추정하면 센서 Noise, Wheel Slip 등의 영향으로 오차가 누적되기 때문에 실제 센서 측정값과 지도를 비교하는 과정이 필요하다.

이전 강의에서는 Wheel Odometry, LiDAR Odometry, ICP, Particle Filter 및 AMCL을 통해 로봇의 위치를 추정하는 방법을 학습했다.

이번 강의에서는 위치 추정 이후 지도가 어떤 방식으로 작성되는지, SLAM의 오차를 어떻게 보정하는지, 실제 ROS 2 패키지에서 이러한 설정을 어떻게 관리하는지를 다룬다.

## 2. Occupancy Grid Map

### 2-1. Occupancy Grid Map의 개념

Occupancy Grid Map은 공간을 일정한 크기의 Cell로 나누고 각 Cell의 점유 여부를 나타내는 지도이다.

각 Cell은 주변 환경에서 특정 영역을 의미하며, 장애물이 존재할 확률을 가진다.

| 구분 | 의미 | 시각화 |
|---|---|---|
| Free | 장애물이 없는 공간 | 흰색 |
| Occupied | 장애물이 존재하는 공간 | 검은색 |
| Unknown | 점유 여부를 판단하지 못한 공간 | 회색 |

Unknown은 크게 두 가지 상황에서 발생할 수 있다.

- 아직 로봇이 관측하지 않은 공간
- 관측은 이루어졌지만 장애물 여부를 판단할 만큼 데이터가 충분하지 않은 공간

지도는 내부적으로 가로와 세로 크기를 가진 Grid 데이터로 표현되며, 각 Cell의 값을 색상으로 변환하면 일반적인 2D 지도 이미지가 된다.

### 2-2. LiDAR Point 누적과 Occupancy Grid Map

이전 실습에서 구현한 LiDAR Mapper는 LaserScan 데이터를 TF를 통해 공통 좌표계로 변환하고, 측정된 점들을 누적하여 환경의 형태를 표현하였다.

하지만 해당 방식은 레이저가 감지한 위치에 점을 표시할 뿐, 공간의 점유 확률을 계산하지 않는다.

| 구분 | LiDAR Point 누적 | Occupancy Grid Map |
|---|---|---|
| 데이터 | LiDAR 측정점 | 각 Cell의 점유 정보 |
| 장애물 판단 | 측정된 위치에 점 표시 | 반복 관측을 통한 확률 계산 |
| 빈 공간 표현 | 별도로 판단하지 않음 | Free Space로 표현 |
| 미관측 영역 | 별도로 판단하지 않음 | Unknown으로 표현 |
| 활용 | 센서 데이터 시각화 | SLAM 및 Navigation |

실제 센서에는 측정 오차가 존재하기 때문에 한 번의 LiDAR 측정만으로 해당 위치가 장애물이라고 확정하지 않는다.

반복적으로 관측한 정보를 이용하여 각 Cell이 장애물일 확률을 갱신한다.

## 3. Bayesian Estimation을 이용한 Mapping

### 3-1. Bayes' Theorem

Bayes 정리는 기존에 알고 있던 확률과 새로운 관측 정보를 이용하여 확률을 갱신하는 데 사용된다.

**P(A｜B) = P(B｜A) × P(A) / P(B)**

- P(A): 사전확률(Prior)
- P(B｜A): 가능도(Likelihood)
- P(B): 관측값이 발생할 확률
- P(A｜B): 사후확률(Posterior)

새로운 관측값을 얻었을 때 기존에 추정했던 확률을 수정할 수 있다는 점이 중요하다.

### 3-2. Occupancy Probability

Mapping에서 구하고자 하는 값은 특정 Cell이 장애물일 확률이다.

**P(cᵢ = occupied｜z₁:ₜ, x₁:ₜ)**

- cᵢ: i번째 Cell
- z₁:ₜ: 최초부터 현재까지의 센서 관측값
- x₁:ₜ: 최초부터 현재까지의 로봇 위치

아직 센서 관측이 이루어지지 않은 초기 상태에서는 해당 Cell이 장애물인지 빈 공간인지 알 수 없으므로 점유 확률을 0.5로 설정한다.

**P(occupied) = 0.5**

**P(free) = 0.5**

이후 새로운 LiDAR 데이터가 수신될 때마다 기존 확률을 갱신한다.

### 3-3. 점유 확률 계산

특정 Cell에서 LiDAR 반사가 감지되었다고 가정한다.

강의에서 사용한 센서 모델의 예시는 다음과 같다.

| 항목 | 확률 |
|---|---:|
| 장애물이 존재할 때 반사가 감지될 확률 | 0.8 |
| 빈 공간에서 잘못된 반사가 감지될 확률 | 0.02 |
| 초기 장애물 확률 | 0.5 |

Bayes 정리를 적용하면 다음과 같다.

**P(occupied｜hit) = P(hit｜occupied) × P(occupied) / P(hit)**

전체 관측 확률은 장애물이 존재하는 경우와 존재하지 않는 경우로 나눌 수 있다.

**P(hit) = P(hit｜occupied) × P(occupied) + P(hit｜free) × P(free)**

첫 번째 관측에서의 점유 확률은 다음과 같다.

**P₁ = (0.8 × 0.5) / (0.8 × 0.5 + 0.02 × 0.5) ≈ 0.9756**

두 번째 관측에서는 이전에 계산한 확률을 다시 사전확률로 사용한다.

**P₂ = (0.8 × 0.9756) / (0.8 × 0.9756 + 0.02 × 0.0244) ≈ 0.9994**

| 관측 횟수 | 장애물 확률 |
|---|---:|
| 초기 상태 | 0.5000 |
| 첫 번째 관측 | 0.9756 |
| 두 번째 관측 | 0.9994 |

동일한 위치에서 장애물이 반복적으로 관측되면 해당 Cell의 점유 확률은 점차 1에 가까워진다.

반대로 빈 공간을 나타내는 관측이 반복되면 점유 확률은 0에 가까워질 수 있다.

## 4. 지도 데이터 표현 방식

### 4-1. 확률값 저장

각 Cell의 점유 확률을 실수 형태로 저장하는 방식이다.

```text
0.0012    0.5000    0.9760
0.0043    0.8321    0.9999
```

계산된 확률을 직접 확인할 수 있으므로 세부적인 디버깅에 유용하다.

하지만 많은 Cell의 확률을 실수로 관리해야 하며, 반복적인 확률 연산에서는 매우 작은 값을 다루는 과정에서 수치적인 문제가 발생할 수 있다.

### 4-2. Log Space

확률을 로그 공간에서 표현하면 곱셈 연산을 덧셈으로 바꿀 수 있어 매우 작은 확률을 반복적으로 계산할 때 발생하는 Underflow 문제를 완화할 수 있다.

Occupancy Grid에서는 점유 확률과 비점유 확률의 비율을 로그로 표현하는 Log Odds 방식도 사용된다.

**L(p) = log(p / (1 - p))**

| 점유 확률 | Log Odds |
|---|---|
| p = 0.5 | 0 |
| p가 1에 가까움 | 양의 큰 값 |
| p가 0에 가까움 | 음의 큰 값 |

확률값을 내부적으로 계산하는 방법과 최종적으로 지도에 표시하는 방법은 구분해야 한다.

### 4-3. Integer 표현

0부터 1 사이의 확률에 100을 곱하여 정수로 표현할 수 있다.

**Occupancy Value ≈ Probability × 100**

예를 들어 점유 확률이 0.976이라면 약 97 또는 98의 정수값으로 표현할 수 있다.

실수 형태보다 데이터를 가볍게 관리할 수 있지만 확률의 정밀도는 감소한다.

### 4-4. Trinary 방식

이번 실습에서는 지도 데이터를 Free, Occupied, Unknown의 세 가지 상태로 분류하는 Trinary 방식을 사용하였다.

두 개의 Threshold를 설정하여 Cell의 점유 확률을 분류한다.

```text
0.0                                         1.0
 │                                           │
 ├──── Free ────┼──── Unknown ────┼─ Occupied ─┤
                │                 │
         free_thresh       occupied_thresh
```

| 조건 | 분류 | 저장 값 |
|---|---|---:|
| 점유 확률이 free_thresh보다 낮음 | Free | 0 |
| 두 Threshold 사이에 존재 | Unknown | -1 |
| 점유 확률이 occupied_thresh보다 높음 | Occupied | 100 |

Trinary 방식은 확률값의 작은 변화에 따라 지도 분류가 계속 변경되는 것을 줄일 수 있다.

예를 들어 점유 확률이 0.86에서 0.87로 변경되더라도 두 값이 Occupied Threshold보다 높다면 동일한 장애물로 표현된다.

또한 -1, 0, 100은 모두 int8 범위에 포함되므로 데이터를 효율적으로 표현할 수 있다.

자율주행에서 중요한 것은 각 Cell의 소수점 단위 확률 자체보다 해당 공간을 이동할 수 있는지, 장애물이 존재하는지에 대한 판단이다.

## 5. 지도 파일 구조

ROS 2에서 작성한 2D Occupancy Grid Map은 일반적으로 PGM 파일과 YAML 파일을 함께 사용하여 저장한다.

```text
map/
├── world_map.pgm
└── world_map.yaml
```

### 5-1. PGM(Portable Graymap)

PGM은 흑백 이미지를 저장하는 파일 형식이다.

Occupancy Grid Map의 Free, Occupied, Unknown 상태를 색상으로 표현한 실제 지도 이미지에 해당한다.

- Free: 흰색
- Occupied: 검은색
- Unknown: 회색

PGM 파일만으로는 이미지의 한 Pixel이 현실에서 어느 정도의 거리를 의미하는지 알 수 없다.

따라서 이미지의 해상도와 좌표 관계를 설명하는 YAML 파일이 함께 필요하다.

### 5-2. YAML 파일

YAML 파일은 지도 이미지를 어떻게 해석해야 하는지 정의하는 설정 파일이다.

실습에서 확인한 지도 설정을 기준으로 표현하면 다음과 같다.

```yaml
image: world_map.pgm
mode: trinary
resolution: 0.05
origin: [0.0, 0.0, 0.0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
```

origin 값은 설명을 위한 예시이며 실제 값은 지도 작성 결과에 따라 달라진다.

| Parameter | 역할 |
|---|---|
| `image` | 사용할 지도 이미지 파일 |
| `mode` | 지도 데이터 해석 방식 |
| `resolution` | 한 Pixel에 대응하는 실제 거리(m/pixel) |
| `origin` | map Frame 기준 지도의 위치 및 방향 |
| `negate` | 이미지 색상 해석의 반전 여부 |
| `occupied_thresh` | 장애물 판단 기준 |
| `free_thresh` | 빈 공간 판단 기준 |

### 5-3. Resolution

Resolution은 하나의 Cell이 실제 공간에서 어느 정도의 크기를 가지는지 나타낸다.

**resolution = 0.05m/pixel**

위 설정은 지도상의 한 Pixel이 실제 공간에서 5cm에 해당한다는 의미이다.

**실제 거리 = Pixel 개수 × Resolution**

예를 들어 지도상의 가로 길이가 200Pixel이고 Resolution이 0.05라면 실제 가로 길이는 10m이다.

### 5-4. Origin

Origin은 지도 이미지의 좌측 하단을 map Frame의 어느 위치에 배치할지 정의한다.

**origin = [x, y, yaw]**

- x: 지도 원점의 X축 위치
- y: 지도 원점의 Y축 위치
- yaw: 지도 좌표계의 회전 방향

```text
Map Frame

Y
↑
│          ┌─────────────────┐
│          │                 │
│          │   Map Image     │
│          │                 │
│          ●─────────────────┘
│       Map Origin
│
└──────────────────────────────→ X
```

Origin을 통해 PGM 이미지와 실제 ROS 2 좌표계 사이의 관계를 정의할 수 있다.

## 6. SLAM Toolbox를 이용한 지도 작성 및 저장

### 6-1. Gazebo 및 RViz2 실행

```bash
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

```bash
rviz2
```

RViz2에서 다음 Display를 설정한다.

| Display | 설정 |
|---|---|
| Fixed Frame | `map` |
| RobotModel | `/robot_description` |
| LaserScan | `/scan` |
| TF | 좌표계 관계 시각화 |
| Map | `/map` |

SLAM 실행 전에는 `map` Frame 및 `/map` Topic이 존재하지 않아 오류가 표시될 수 있다.

SLAM Toolbox가 실행되면 해당 좌표계와 Topic이 생성된다.

### 6-2. RViz2 설정 저장

매번 RobotModel, LaserScan, TF, Map 등을 추가하는 불편함을 줄이기 위해 RViz2 설정을 저장한다.

```text
File → Save Config As
```

저장 위치 예시:

```text
~/.rviz2/slam.rviz
```

이후 다음 명령어를 사용하면 저장된 설정으로 RViz2를 실행할 수 있다.

```bash
rviz2 -d ~/.rviz2/slam.rviz
```

이 설정 파일은 이후 여러 프로그램을 한 번에 실행하는 Launch 파일에서도 사용된다.

### 6-3. SLAM 실행

```bash
ros2 launch slam_toolbox online_async_launch.py
```

기존에 작성한 장애물 회피 및 코너 탈출 알고리즘을 실행하여 로봇이 이동하면서 지도를 작성하도록 한다.

관측되지 않은 영역이 남아 있다면 Teleoperation을 통해 직접 이동할 수도 있다.

```bash
ros2 run turtlebot3_teleop teleop_keyboard
```

### 6-4. 지도 저장

Workspace 내부에 지도 관리용 디렉토리를 생성한다.

```bash
cd ~/robot_navigation/colcon_ws
mkdir -p map
```

작성된 지도는 `nav2_map_server` 패키지의 `map_saver_cli`를 이용하여 저장한다.

```bash
ros2 run nav2_map_server map_saver_cli -f ~/robot_navigation/colcon_ws/map/world_map
```

`-f` 뒤에는 저장할 디렉토리뿐 아니라 지도 파일 이름까지 지정한다.

실행 후 다음 두 파일이 생성되는지 확인한다.

```text
map/
├── world_map.pgm
└── world_map.yaml
```

## 7. SLAM Toolbox의 지도 해상도 변경

### 7-1. 원본 설정 파일 위치

SLAM Toolbox의 설정 파일은 ROS 2 Jazzy 설치 경로에 존재한다.

```text
/opt/ros/jazzy/share/slam_toolbox/config/mapper_params_online_async.yaml
```

해당 파일에는 다음과 같은 SLAM 관련 설정이 포함되어 있다.

- map, odom, base Frame 설정
- LaserScan Topic
- 지도 해상도
- LiDAR 측정 범위
- Scan Matching 관련 설정
- Loop Closure 관련 설정

파일을 수정하기 전에 원본을 백업한다.

```bash
cd /opt/ros/jazzy/share/slam_toolbox/config

sudo cp mapper_params_online_async.yaml mapper_params_online_async.yaml.backup

sudo nano mapper_params_online_async.yaml
```

### 7-2. Resolution 변경 실습

기본 Resolution은 0.05이며, 실습에서는 이를 0.1과 0.01로 변경하였다.

```yaml
resolution: 0.1
```

```yaml
resolution: 0.01
```

| Resolution | Cell 크기 | 동일 면적 기준 Cell 수 |
|---|---|---:|
| 0.10 | 10cm | 기본 대비 0.25배 |
| 0.05 | 5cm | 기본값 |
| 0.01 | 1cm | 기본 대비 25배 |

동일한 10m × 10m 공간을 표현한다고 가정하면 다음과 같다.

| Resolution | 지도 크기 | 전체 Cell 개수 |
|---|---|---:|
| 0.10 | 100 × 100 | 10,000 |
| 0.05 | 200 × 200 | 40,000 |
| 0.01 | 1,000 × 1,000 | 1,000,000 |

Resolution이 작아질수록 지도를 더욱 세밀하게 표현할 수 있지만 관리해야 하는 Cell 수가 크게 증가한다.

지도 해상도를 높인다고 해서 센서 자체의 측정 정확도까지 높아지는 것은 아니다.

실습에서는 일반적인 실내 주행에 적합한 0.05로 다시 복구하였다.

```yaml
resolution: 0.05
```

## 8. SLAM Cycle

### 8-1. Prediction과 Update

Odometry를 통해 로봇이 얼마나 이동했는지 계산할 수 있지만, 이 값을 계속 누적하면 위치 추정의 불확실성이 증가한다.

```text
Initial Pose
     ↓
Odometry Prediction
     ↓
Uncertainty 증가
     ↓
Scan-to-Map Matching
     ↓
Pose Update
     ↓
Uncertainty 감소
```

Prediction에서는 Encoder, IMU 또는 LiDAR Odometry 등을 이용하여 현재 Pose를 예측한다.

Update에서는 실제 센서 관측값과 지도 정보를 비교하여 예측된 위치를 보정한다.

### 8-2. Uncertainty

로봇의 위치 및 방향을 정확하게 알지 못하는 정도를 Uncertainty라고 한다.

Prediction만 반복하면 이동 과정에서 발생하는 오차가 누적되어 불확실성이 커질 수 있다.

```text
Initial Pose       Prediction 1       Prediction 2

    (●)              (  ●  )           (     ●     )

 불확실성 작음                         불확실성 증가
```

위치뿐 아니라 로봇이 바라보는 방향에 대한 불확실성도 증가할 수 있다.

### 8-3. Prediction과 Optimization의 실행 주기

Prediction과 Optimization을 반드시 동일한 주기로 수행할 필요는 없다.

| 구분 | 특징 | 강의에서 설명한 주기 예시 |
|---|---|---|
| Prediction | Odometry 기반 위치 예측 | 약 30Hz 이상도 가능 |
| Optimization | 센서와 지도 정합 및 위치 보정 | 약 1~10Hz |

Scan Matching 및 Optimization은 단순한 Odometry 계산보다 많은 연산을 필요로 한다.

따라서 로봇의 위치는 빠른 주기로 예측하고, 지도와의 비교를 통한 보정은 상대적으로 낮은 주기로 수행할 수 있다.

RViz2에서 로봇이 이동하는 도중 위치가 순간적으로 수정되는 모습은 이러한 보정 과정과 관련된다.

### 8-4. Localization과 Mapping의 수행 순서

SLAM의 기본 Cycle을 이해하기 위한 개념적인 순서는 다음과 같다.

```text
Previous Pose & Map
         ↓
Odometry Prediction
         ↓
Predicted Pose
         ↓
Scan-to-Map Matching
         ↓
Pose Update / Optimization
         ↓
Corrected Pose
         ↓
Mapping
         ↓
Updated Map
         ↓
Next Cycle
```

위치 보정 이전에 현재 센서 데이터를 지도에 반영하면 잘못된 위치를 기준으로 지도까지 작성될 수 있다.

이후 잘못 작성된 지도를 이용하여 위치를 보정하려고 하면 같은 오차가 반복적으로 반영될 수 있다.

따라서 기존 지도와 관측값을 이용하여 위치를 보정한 뒤, 보정된 위치를 기준으로 새로운 관측 정보를 지도에 반영하는 흐름이 중요하다.

실제 SLAM 구현에서는 위치와 지도를 공동으로 최적화하거나 이전 Pose까지 다시 보정하기도 한다.

## 9. Nav2 및 AMCL 실습

### 9-1. SLAM과 AMCL

SLAM을 이용하여 주변 환경의 지도를 작성한 이후에는 저장된 지도를 이용하여 로봇의 위치를 추정할 수 있다.

| 구분 | SLAM | AMCL |
|---|---|---|
| 지도 작성 | O | X |
| 위치 추정 | O | O |
| 지도 | 작성 및 갱신 | 기존 지도 사용 |
| 주요 목적 | 미지 환경의 지도 작성 | 알려진 환경에서 위치 추정 |

AMCL은 이전 강의에서 학습한 Particle Filter를 이용한 Localization 방식이다.

### 9-2. Nav2 Bringup

Bringup은 시스템을 실행하고 필요한 초기 설정 및 구성 요소를 준비하여 사용 가능한 상태로 만드는 과정을 의미한다.

Gazebo를 실행한 뒤 저장된 지도를 이용하여 Nav2를 실행한다.

```bash
ros2 launch nav2_bringup bringup_launch.py \
    map:=$HOME/robot_navigation/colcon_ws/map/world_map.yaml \
    use_sim_time:=true
```

- `map`: 저장된 지도 YAML 파일의 경로
- `use_sim_time`: Gazebo의 시뮬레이션 시간 사용 여부

지도 파일을 지정할 때 PGM 이미지가 아닌 YAML 파일을 지정해야 한다.

### 9-3. QoS Durability 문제

Nav2를 먼저 실행하고 이후 RViz2를 실행하면 `/map` Topic이 존재함에도 지도가 표시되지 않는 문제가 발생할 수 있다.

```bash
ros2 topic list
ros2 topic info /map -v
```

Map Server가 먼저 지도를 발행한 뒤 RViz2가 뒤늦게 구독을 시작하는 경우, RViz2의 Durability 설정에 따라 기존 데이터를 받지 못할 수 있다.

| Durability | 특징 |
|---|---|
| Volatile | 구독 이전에 발행된 데이터는 기본적으로 전달받지 않음 |
| Transient Local | Publisher가 보존한 기존 데이터를 늦게 연결된 Subscriber에도 전달 가능 |

RViz2의 Map Display에서 Durability Policy를 변경한다.

```text
Map
 └── Topic
      └── Durability Policy
           └── Transient Local
```

Map Server의 Durability 설정을 확인하고 RViz2도 이에 맞춰주면 늦게 실행한 경우에도 저장된 지도 데이터를 받아올 수 있다.

Topic과 Message Type이 일치한다고 해서 반드시 데이터가 정상적으로 전달되는 것은 아니며 QoS도 함께 확인해야 한다.

### 9-4. Initial Pose 설정

AMCL을 이용한 실습에서는 로봇의 초기 위치 및 방향을 설정해야 한다.

초기 위치가 설정되지 않은 경우 AMCL이 Pose 설정을 요청하고, RViz2에서 map Frame과 관련된 Transform 오류가 발생할 수 있다.

```text
RViz2 → 2D Pose Estimate
```

또는 키보드의 P를 이용하여 초기 위치를 설정할 수 있다.

화살표의 시작점은 로봇의 초기 위치, 화살표의 방향은 로봇의 초기 Orientation에 해당한다.

초기 위치뿐 아니라 방향도 실제 Gazebo 환경과 최대한 일치하도록 설정해야 한다.

### 9-5. Particle Cloud 시각화

RViz2에 다음 Display를 추가한다.

| Display | Topic |
|---|---|
| ParticleCloud | `/particle_cloud` |
| PoseWithCovariance | `/amcl_pose` |

ParticleCloud가 표시되지 않는 경우 Reliability Policy를 Best Effort로 변경하고 실제 Publisher의 QoS와 비교한다.

Particle은 단순히 위치만 나타내는 점이 아니라 위치와 방향을 포함하는 Pose 가설이기 때문에 화살표 형태로 시각화된다.

로봇이 이동하면서 센서 데이터를 얻으면 Particle의 분포가 변화하고, 위치를 구분할 수 있는 관측이 충분한 경우 특정 Pose 주변으로 수렴한다.

## 10. SLAM 및 Localization 실패 원인

### 10-1. 대칭적인 환경

서로 다른 위치에서도 유사한 LiDAR Scan이 측정되는 환경에서는 로봇이 자신의 위치를 정확하게 구분하기 어렵다.

```text
┌─────────┐           ┌─────────┐
│         │           │         │
│ Robot A │           │ Pose B  │
│         │           │         │
└─────────┘           └─────────┘

 실제 위치              잘못된 위치 가설
```

Particle Filter는 여러 위치 가설을 유지할 수 있지만 대칭성이 높은 환경에서는 잘못된 위치 가설에 수렴할 수 있다.

실습에서는 TurtleBot3 World에서 초기 위치를 실제 위치와 반대되는 영역으로 설정하여 Localization 실패가 발생하는 경우를 확인하였다.

대칭성이 비교적 낮은 DQN Stage 4 환경에서는 로봇이 이동하며 새로운 정보를 얻은 뒤 올바른 위치로 보정되는 경우도 확인하였다.

```bash
ros2 launch turtlebot3_gazebo turtlebot3_dqn_stage4.launch.py
```

대칭 구조에 대한 대응 방법은 다음과 같다.

- 정확한 초기 Pose 설정
- 서로 구분할 수 있는 Landmark 활용
- 다양한 위치에서 환경 관측
- 대칭성이 낮은 주행 환경 구성

### 10-2. 고속 주행 및 회전

로봇이 너무 빠르게 이동하거나 회전하면 위치 예측 과정에서 발생하는 오차를 보정하기 어려워질 수 있다.

두 Scan 사이의 위치 변화가 커지면서 Scan Matching에 필요한 환경 정보의 중첩 영역도 감소할 수 있다.

실습에서는 강사님이 제공한 `random_motion.py`를 사용하여 로봇의 이동 및 회전 속도를 불규칙하게 변경하였다.

```text
Random Linear / Angular Velocity
                 ↓
빠른 이동 및 회전
                 ↓
Scan Matching 불안정
                 ↓
Localization Error
                 ↓
Map Distortion
```

고속으로 주행하는 것 자체가 항상 좋은 성능을 의미하지 않으며, 센서의 측정 주기와 SLAM의 처리 성능을 고려하여 적절한 속도를 설정해야 한다.

## 11. 5_slam 패키지와 LiDAR Noise 실습

### 11-1. 패키지 구성

5번 SLAM 패키지에서는 Random Motion 실습과 SLAM 실행을 위한 Launch 파일을 관리한다.

```text
5_slam/
├── 5_slam/
│   ├── __init__.py
│   └── random_motion.py
├── launch/
│   └── my_slam.launch.py
├── package.xml
├── setup.cfg
└── setup.py
```

`random_motion.py`는 로봇의 속도 명령을 불규칙하게 발생시켜 고속 주행과 회전이 SLAM에 미치는 영향을 확인하는 데 사용한다.

### 11-2. LiDAR Noise 설정 파일의 원본 경로

Gazebo에서 사용하는 로봇의 물리 모델과 센서 설정은 SDF 파일에 정의되어 있다.

```text
/opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf
```

이 파일에는 로봇의 구조, 물리적 특성, 센서 및 구동 시스템에 관한 설정이 포함되어 있다.

LiDAR Noise를 변경하기 위해 `model.sdf` 파일의 GPU LiDAR 센서 설정에서 `stddev` 항목을 수정하였다.

### 11-3. 원본 파일 백업

```bash
cd /opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger

sudo cp model.sdf model.sdf.backup
```

```bash
sudo nano model.sdf
```

시스템에 설치된 파일을 직접 수정하는 실습이므로 반드시 원본 파일을 백업해 두어야 한다.

### 11-4. Standard Deviation 변경

LiDAR 센서의 Noise 설정에서 표준편차를 변경하였다.

기존 설정:

```xml
<stddev>0.01</stddev>
```

변경 설정:

```xml
<stddev>0.3</stddev>
```

| 구분 | 기존 설정 | 변경 설정 |
|---|---:|---:|
| Standard Deviation | 0.01 | 0.3 |
| 센서 Noise | 비교적 작음 | 매우 크게 증가 |
| LaserScan | 비교적 안정적 | 측정점 분산 증가 |
| Mapping | 비교적 안정적 | 지도 왜곡 발생 가능 |

표준편차가 증가하면 실제 환경과 센서 측정값 사이의 오차가 커진다.

LiDAR Scan에 Noise가 많이 포함되면 Scan Matching의 정확도가 감소하고, 결과적으로 Localization과 Mapping 모두에 영향을 미친다.

Gazebo가 단순히 이상적인 센서값만 생성하는 것이 아니라 실제 센서에서 발생하는 Noise와 물리적 특성까지 모방할 수 있다는 점을 확인하였다.

### 11-5. 원본 파일 복구

실험이 끝난 이후 다음과 같이 백업 파일을 이용하여 원본 설정을 복구한다.

```bash
sudo cp model.sdf.backup model.sdf
```

## 12. my_slam.launch.py

### 12-1. Launch 파일을 구성한 이유

SLAM을 수행하려면 Gazebo, RViz2, SLAM Toolbox 및 주행 Node 등을 각각 실행해야 한다.

이를 하나의 Launch 파일에서 관리하도록 구성하였다.

```text
my_slam.launch.py
 ├── TurtleBot3 모델 설정
 ├── Gazebo World 실행
 ├── SLAM Toolbox 실행
 ├── RViz2 실행
 └── 장애물 회피 주행 Node 실행
```

### 12-2. 외부 Launch 파일의 원본 경로

Gazebo World 실행에 사용하는 파일:

```text
/opt/ros/jazzy/share/turtlebot3_gazebo/launch/turtlebot3_world.launch.py
```

SLAM Toolbox 실행에 사용하는 파일:

```text
/opt/ros/jazzy/share/slam_toolbox/launch/online_async_launch.py
```

RViz2 설정 파일:

```text
~/.rviz2/slam.rviz
```

RViz2 설정 파일명은 직접 저장한 파일명에 맞게 변경한다.

### 12-3. Launch 구성 요소

| 구성 요소 | 역할 |
|---|---|
| `SetEnvironmentVariable` | TurtleBot3 모델과 같은 환경 변수 설정 |
| `IncludeLaunchDescription` | 다른 Launch 파일을 현재 Launch에 포함 |
| `PythonLaunchDescriptionSource` | Python Launch 파일 지정 |
| `ExecuteProcess` | 터미널 명령어 실행 |
| `LaunchDescription` | 실행할 Action들을 반환 |

TurtleBot3 모델을 Launch 파일 내부에서 설정하면 다른 컴퓨터에서도 동일한 모델을 사용하도록 지정할 수 있다.

```python
SetEnvironmentVariable(
    name='TURTLEBOT3_MODEL',
    value='burger'
)
```

### 12-4. get_package_share_directory()

ROS 2에서 특정 패키지의 설치 위치를 찾기 위해 사용한다.

```python
from ament_index_python.packages import get_package_share_directory

gazebo_dir = get_package_share_directory(
    'turtlebot3_gazebo'
)
```

시스템에 설치된 TurtleBot3 Gazebo 패키지의 경우 실습 환경에서는 다음 경로를 얻을 수 있다.

```text
/opt/ros/jazzy/share/turtlebot3_gazebo
```

직접 개발하여 빌드한 패키지라면 Workspace의 install 디렉토리 아래에 있는 패키지 경로를 반환한다.

### 12-5. os.path.join()

여러 디렉토리 및 파일 이름을 하나의 경로로 연결하기 위해 사용한다.

```python
import os

world_launch = os.path.join(
    gazebo_dir,
    'launch',
    'turtlebot3_world.launch.py'
)
```

위 코드는 Gazebo 패키지의 설치 경로에 `launch/turtlebot3_world.launch.py`를 연결한다.

파일의 전체 경로를 직접 작성하지 않고 패키지 위치를 기준으로 필요한 파일을 찾을 수 있다는 장점이 있다.

### 12-6. IncludeLaunchDescription

기존 Launch 파일을 현재 Launch 파일에 포함할 수 있다.

```python
gazebo = IncludeLaunchDescription(
    PythonLaunchDescriptionSource(
        os.path.join(
            get_package_share_directory('turtlebot3_gazebo'),
            'launch',
            'turtlebot3_world.launch.py'
        )
    )
)
```

SLAM Toolbox도 동일한 방식으로 포함한다.

```python
slam = IncludeLaunchDescription(
    PythonLaunchDescriptionSource(
        os.path.join(
            get_package_share_directory('slam_toolbox'),
            'launch',
            'online_async_launch.py'
        )
    )
)
```

RViz2 및 주행 Node는 `ExecuteProcess`를 이용하여 실행하도록 구성하였다.

### 12-7. setup.py 등록

Launch 파일은 Python 파일이지만 `ros2 run`으로 실행하는 Node와는 다르다.

따라서 `entry_points`가 아니라 `data_files`에 등록해야 한다.

```python
(
    'share/' + package_name + '/launch',
    ['launch/my_slam.launch.py']
),
```

등록한 파일은 빌드 과정에서 해당 패키지의 설치 디렉토리로 복사된다.

```bash
cd ~/robot_navigation/colcon_ws

colcon build --packages-select 5_slam
source install/setup.bash

ros2 launch 5_slam my_slam.launch.py
```

## 13. SLAM Front-end와 Back-end

SLAM에서는 센서 측정값을 처리하여 로봇의 상태와 관측 관계를 추정하는 Front-end와, 추정된 정보를 최적화하는 Back-end가 존재한다.

```text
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

### 13-1. Front-end

Front-end에서는 LiDAR, Camera, Encoder 등의 센서 데이터를 처리하여 로봇의 움직임과 주변 환경의 관측 정보를 추정한다.

이전 강의에서 학습한 ICP와 같은 Scan Matching 알고리즘도 Front-end에 활용될 수 있다.

### 13-2. Back-end

Back-end에서는 Front-end를 통해 얻은 위치 및 관측 관계를 바탕으로 전체적인 오차를 줄이는 Optimization을 수행한다.

현재 위치만 수정하는 것이 아니라 이전에 추정한 로봇의 Pose 및 지도 정보도 함께 보정할 수 있다.

## 14. Factor Graph

Factor Graph는 SLAM 문제에서 추정해야 하는 상태와 상태 사이의 제약 관계를 그래프로 나타내는 방법이다.

- State: 로봇의 Pose 또는 Landmark의 위치
- Factor: 이동 및 센서 관측 등 상태 사이의 제약 관계

```text
       Landmark A             Landmark B
          ●                       ●
         / \                     / \
        /   \                   /   \
      P0 ─── P1 ─────── P2 ─── P3 ─── P4
```

위 그림은 Factor Graph의 상태 및 제약 관계를 단순화하여 나타낸 것이다.

| 구성 | 의미 |
|---|---|
| P0 ~ P4 | 시간에 따른 로봇의 Pose |
| Landmark | 환경 내에서 관측한 특징 |
| Motion Constraint | 로봇 Pose 사이의 상대 이동 관계 |
| Observation Constraint | 로봇과 Landmark 사이의 관측 관계 |

로봇이 이동하면서 새로운 Pose와 관측 관계가 추가되고, Back-end에서는 이러한 관계들이 최대한 일치하도록 상태를 최적화한다.

## 15. Loop Closure

로봇이 장시간 이동하면 Odometry와 Scan Matching에서 발생한 오차가 누적될 수 있다.

동일한 장소를 다시 방문하더라도 추정된 위치는 이전에 방문했던 위치와 정확히 일치하지 않을 수 있다.

```text
Before Loop Closure

P0 ─────────── P1
│               │
│               │
P4'             P2
         P3 ────┘

P4'는 실제로 P0와 동일한 위치
```

이전에 방문했던 장소를 다시 관측하고 동일한 장소라는 사실을 인식하면 두 Pose 사이에 새로운 제약 관계를 추가할 수 있다.

이 제약을 바탕으로 Back-end Optimization을 수행하여 전체 경로의 누적 오차를 보정한다.

```text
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

다만 대칭 구조에서는 서로 다른 장소를 동일한 장소로 판단할 가능성이 있으므로 Loop Closure 역시 환경의 구조와 관측 정확도에 영향을 받는다.

## 16. 6_gazebo 패키지와 Custom World

### 16-1. Custom World를 사용하는 이유

기존 TurtleBot3 World는 실습하기 편리하지만 대칭적인 구조가 존재하여 Localization이 실패할 수 있다.

강사님이 제공한 Custom World는 코너 및 장애물 배치를 서로 다르게 구성하여 상대적으로 대칭성이 낮도록 설계되었다.

실제 로봇 개발에서도 기본 제공 시뮬레이션 환경만 사용하는 것이 아니라 개발 목적에 맞는 환경을 구성해야 한다.

### 16-2. Custom World 파일

강사님이 제공한 `custom_world.world` 파일을 6번 Gazebo 패키지 내부의 World 디렉토리로 복사한다.

World 파일은 XML 기반의 형식으로 구성되며 다음과 같은 정보를 정의할 수 있다.

- 장애물 및 환경 모델
- 물체의 위치 및 방향
- 물체의 크기와 형태
- 재질 및 색상
- 충돌 및 물리적 특성

이번 실습에서는 World 파일을 직접 작성하지 않고 제공된 파일을 사용하였다.

Custom World에 대응하는 PGM 및 YAML 지도 파일도 함께 제공되었다.

### 16-3. 원본 Launch 파일 복사

Custom World를 실행하기 위해 기존 TurtleBot3 World Launch 파일을 가져온다.

**원본 경로**

```text
/opt/ros/jazzy/share/turtlebot3_gazebo/launch/turtlebot3_world.launch.py
```

**복사 후 관리 위치**

```text
~/robot_navigation/colcon_ws/src/6_gazebo/launch/my_world.launch.py
```

패키지 구조는 다음과 같다.

```text
6_gazebo/
├── launch/
│   └── my_world.launch.py
├── worlds/
│   └── custom_world.world
├── package.xml
├── setup.cfg
└── setup.py
```

World 디렉토리 이름은 실제 생성한 폴더명에 맞게 설정한다.

### 16-4. 원본 turtlebot3_world.launch.py의 역할

기존 Launch 파일은 단순히 Gazebo World 파일 하나만 실행하는 것이 아니다.

내부적으로 다음과 같은 작업이 연결되어 있다.

```text
turtlebot3_world.launch.py
 ├── World 파일 경로 설정
 ├── Gazebo Simulation 실행
 ├── Robot State Publisher 실행
 └── spawn_turtlebot3.launch.py
      ├── 로봇 모델 경로 설정
      ├── 초기 Pose 설정
      └── TurtleBot3 생성
```

World 파일은 로봇이 존재할 환경을 정의하고, Spawn Launch 파일은 해당 환경에 로봇을 생성하는 역할을 한다.

World만 변경한다고 해서 로봇 모델까지 변경되는 것은 아니다.

### 16-5. my_world.launch.py 수정

기존 Launch 파일은 `turtlebot3_gazebo` 패키지 내부의 World 파일을 참조한다.

기존 경로 구조:

```python
world = os.path.join(
    get_package_share_directory('turtlebot3_gazebo'),
    'worlds',
    'turtlebot3_world.world'
)
```

이를 현재 패키지에서 관리하는 Custom World를 참조하도록 변경한다.

```python
world = os.path.join(
    get_package_share_directory('6_gazebo'),
    'worlds',
    'custom_world.world'
)
```

수정한 부분은 World 파일을 찾는 경로이며, 나머지 Gazebo 실행과 로봇 생성 과정은 기존 Launch 파일의 구조를 유지한다.

### 16-6. setup.py 설정

Launch 파일과 World 파일을 모두 설치 대상으로 등록한다.

```python
data_files=[
    (
        'share/ament_index/resource_index/packages',
        ['resource/' + package_name]
    ),
    (
        'share/' + package_name,
        ['package.xml']
    ),
    (
        'share/' + package_name + '/launch',
        ['launch/my_world.launch.py']
    ),
    (
        'share/' + package_name + '/worlds',
        ['worlds/custom_world.world']
    ),
],
```

World 파일이 소스 디렉토리에 존재하더라도 `data_files`에 등록하지 않으면 설치 경로에서 해당 파일을 찾지 못할 수 있다.

이번 패키지는 별도의 Python 실행 Node 없이 Launch 파일과 World 파일을 관리할 수 있으므로 해당 파일을 `console_scripts`에 등록할 필요는 없다.

### 16-7. Custom World 실행

```bash
cd ~/robot_navigation/colcon_ws

colcon build --packages-select 6_gazebo
source install/setup.bash

ros2 launch 6_gazebo my_world.launch.py
```

기존 TurtleBot3 World가 아닌 Custom World가 실행되도록 설정한다.

## 17. Sensor Fusion

### 17-1. Sensor Fusion의 필요성

센서의 측정값은 Ground Truth가 아니며 각 센서에는 서로 다른 Noise와 오차가 존재한다.

| Sensor | 측정 정보 | 주요 한계 |
|---|---|---|
| Encoder | 바퀴 회전량 | Wheel Slip, 헛바퀴에 의한 오차 |
| LiDAR | 주변 환경까지의 거리 | 센서 Noise, 대칭 구조, 정합 오차 |
| IMU | 가속도 및 각속도 | Bias, Drift, 중력 성분 등의 영향 |

Sensor Fusion은 여러 센서의 측정값을 함께 이용하여 각 센서의 한계를 보완하고 로봇의 상태를 보다 정확하게 추정하는 과정이다.

### 17-2. 로봇이 벽에 충돌한 경우

로봇이 벽에 충돌한 상태에서도 바퀴가 계속 회전하면 Encoder는 로봇이 앞으로 이동하고 있다고 판단할 수 있다.

하지만 실제 로봇의 위치는 거의 변하지 않는다.

```text
Encoder
 └── 바퀴가 계속 회전함 → 이동했다고 추정

LiDAR
 └── 전방 장애물과의 거리가 거의 변하지 않음

IMU
 └── 충돌 및 급정거 순간의 가속도 변화 감지
```

각 센서의 측정 특성이 서로 다르기 때문에 여러 데이터를 함께 이용하여 상태 추정 오차를 줄일 수 있다.

## 18. 7_sensor_fusion 패키지와 EKF

### 18-1. EKF(Extended Kalman Filter)

EKF는 비선형 시스템에 Kalman Filter의 상태 추정 원리를 적용한 알고리즘이다.

이번 실습에서는 Encoder 기반 Odometry와 IMU를 결합하여 로봇의 상태를 추정하기 위해 `robot_localization` 패키지를 사용하였다.

```text
Wheel Odometry ──┐
                  ↓
                 EKF
                  ↑
IMU ──────────────┘
                  │
                  ↓
          Filtered Odometry
                  ↓
                SLAM
```

LiDAR는 EKF에 직접 입력하는 것이 아니라 이후 SLAM Toolbox의 Scan Matching에 사용되는 구조이다.

### 18-2. 패키지 구조

```text
7_sensor_fusion/
├── config/
│   └── ekf.yaml
├── launch/
│   └── sensor_fusion_slam.launch.py
├── package.xml
└── setup.py
```

### 18-3. ekf.yaml의 원본 경로

```text
/opt/ros/jazzy/share/robot_localization/params/ekf.yaml
```

`robot_localization` 패키지에서 제공하는 EKF 설정 파일을 현재 패키지의 `config` 디렉토리로 가져온다.

```bash
cd ~/robot_navigation/colcon_ws/src/7_sensor_fusion

mkdir -p launch config

cp /opt/ros/jazzy/share/robot_localization/params/ekf.yaml \
    config/ekf.yaml
```

기존 설정 파일을 참고하여 현재 로봇의 센서 구성에 맞게 필요한 항목을 수정한다.

### 18-4. EKF 설정의 주요 Parameter

| Parameter | 역할 |
|---|---|
| `frequency` | EKF 상태 추정 주기 |
| `sensor_timeout` | 센서 데이터가 수신되지 않는 상황을 판단하기 위한 시간 설정 |
| `two_d_mode` | 2D 평면 주행 모델 적용 |
| `map_frame` | 지도 기준 Frame 이름 |
| `odom_frame` | Odometry 기준 Frame 이름 |
| `base_link_frame` | 로봇 몸체 기준 Frame 이름 |
| `world_frame` | EKF의 기준 Frame 설정 |
| `publish_tf` | EKF의 TF 발행 여부 |
| `odom0` | 입력 Odometry Topic |
| `imu0` | 입력 IMU Topic |
| `odom0_config` | Odometry에서 사용할 상태 변수 |
| `imu0_config` | IMU에서 사용할 상태 변수 |
| `imu0_remove_gravitational_acceleration` | IMU 선가속도의 중력 성분 제거 여부 |
| `use_control` | 제어 명령을 상태 예측에 활용할지 여부 |

강의에서는 주기를 30Hz, Sensor Timeout을 0.1초로 설정하고 EKF에서 TF를 발행하도록 구성하였다.

### 18-5. 센서별 상태 변수 선택

`robot_localization`의 Sensor Config는 각 센서에서 사용할 상태 변수를 true와 false로 설정할 수 있다.

상태 변수의 구성은 다음과 같다.

```text
Position:
    x, y, z

Orientation:
    roll, pitch, yaw

Linear Velocity:
    vx, vy, vz

Angular Velocity:
    vroll, vpitch, vyaw

Linear Acceleration:
    ax, ay, az
```

2D 평면에서 이동하는 로봇이므로 모든 센서의 모든 상태 변수를 사용할 필요는 없다.

| Sensor | 이번 실습에서 활용하고자 한 정보 |
|---|---|
| Wheel Odometry | X, Y 위치 및 필요한 평면 선속도 |
| IMU | Z축 각속도 및 X축 선가속도 |

강의에서는 Wheel Odometry의 회전 관련 측정값과 IMU의 절대 Orientation을 사용하지 않고 필요한 속도 및 가속도 정보를 선택하는 방향으로 설정하였다.

절대 방향값을 사용하지 않는 이유는 이번 실습에서 Magnetometer 기반 절대 방위 추정을 사용하지 않기 때문이다.

실제 `odom0_config`, `imu0_config` 배열은 구현한 YAML 파일의 설정을 기준으로 확인해야 한다.

### 18-6. 중력 가속도 제거

IMU의 선가속도 데이터에는 센서 자세 및 중력 성분의 영향이 포함될 수 있다.

```yaml
imu0_remove_gravitational_acceleration: true
```

중력 성분을 제거하여 로봇의 움직임으로 인한 가속도를 추정하고자 하였다.

다만 중력 제거가 정확하게 수행되려면 센서의 자세 정보와 측정값의 특성이 적절하게 제공되어야 한다.

### 18-7. 제어 명령 비활성화

```yaml
use_control: false
```

로봇에게 전진 명령을 전달했다고 해서 실제로 로봇이 전진했다는 것이 보장되지는 않는다.

벽에 충돌한 상태에서도 전진 명령은 계속 발행될 수 있으므로 이번 실습에서는 제어 명령을 EKF 상태 예측에 직접 사용하지 않도록 설정하였다.

## 19. EKF 적용을 위한 Gazebo 설정 변경

EKF를 적용하면서 기존 Gazebo에서 발행하던 Odometry와 TF의 데이터 흐름을 함께 수정해야 한다.

### 19-1. model.sdf

**원본 경로**

```text
/opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf
```

**수정 목적**

Gazebo의 Differential Drive Plugin과 EKF가 동일한 좌표계 관계를 중복으로 방송하는 것을 방지하기 위해 수정하였다.

기존 Differential Drive Plugin의 TF 발행 관련 설정을 확인하고 EKF가 담당할 TF 발행 기능은 비활성화한다.

```text
Before

Gazebo ───────────→ Odometry TF
EKF ──────────────→ Odometry TF

동일한 TF 관계가 중복 발행될 가능성
```

```text
After

Gazebo
 └── Raw Odometry
          ↓
         EKF
          ├── Filtered Odometry
          └── Odometry TF
```

Gazebo의 원본 Odometry 데이터는 EKF의 입력으로 필요하므로 EKF 입력에 필요한 센서 데이터까지 제거해서는 안 된다.

### 19-2. turtlebot3_burger_bridge.yaml

**원본 경로**

```text
/opt/ros/jazzy/share/turtlebot3_gazebo/params/turtlebot3_burger_bridge.yaml
```

Bridge 설정 파일은 Gazebo와 ROS 2 사이에서 어떤 데이터를 전달할지 정의한다.

Gazebo와 ROS 2는 서로 다른 통신 및 Message 구조를 사용하므로 Bridge를 통해 데이터를 연결한다.

```text
Gazebo Sensor / Plugin
          ↓
Gazebo Transport
          ↓
ROS-Gazebo Bridge
          ↓
ROS 2 Topic
```

**수정 목적**

Gazebo에서 발생한 Odometry 관련 TF가 ROS 2로 중복 전달되는 것을 방지하기 위해 해당 Bridge 설정을 확인하고 불필요한 TF 전달 항목을 제거하거나 주석 처리한다.

### 19-3. Bridge 설정 파일 백업

```bash
cd /opt/ros/jazzy/share/turtlebot3_gazebo/params

sudo cp turtlebot3_burger_bridge.yaml \
    turtlebot3_burger_bridge.yaml.backup
```

설정 변경 이후 문제가 발생하면 백업 파일을 이용하여 원본을 복구한다.

## 20. sensor_fusion_slam.launch.py

### 20-1. 기존 my_slam.launch.py 활용

5번 SLAM 패키지에서 사용한 Launch 파일을 복사하여 EKF Node를 추가한다.

```text
sensor_fusion_slam.launch.py
 ├── TurtleBot3 모델 설정
 ├── Gazebo 실행
 ├── robot_localization EKF Node 실행
 │    └── config/ekf.yaml
 ├── SLAM Toolbox 실행
 ├── RViz2 실행
 └── 주행 Node 실행
```

### 20-2. EKF Node 추가

구현 원리를 나타낸 코드는 다음과 같다.

```python
from launch_ros.actions import Node

ekf_config = os.path.join(
    get_package_share_directory('7_sensor_fusion'),
    'config',
    'ekf.yaml'
)

ekf_node = Node(
    package='robot_localization',
    executable='ekf_node',
    name='ekf_filter_node',
    parameters=[ekf_config],
    output='screen'
)
```

`robot_localization`에서 제공하는 EKF Node를 사용하지만 Parameter는 직접 관리하는 `ekf.yaml` 파일에서 읽어오도록 구성한다.

SLAM에서 EKF의 추정 결과를 사용하도록 TF와 Odometry의 연결 관계도 일치시켜야 한다.

### 20-3. setup.py 등록

```python
(
    'share/' + package_name + '/launch',
    ['launch/sensor_fusion_slam.launch.py']
),
(
    'share/' + package_name + '/config',
    ['config/ekf.yaml']
),
```

Launch 파일뿐 아니라 해당 Launch 파일이 참조하는 YAML 파일도 설치 대상으로 포함해야 한다.

### 20-4. EKF 실습의 한계

IMU는 충돌 순간의 가속도 변화를 감지할 수 있지만, 로봇이 정지한 이후 가속도가 다시 0에 가까워지면 가속도만으로 정지 상태와 등속 운동을 구분하기 어렵다.

```text
전진
 ↓
벽 충돌
 ↓
IMU에서 급격한 가속도 변화 감지
 ↓
로봇 정지
 ↓
가속도가 다시 0에 가까워짐
```

이때 Encoder는 바퀴의 회전량을 기반으로 계속 이동했다고 추정할 수 있다.

따라서 IMU를 단순히 추가하는 것만으로 Wheel Slip이나 벽 충돌에 의한 위치 추정 오류를 완벽하게 해결할 수는 없다.

추가적인 개선 방법으로는 다음과 같은 방향을 고려할 수 있다.

- 충돌 순간의 가속도 변화 감지
- 충돌 전후 LiDAR Scan 비교
- 실제 이동 여부와 Encoder 추정 이동량 비교
- 정지 상태를 판단하는 별도의 조건 설정
- SLAM Toolbox의 Scan Matching 주기 조절

강의 중 EKF를 포함한 Launch 파일의 정상 동작을 충분히 검증하지 못하였다.

따라서 EKF 설정 및 연결 구조를 학습하는 데 의미를 두었으며, 이후 실습에서는 기존 Gazebo의 설정을 복구하고 일반 SLAM 방식으로 진행하였다.

## 21. SLAM Toolbox의 위치 보정 주기 개선

### 21-1. 수정 대상 파일

```text
/opt/ros/jazzy/share/slam_toolbox/config/mapper_params_online_async.yaml
```

SLAM Toolbox에서 로봇이 이동하거나 회전할 때 새로운 Scan을 처리하는 기준을 조절한다.

### 21-2. 주요 Parameter

| Parameter | 의미 |
|---|---|
| `minimum_time_interval` | Scan 처리의 최소 시간 간격 |
| `minimum_travel_distance` | Scan 처리를 위한 최소 이동 거리 기준 |
| `minimum_travel_heading` | Scan 처리를 위한 최소 회전량 기준 |

강의에서는 기존 0.5초였던 최소 시간 간격을 0.1초로 줄였다.

```yaml
minimum_time_interval: 0.1
```

또한 최소 이동 거리와 최소 회전량 기준도 기존 설정값보다 낮추었다.

세부적인 이동 거리 및 회전량 변경값은 실제 YAML 파일을 기준으로 확인한다.

### 21-3. 변경 목적

Encoder가 실제보다 많은 이동량을 추정하고 있더라도 LiDAR Scan과 기존 지도를 더 자주 비교하면 일부 위치 오차를 더욱 빠르게 보정할 수 있다.

```text
기존 방식

Odometry Prediction
         ↓
Odometry Prediction
         ↓
Odometry Prediction
         ↓
Scan Matching
```

```text
변경 방식

Odometry Prediction
         ↓
Scan Matching
         ↓
Odometry Prediction
         ↓
Scan Matching
```

Scan 처리 조건을 완화하면 보정 기회가 증가할 수 있지만 연산량 또한 증가한다.

실제 보정 주기는 센서 데이터 수신 빈도, 처리 성능 및 다른 설정값의 영향을 받으므로 최소 시간 간격을 0.1초로 설정한다고 해서 반드시 10Hz의 Optimization이 수행되는 것은 아니다.

강의에서는 Gazebo의 기존 모델 및 Bridge 설정을 복구한 상태에서 SLAM Toolbox의 Parameter 변경 효과를 확인하였다.

벽에 충돌하는 극단적인 상황에서 여전히 지도의 왜곡이 발생하였지만, 이전보다 위치 보정이 자주 이루어지는 모습을 확인하였다.

---

## 22. 시스템 파일을 직접 수정하면 안 되는 이유

이번 실습에서는 ROS 2 설치 경로에 존재하는 여러 시스템 파일을 직접 수정하였다.

```text
/opt/ros/jazzy/share/
├── turtlebot3_gazebo/
│   ├── launch/
│   ├── models/
│   └── params/
├── slam_toolbox/
│   ├── launch/
│   └── config/
└── robot_localization/
    └── params/
```

하지만 이러한 방식은 Parameter의 동작을 확인하기 위한 일시적인 실험에는 사용할 수 있어도 실제 프로젝트 개발 방식으로는 적절하지 않다.

### 22-1. 재현성 문제

시스템 파일을 직접 수정하면 변경된 설정은 현재 컴퓨터에만 존재하게 된다.

GitHub에 개발 코드를 업로드하더라도 다른 개발자가 자신의 컴퓨터에서 실행할 때는 기존 시스템 설정을 사용하게 된다.

```text
Developer A
 ├── 동일한 ROS 2 소스 코드
 └── 수정된 시스템 설정

Developer B
 ├── 동일한 ROS 2 소스 코드
 └── 기본 시스템 설정
```

동일한 코드를 실행하더라도 서로 다른 결과가 발생할 수 있다.

### 22-2. Package Update 문제

ROS 2 패키지는 시스템 업데이트 또는 패키지 재설치 과정에서 새로운 파일로 교체될 수 있다.

```bash
sudo apt update
sudo apt upgrade
```

직접 수정했던 시스템 파일이 패키지 업그레이드 과정에서 원본 설정으로 덮어써질 가능성이 있다.

### 22-3. 해결 방법

필요한 시스템 파일을 직접 개발하는 패키지 내부로 복사한 뒤, Launch 파일이 해당 패키지 내부의 설정을 참조하도록 변경한다.

```text
기존 방식

Launch
  ↓
/opt/ros/jazzy/share/
  ↓
수정된 시스템 설정
```

```text
변경 방식

Custom Launch
  ↓
현재 개발 패키지
  ├── config/
  ├── launch/
  └── models/
```

이렇게 하면 수정한 설정 파일을 소스 코드와 함께 GitHub에서 관리할 수 있으며, 다른 환경에서도 동일한 설정을 적용하기 쉬워진다.

단순히 파일을 복사하는 것만으로는 충분하지 않다.

**복사한 파일을 실제로 사용하도록 Launch 파일의 패키지 이름, 파일명 및 참조 경로까지 모두 수정해야 한다.**

---

## 23. 8_custom_config 패키지 구성

이번 강의의 핵심 실습으로 기존 ROS 2 시스템 파일 및 이전에 작성한 Launch 파일들을 하나의 패키지에서 관리하도록 구성하였다.

### 23-1. 패키지 생성

```bash
cd ~/robot_navigation/colcon_ws/src

ros2 pkg create 8_custom_config \
    --build-type ament_python
```

```bash
cd 8_custom_config

mkdir -p launch config models
```

패키지 내부에서 필요한 파일을 직접 관리할 수 있도록 세 개의 디렉토리를 생성한다.

| Directory | 역할 |
|---|---|
| `launch/` | 프로그램 실행 및 파일 연결 관계 정의 |
| `config/` | 각 Node 및 시스템의 Parameter 관리 |
| `models/` | 로봇 모델과 센서, 물리적 설정 관리 |

### 23-2. Launch 파일의 원본 경로

총 다섯 개의 Launch 파일을 가져오는 과정부터 진행하였다.

| 원본 파일 | 원본 위치 | 복사 후 파일명 |
|---|---|---|
| my_slam.launch.py | 5_slam/launch/ | custom_slam.launch.py |
| my_world.launch.py | 6_gazebo/launch/ | my_world_edit.launch.py |
| sensor_fusion_slam.launch.py | 7_sensor_fusion/launch/ | 기존 이름 유지 후 최종 제외 |
| online_async_launch.py | slam_toolbox/launch/ | online_async_custom.launch.py |
| spawn_turtlebot3.launch.py | turtlebot3_gazebo/launch/ | spawn_my_burger.launch.py |

Workspace에서 가져온 파일의 전체 경로:

```text
~/robot_navigation/colcon_ws/src/5_slam/launch/my_slam.launch.py

~/robot_navigation/colcon_ws/src/6_gazebo/launch/my_world.launch.py

~/robot_navigation/colcon_ws/src/7_sensor_fusion/launch/sensor_fusion_slam.launch.py
```

시스템에서 가져온 파일의 전체 경로:

```text
/opt/ros/jazzy/share/slam_toolbox/launch/online_async_launch.py

/opt/ros/jazzy/share/turtlebot3_gazebo/launch/spawn_turtlebot3.launch.py
```

파일 이름이 기존 시스템 Launch 파일과 동일하면 수정한 파일과 원본 파일을 구분하기 어려울 수 있으므로 일부 파일의 이름을 변경하였다.

Sensor Fusion Launch는 동작 검증을 마치지 못하여 최종 실행 구조에서는 제외하였다.

### 23-3. Config 파일의 원본 경로

총 세 개의 YAML 파일을 `config` 디렉토리로 가져왔다.

| 파일명 | 원본 위치 | 사용 목적 |
|---|---|---|
| ekf.yaml | 7_sensor_fusion/config/ | EKF Sensor Fusion 설정 |
| mapper_params_online_async.yaml | slam_toolbox/config/ | SLAM Toolbox 설정 |
| turtlebot3_burger_bridge.yaml | turtlebot3_gazebo/params/ | Gazebo와 ROS 2 간 통신 설정 |

각 파일의 전체 원본 경로는 다음과 같다.

```text
~/robot_navigation/colcon_ws/src/7_sensor_fusion/config/ekf.yaml

/opt/ros/jazzy/share/slam_toolbox/config/mapper_params_online_async.yaml

/opt/ros/jazzy/share/turtlebot3_gazebo/params/turtlebot3_burger_bridge.yaml
```

`ekf.yaml`의 최초 원본은 다음 파일이다.

```text
/opt/ros/jazzy/share/robot_localization/params/ekf.yaml
```

즉, EKF 설정 파일의 관리 위치는 다음과 같이 변경되었다.

```text
robot_localization
        ↓
7_sensor_fusion/config/ekf.yaml
        ↓
8_custom_config/config/ekf.yaml
```

### 23-4. Model 파일의 원본 경로

로봇 모델은 하나의 SDF 파일만으로 구성되지 않을 수 있으므로 TurtleBot3 Burger의 모델 디렉토리 전체를 복사한다.

**원본 경로**

```text
/opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger/
```

**복사 명령어**

```bash
cp -r /opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger \
    models/
```

`cp -r`은 디렉토리 내부의 파일을 포함하여 재귀적으로 복사할 때 사용한다.

복사한 모델 파일은 다음 위치에서 관리한다.

```text
8_custom_config/models/turtlebot3_burger/model.sdf
```

SDF 파일에는 LiDAR Noise, Differential Drive Plugin 및 기타 로봇의 물리적 특성이 정의되어 있다.

### 23-5. 최종 패키지 구조

```text
8_custom_config/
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
│       ├── model.sdf
│       ├── model.config
│       └── 기타 모델 리소스
│
├── package.xml
├── setup.cfg
└── setup.py
```

Sensor Fusion Launch 파일은 최종 실행 구성에서 제외하였으나, 이후 EKF를 다시 적용할 수 있도록 `ekf.yaml`의 복사 및 관리 구조는 남겨두었다.

Custom World 파일은 기존 6번 Gazebo 패키지에서 제공하는 파일을 참조하는 구조이며, 8번 패키지로 World 파일까지 복사한 것은 아니다.

---

## 24. Custom Config의 Launch 파일별 역할 및 수정 과정

### 24-1. custom_slam.launch.py

**원본 파일**

```text
~/robot_navigation/colcon_ws/src/5_slam/launch/my_slam.launch.py
```

**현재 파일**

```text
8_custom_config/launch/custom_slam.launch.py
```

전체 SLAM 실행 과정을 하나의 명령어로 실행하기 위한 최상위 Launch 파일이다.

기존에는 외부 패키지의 Gazebo World Launch와 SLAM Toolbox Launch를 직접 참조하였다.

```text
my_slam.launch.py
 ├── turtlebot3_gazebo
 │    └── turtlebot3_world.launch.py
 └── slam_toolbox
      └── online_async_launch.py
```

하지만 해당 파일을 그대로 사용하면 8번 패키지로 복사한 Launch 파일 및 설정 파일이 사용되지 않는다.

따라서 Gazebo와 SLAM 관련 Launch 파일의 참조 경로를 현재 패키지로 변경하였다.

```python
custom_dir = get_package_share_directory(
    '8_custom_config'
)
```

Gazebo 실행 파일 경로:

```python
world_launch = os.path.join(
    custom_dir,
    'launch',
    'my_world_edit.launch.py'
)
```

SLAM 실행 파일 경로:

```python
slam_launch = os.path.join(
    custom_dir,
    'launch',
    'online_async_custom.launch.py'
)
```

수정 후의 구조는 다음과 같다.

```text
custom_slam.launch.py
 ├── my_world_edit.launch.py
 └── online_async_custom.launch.py
```

기존 RViz2 및 주행 Node 실행 구조를 유지하는 경우 해당 설정 파일과 Executable도 실제 환경에 맞게 지정해야 한다.

### 24-2. my_world_edit.launch.py

**최초 원본 파일**

```text
/opt/ros/jazzy/share/turtlebot3_gazebo/launch/turtlebot3_world.launch.py
```

**중간 수정 파일**

```text
~/robot_navigation/colcon_ws/src/6_gazebo/launch/my_world.launch.py
```

**현재 파일**

```text
8_custom_config/launch/my_world_edit.launch.py
```

이 파일은 지정한 Custom World를 Gazebo에서 실행하고 그 안에 로봇을 생성하는 과정을 관리한다.

6번 Gazebo 패키지의 `my_world.launch.py`에서는 World 파일 경로를 변경하였지만 로봇을 생성하는 Spawn Launch는 기존 TurtleBot3 Gazebo 패키지의 파일을 사용하였다.

```text
my_world.launch.py
 ├── 6_gazebo/worlds/custom_world.world
 └── turtlebot3_gazebo/launch/spawn_turtlebot3.launch.py
```

8번 Custom Config에서는 Spawn Launch까지 직접 관리할 수 있도록 변경한다.

기존 TurtleBot3 Gazebo Launch 디렉토리는 다른 파일을 참조하기 위해 유지하고, 현재 패키지의 Launch 디렉토리를 별도로 정의한다.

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

기존 Spawn Launch를 찾는 경로를 다음과 같이 수정한다.

```python
spawn_launch = os.path.join(
    launch_file_dir2,
    'spawn_my_burger.launch.py'
)
```

따라서 수정 후에는 현재 패키지의 Spawn Launch를 사용하여 로봇을 생성한다.

```text
my_world_edit.launch.py
 ├── Custom World 실행
 ├── 기존 Gazebo 관련 Launch 활용
 ├── Robot State Publisher
 └── spawn_my_burger.launch.py
```

기존 Launch 디렉토리의 참조를 전부 제거하지 않고 필요한 부분에만 현재 패키지의 경로를 적용하는 것이 중요하다.

### 24-3. online_async_custom.launch.py

**원본 파일**

```text
/opt/ros/jazzy/share/slam_toolbox/launch/online_async_launch.py
```

**현재 파일**

```text
8_custom_config/launch/online_async_custom.launch.py
```

이 파일은 실제 SLAM Toolbox Node를 실행하고 SLAM에 사용할 Parameter를 불러오는 역할을 한다.

기존 Launch 파일은 SLAM Toolbox 패키지 내부의 YAML 파일을 참조한다.

```text
slam_toolbox/launch/online_async_launch.py
                    ↓
slam_toolbox/config/mapper_params_online_async.yaml
```

이를 현재 패키지의 설정 파일을 참조하도록 변경하였다.

```python
slam_params_file = os.path.join(
    get_package_share_directory('8_custom_config'),
    'config',
    'mapper_params_online_async.yaml'
)
```

변경 후:

```text
online_async_custom.launch.py
              ↓
8_custom_config/config/mapper_params_online_async.yaml
              ↓
SLAM Toolbox Node
```

이후 지도 해상도, Scan Matching 관련 기준, Loop Closure 등의 설정을 변경할 때 시스템 파일이 아닌 현재 패키지 내부의 YAML 파일을 수정할 수 있다.

### 24-4. spawn_my_burger.launch.py

**원본 파일**

```text
/opt/ros/jazzy/share/turtlebot3_gazebo/launch/spawn_turtlebot3.launch.py
```

**현재 파일**

```text
8_custom_config/launch/spawn_my_burger.launch.py
```

Gazebo World 내부에 TurtleBot3 Burger를 생성하는 Launch 파일이다.

주요 역할은 다음과 같다.

- TurtleBot3 모델 선택
- 로봇 모델 파일 경로 설정
- 로봇의 초기 위치 및 방향 설정
- Gazebo 내부에 로봇 생성
- Gazebo와 ROS 2의 Bridge 관련 설정 연결

기존 Spawn Launch에서는 시스템에 설치된 TurtleBot3 Burger 모델을 불러온다.

```text
/opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf
```

현재 패키지에서 직접 모델을 관리하도록 경로를 변경한다.

```python
model_path = os.path.join(
    get_package_share_directory('8_custom_config'),
    'models',
    'turtlebot3_burger',
    'model.sdf'
)
```

이제 LiDAR Noise나 로봇 모델의 물리적 설정을 변경할 때 현재 패키지의 `model.sdf`를 수정할 수 있다.

Bridge 설정 역시 현재 패키지의 YAML 파일을 사용하려면 Spawn Launch에서 다음 경로를 참조하도록 연결해야 한다.

```python
bridge_params = os.path.join(
    get_package_share_directory('8_custom_config'),
    'config',
    'turtlebot3_burger_bridge.yaml'
)
```

Bridge 파일을 복사했더라도 기존 시스템 경로를 그대로 참조하고 있다면 현재 패키지의 Bridge 설정은 적용되지 않는다.

실제 Spawn Launch의 Bridge Parameter 참조 위치까지 확인해야 한다.

---

## 25. Custom Config의 설정 파일별 역할

### 25-1. mapper_params_online_async.yaml

SLAM Toolbox의 실행 및 지도 작성에 필요한 설정을 관리한다.

주요 설정:

- `map_frame`, `odom_frame`, `base_frame`
- `scan_topic`
- `resolution`
- `minimum_time_interval`
- `minimum_travel_distance`
- `minimum_travel_heading`
- Scan Matching 및 Loop Closure 관련 Parameter

연결 관계:

```text
online_async_custom.launch.py
              ↓
mapper_params_online_async.yaml
              ↓
SLAM Toolbox
              ↓
Map & Pose Estimation
```

지도 해상도와 SLAM의 Scan 처리 기준을 변경하는 경우 해당 파일을 수정한다.

### 25-2. turtlebot3_burger_bridge.yaml

Gazebo와 ROS 2 사이의 데이터 전달 방식을 설정하는 파일이다.

```text
Gazebo
 ├── LiDAR
 ├── IMU
 └── Differential Drive
          ↕
        Bridge
          ↕
ROS 2 Topics
```

어떤 Gazebo 데이터를 ROS 2로 전달할지, ROS 2의 제어 명령을 Gazebo로 어떻게 전달할지를 설정한다.

Sensor Fusion을 적용할 때에는 기존 TF 발행 관계가 중복되지 않도록 Bridge 설정도 함께 고려해야 한다.

### 25-3. model.sdf

Gazebo에서 사용하는 실제 로봇 모델을 정의한다.

- 로봇의 구조와 크기
- 센서의 위치와 설정
- LiDAR Noise
- 물리적 특성
- Differential Drive Plugin
- Odometry 및 TF 관련 발행 설정

연결 관계:

```text
spawn_my_burger.launch.py
             ↓
         model.sdf
             ↓
Gazebo TurtleBot3 Burger
```

### 25-4. ekf.yaml

`robot_localization`의 EKF Node에서 사용할 센서와 상태 변수, TF 및 Filter 관련 설정을 정의한다.

```text
EKF Node
   ↓
ekf.yaml
   ↓
Wheel Odometry + IMU
   ↓
Filtered State Estimation
```

단, 최종 Custom Config 실습에서는 Sensor Fusion Launch를 제외하였으므로 `ekf.yaml` 파일이 존재하더라도 자동으로 EKF가 실행되는 것은 아니다.

이후 Sensor Fusion을 다시 적용할 때 EKF Node와 해당 설정 파일의 연결이 필요하다.

---

## 26. Custom Config 전체 실행 구조

각 파일의 연결 관계를 정리하면 다음과 같다.

```text
ros2 launch 8_custom_config custom_slam.launch.py
                          │
                          │
          ┌───────────────┴──────────────────┐
          │                                  │
          ▼                                  ▼
my_world_edit.launch.py          online_async_custom.launch.py
          │                                  │
          │                                  ▼
          │                    mapper_params_online_async.yaml
          │                                  │
          │                                  ▼
          │                           SLAM Toolbox Node
          │                                  │
          ├── custom_world.world             │
          │   (6_gazebo)                     │
          │                                  │
          ▼                                  │
spawn_my_burger.launch.py                    │
          │                                  │
          ├── model.sdf                      │
          │                                  │
          ├── Bridge Config                  │
          │                                  │
          ▼                                  │
    Gazebo Robot                             │
          │                                  │
          ├──────── LaserScan ──────────────→│
          │                                  │
          └──────── Odometry / TF ──────────→│
                                             │
                                             ▼
                                    Map & Localization
                                             │
                                             ▼
                                           RViz2
```

Bridge Config는 현재 패키지의 YAML을 사용하도록 참조 경로를 연결해야 하는 항목이다.

각 파일은 서로 다른 역할을 담당한다.

| 파일 | 역할 | 연결 대상 |
|---|---|---|
| custom_slam.launch.py | 전체 SLAM 실행 관리 | World Launch, SLAM Launch |
| my_world_edit.launch.py | Custom World 실행 | World 파일, Spawn Launch |
| spawn_my_burger.launch.py | 로봇 생성 | SDF 모델, Bridge 설정 |
| online_async_custom.launch.py | SLAM Toolbox 실행 | SLAM Parameter |
| mapper_params_online_async.yaml | SLAM 설정 | SLAM Toolbox Node |
| turtlebot3_burger_bridge.yaml | Gazebo와 ROS 2의 통신 설정 | ROS-Gazebo Bridge |
| model.sdf | 로봇 및 센서 모델 정의 | Gazebo |
| ekf.yaml | Sensor Fusion 설정 | EKF Node, 최종 실행에서는 미사용 |

최상위 Launch 파일에서 모든 Parameter를 직접 설정하는 것이 아니라, 각 기능을 담당하는 Launch 파일과 설정 파일을 연결하는 방식으로 구성하였다.

---

## 27. setup.py와 glob()

### 27-1. 기존 data_files 방식

기존 실습에서는 설치할 파일의 이름을 하나씩 직접 작성하였다.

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

이 방식은 어떤 파일이 설치 대상에 포함되는지 명확하게 확인할 수 있다.

하지만 파일이 많아지면 새로운 파일을 추가할 때마다 `setup.py`도 수정해야 한다.

### 27-2. glob()

`glob()`은 특정 경로에서 지정한 패턴에 해당하는 파일이나 디렉토리를 찾아 리스트로 반환하는 함수이다.

```python
from glob import glob
```

```python
glob('launch/*.launch.py')
```

위 코드는 `launch` 디렉토리 내부에서 파일명이 `.launch.py`로 끝나는 항목들을 찾아 리스트로 반환한다.

```python
[
    'launch/custom_slam.launch.py',
    'launch/my_world_edit.launch.py',
    'launch/online_async_custom.launch.py',
    'launch/spawn_my_burger.launch.py'
]
```

기존에 파일명을 하나씩 입력한 리스트를 `glob()`을 이용하여 자동으로 생성할 수 있다.

### 27-3. Wildcard

Wildcard는 특정 문자열의 패턴을 표현할 때 사용한다.

| Pattern | 의미 |
|---|---|
| `*.py` | .py로 끝나는 모든 항목 |
| `*.launch.py` | .launch.py로 끝나는 모든 항목 |
| `*.yaml` | .yaml로 끝나는 모든 항목 |
| `*` | 이름 및 확장자와 관계없이 모든 항목 |

Wildcard는 Python의 `glob()`뿐 아니라 `.gitignore` 및 여러 파일 관리 명령어에서도 사용된다.

### 27-4. Custom Config의 data_files 구성

실습에서 다룬 `glob()` 기반 등록 구조는 다음과 같다.

```python
from setuptools import setup
from glob import glob
import os

package_name = '8_custom_config'
```

```python
data_files=[
    (
        'share/ament_index/resource_index/packages',
        ['resource/' + package_name]
    ),
    (
        'share/' + package_name,
        ['package.xml']
    ),
    (
        os.path.join('share', package_name, 'launch'),
        glob('launch/*.launch.py')
    ),
    (
        os.path.join('share', package_name, 'config'),
        glob('config/*.yaml')
    ),
    (
        os.path.join(
            'share',
            package_name,
            'models',
            'turtlebot3_burger'
        ),
        glob('models/turtlebot3_burger/*')
    ),
],
```

각 항목은 다음과 같은 Tuple 구조를 가진다.

```text
(설치할 위치, 설치할 파일 목록)
```

예를 들어 Launch 파일은 빌드 이후 다음 위치에서 관리된다.

```text
install/8_custom_config/share/8_custom_config/launch/
```

`get_package_share_directory('8_custom_config')`는 빌드 및 환경 설정 이후 해당 패키지의 Share 디렉토리를 찾아 필요한 파일의 경로를 구성한다.

Model 디렉토리에 추가적인 하위 디렉토리가 존재한다면 단순한 `glob('.../*')`만으로는 내부 파일을 재귀적으로 설치할 수 없으므로 별도의 등록이 필요하다.

### 27-5. 직접 등록과 glob() 비교

| 구분 | 직접 파일명 등록 | glob() 사용 |
|---|---|---|
| 파일 추가 | setup.py 수정 필요 | 패턴에 해당하면 자동 포함 |
| 관리 편의성 | 파일이 많아질수록 불편 | 비교적 편리 |
| 설치 대상 확인 | 명확함 | 패턴의 결과 확인 필요 |
| 디버깅 | 누락 파일을 확인하기 쉬움 | 의도하지 않은 파일이 포함될 수 있음 |

`glob()`을 사용하면 아직 개발 중인 파일이나 불필요한 파일도 패턴에 해당하는 경우 함께 포함될 수 있다.

개발 과정에서는 편의성뿐 아니라 실제 설치 대상이 무엇인지 확인할 필요가 있다.

## 28. 시스템 파일 복구 및 Custom Config 실행

### 28-1. 시스템 파일 복구

Custom Config 패키지 내부에서 필요한 파일을 관리할 수 있도록 구성한 이후에는 실험을 위해 변경했던 시스템 파일을 원본 상태로 복구한다.

**TurtleBot3 Burger 모델**

```bash
cd /opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger

sudo cp model.sdf.backup model.sdf
```

**Gazebo Bridge 설정**

```bash
cd /opt/ros/jazzy/share/turtlebot3_gazebo/params

sudo cp turtlebot3_burger_bridge.yaml.backup \
    turtlebot3_burger_bridge.yaml
```

**SLAM Toolbox 설정**

```bash
cd /opt/ros/jazzy/share/slam_toolbox/config

sudo cp mapper_params_online_async.yaml.backup \
    mapper_params_online_async.yaml
```

이후 실험 및 프로젝트 개발에 필요한 변경은 자체 패키지의 파일에 적용하도록 한다.

### 28-2. 빌드 및 실행

```bash
cd ~/robot_navigation/colcon_ws

colcon build --packages-select 8_custom_config

source install/setup.bash
```

```bash
ros2 launch 8_custom_config custom_slam.launch.py
```

Custom Config가 기존 6번 Gazebo 패키지의 World를 참조하는 경우 해당 패키지도 정상적으로 빌드 및 설치되어 있어야 한다.

### 28-3. 참조 경로 및 실행 상태 확인

```bash
ros2 pkg prefix --share 8_custom_config
```

현재 패키지의 설치 경로를 확인한다.

```bash
ros2 node list
ros2 topic list
```

```bash
ros2 topic info /scan -v
ros2 topic info /odom -v
ros2 topic info /map -v
```

```bash
ros2 run tf2_tools view_frames
```

파일이 존재하지 않는다는 오류가 발생하면 다음 사항을 확인한다.

- 원본 파일이 현재 패키지로 정상적으로 복사되었는지 확인
- Launch 파일의 참조 패키지 및 파일명 확인
- `os.path.join()`의 경로 구성 확인
- `setup.py`의 `data_files` 등록 여부 확인
- `glob()` 패턴에 해당 파일이 포함되는지 확인
- install 디렉토리에 파일이 실제로 설치되었는지 확인
- 수정 후 다시 빌드하고 source를 실행했는지 확인

## 29. 수정 및 복사한 파일 경로 정리

이번 실습에서 다룬 시스템 파일의 원본 경로와 역할을 정리하였다.

### SLAM Toolbox

```text
/opt/ros/jazzy/share/slam_toolbox/
├── launch/
│   └── online_async_launch.py
└── config/
    └── mapper_params_online_async.yaml
```

| 파일 | 용도 및 수정 내용 |
|---|---|
| online_async_launch.py | SLAM Toolbox 실행, Parameter 참조 경로 변경 |
| mapper_params_online_async.yaml | Resolution 및 Scan 처리 관련 Parameter 변경 |

### TurtleBot3 Gazebo

```text
/opt/ros/jazzy/share/turtlebot3_gazebo/
├── launch/
│   ├── turtlebot3_world.launch.py
│   └── spawn_turtlebot3.launch.py
├── params/
│   └── turtlebot3_burger_bridge.yaml
└── models/
    └── turtlebot3_burger/
        └── model.sdf
```

| 파일 | 용도 및 수정 내용 |
|---|---|
| turtlebot3_world.launch.py | 기본 World 실행, Custom World를 참조하도록 변경 |
| spawn_turtlebot3.launch.py | 로봇 생성, 자체 관리 모델을 참조하도록 변경 |
| turtlebot3_burger_bridge.yaml | ROS 2와 Gazebo 간 데이터 전달 및 TF 관련 설정 |
| model.sdf | LiDAR Noise, Differential Drive 및 로봇 모델 설정 |

### Robot Localization

```text
/opt/ros/jazzy/share/robot_localization/
└── params/
    └── ekf.yaml
```

| 파일 | 용도 및 수정 내용 |
|---|---|
| ekf.yaml | Wheel Odometry 및 IMU 기반 EKF Sensor Fusion 설정 |

## 30. 실습 패키지 간 관계

```text
5_slam
 ├── Random Motion
 └── SLAM 실행 Launch
          │
          │ Launch 파일 활용
          ▼
6_gazebo
 ├── Custom World
 └── World 실행 Launch
          │
          │ World 실행 구조 활용
          ▼
7_sensor_fusion
 ├── ekf.yaml
 └── Sensor Fusion SLAM Launch
          │
          │ 설정 파일 관리 방식 활용
          ▼
8_custom_config
 ├── Custom Launch
 ├── Config
 └── Robot Model
```

위 구조는 패키지의 개발 순서를 나타낸 것이며 모든 패키지가 실행 시 순차적으로 서로를 호출한다는 의미는 아니다.

| Package | 주요 학습 내용 |
|---|---|
| 5_slam | SLAM 실행 자동화, 고속 주행 및 센서 Noise 실험 |
| 6_gazebo | Custom World 및 기존 Gazebo Launch 분석 |
| 7_sensor_fusion | EKF와 Sensor Fusion, TF 중복 발행 문제 |
| 8_custom_config | 외부 파일 복사, 경로 수정, 자체 설정 관리 |

## 31. 학습 내용 정리

Occupancy Grid Map은 단순히 LiDAR에서 측정한 점을 표시한 지도가 아니라 각 Cell의 점유 확률을 바탕으로 공간을 분류한 지도이다.

SLAM은 Odometry 기반 위치 예측과 센서 데이터를 이용한 위치 보정, 지도 작성 과정을 함께 수행한다. 이 과정에서 Scan Matching 및 Graph Optimization, Loop Closure 등을 통해 누적 오차를 줄일 수 있다.

하지만 대칭 구조, 고속 주행, 센서 Noise 및 Wheel Slip 등으로 인해 SLAM과 Localization이 실패할 수 있다는 점도 확인하였다.

Sensor Fusion을 통해 여러 센서의 측정값을 결합할 수 있지만, 단순히 IMU를 추가한다고 모든 위치 추정 문제가 해결되는 것은 아니었다.

이번 실습에서 가장 중요했던 부분은 기존 ROS 2 패키지를 직접 분석하고 필요한 파일을 자체 패키지에서 관리하는 과정이었다.

처음에는 시스템 파일을 직접 수정하여 Parameter의 영향을 확인하였지만, 해당 방식은 다른 환경에서 실행 결과를 재현하기 어렵고 패키지 업데이트 시 변경 사항이 사라질 수 있다는 문제가 있었다.

이를 해결하기 위해 기존 Launch, YAML, SDF 파일을 Custom Config 패키지로 가져오고 각 파일이 참조하는 경로를 수정하였다.

단순히 Python Node를 구현하는 것뿐 아니라 패키지 사이의 의존 관계, Launch 실행 구조, 설정 파일의 참조 경로, 빌드 및 설치 과정까지 이해해야 실제 ROS 2 개발 환경에서 원하는 시스템을 구성할 수 있다.
