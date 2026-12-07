# [4주차 - 12/06] Nav2, Path Planning, MPPI Controller 및 Behavior Tree

## 학습 내용

- Custom Config 패키지 및 SLAM 실행 구조 복습
- Nav2의 Action Server와 Lifecycle Node
- AMCL 기반 Localization 및 목표 Pose 설정
- ROS 2 Topic의 Message Type 불일치 문제 해결
- Gazebo와 ROS 2 간 Bridge 설정 변경
- Navigation 및 Costmap 패키지 구성
- Global Costmap과 Local Costmap
- Robot Radius, Inflation Radius 및 Resolution
- Global Planner와 Dijkstra, A* 알고리즘
- Frontier Exploration
- Local Planner 및 Trajectory
- Waypoint, Lookahead 및 곡률 계산
- DWA, DWB, TEB, MPPI Controller
- MPPI Critic 및 Parameter Tuning
- Finite State Machine과 Behavior Tree
- Nav2의 Recovery Action 및 Behavior Tree 커스터마이징

## 1. Custom Config 복습

이전 실습에서는 ROS 2 시스템 파일을 직접 수정하는 대신 필요한 Launch, Config, Model 파일을 자체 패키지에서 관리하도록 `8_custom_config`를 구성하였다.

시스템 파일을 직접 수정하면 패키지 업데이트 과정에서 변경한 설정이 사라질 수 있으며, 다른 개발 환경에서 동일한 실행 결과를 얻기 어렵다.

따라서 필요한 파일을 복사하고 해당 파일을 실제로 참조하도록 Launch 파일을 수정하는 방식으로 구성하였다.

### 1-1. 주요 시스템 파일의 원본 경로

**SLAM Toolbox**

```text
/opt/ros/jazzy/share/slam_toolbox/
├── launch/
│   └── online_async_launch.py
└── config/
    └── mapper_params_online_async.yaml
```

**TurtleBot3 Gazebo**

```text
/opt/ros/jazzy/share/turtlebot3_gazebo/
├── launch/
│   ├── turtlebot3_world.launch.py
│   ├── robot_state_publisher.launch.py
│   └── spawn_turtlebot3.launch.py
├── params/
│   └── turtlebot3_burger_bridge.yaml
└── models/
    └── turtlebot3_burger/
        ├── model-1_4.sdf
        ├── model.config
        └── model.sdf
```

| 파일 | 역할 |
|---|---|
| online_async_launch.py | SLAM Toolbox 실행 |
| mapper_params_online_async.yaml | SLAM 관련 Parameter 설정 |
| turtlebot3_world.launch.py | Gazebo World 및 로봇 실행 |
| spawn_turtlebot3.launch.py | Gazebo 내부에 로봇 생성 및 Bridge 실행 |
| robot_state_publisher.launch.py | 로봇의 좌표계 관계 제공 |
| turtlebot3_burger_bridge.yaml | Gazebo와 ROS 2 사이의 Topic 연결 |
| model.sdf | 로봇의 물리 모델 및 센서 설정 |

### 1-2. 기존 Custom Config 실행 구조

```text
8_custom_config
└── custom_slam.launch.py
    ├── my_world_edit.launch.py
    │   ├── 6_gazebo/custom_world.world
    │   └── spawn_my_burger.launch.py
    │       ├── 자체 model.sdf
    │       └── 시스템 Bridge YAML
    ├── online_async_custom.launch.py
    │   └── 자체 mapper_params_online_async.yaml
    ├── RViz2
    └── 장애물 회피 Node
```

```bash
ros2 launch 8_custom_config custom_slam.launch.py
```

하나의 Launch 파일에서 Gazebo, SLAM Toolbox, RViz2 및 주행 Node를 실행하도록 구성하였다.

이전 강의에서 Sensor Fusion 실습은 중단하였으므로 EKF는 사용하지 않고 기존 Odometry와 LiDAR를 이용하여 SLAM을 수행한다.

이번 강의에서는 기존 Custom Config의 파일 관리 방식을 Navigation 패키지에도 적용한다.

## 2. SLAM과 Navigation의 차이

SLAM은 로봇의 위치를 추정하면서 주변 환경의 지도를 작성하는 과정이다.

Navigation은 작성된 지도와 로봇의 현재 위치를 이용하여 목적지까지 안전하게 이동하는 과정이다.

```text
Perception
├── LiDAR
├── Odometry
├── Localization
└── Mapping
        ↓
Planning
├── Global Costmap
└── Global Planner
        ↓
Control
├── Local Costmap
├── Local Controller
└── Velocity Command
        ↓
Robot Movement
```

기존 장애물 회피 알고리즘은 주변 장애물의 거리 정보를 기반으로 이동 방향을 결정하였다.

하지만 Navigation에서는 목표 지점까지의 전체 경로를 계획하고, 실제 이동 과정에서 새롭게 발생하는 장애물을 고려하여 주행 명령을 변경해야 한다.

| 구분 | 기존 장애물 회피 | Nav2 Navigation |
|---|---|---|
| 지도 | 사용하지 않음 | 사용 |
| 목표 위치 | 별도로 지정하지 않음 | Goal Pose 지정 |
| 위치 추정 | 제한적 | AMCL 및 TF 활용 |
| 경로 계획 | 주변 장애물 기반 이동 판단 | Global Path 생성 |
| 주행 | 거리 기반 회피 | Local Controller |
| 실패 대응 | 직접 구현한 State Machine | Behavior Tree 및 Recovery Action |

## 3. Nav2(Navigation2)

Nav2는 ROS 2 환경에서 로봇의 Navigation을 수행하기 위한 여러 패키지의 집합이다.

지도와 현재 위치를 기반으로 목표 지점까지 경로를 생성하고, 이동 중 주변 장애물을 고려하여 경로와 속도 명령을 갱신한다.

단순히 목적지에 도착하는 것뿐 아니라 로봇의 크기와 장애물 사이의 안전거리를 고려하여 이동하는 것이 중요하다.

### 3-1. ROS 2 Action 통신

기존에 학습한 Topic 및 Service와 달리 Action은 실행 시간이 긴 작업을 처리하기 위한 통신 방식이다.

| 통신 방식 | 특징 |
|---|---|
| Topic | 데이터를 지속적으로 발행하고 구독 |
| Service | Request에 대한 Response 반환 |
| Action | Goal 전달, 진행 상황 Feedback, 최종 Result 및 취소 처리 |

```text
Action Client
    │
    ├── Goal ────────────────→ Action Server
    │                             │
    │                         작업 수행
    │                             │
    ├── Feedback ←───────────────┤
    │                             │
    └── Result ←─────────────────┘
```

Navigation에서는 로봇이 목표 지점까지 이동하는 데 시간이 필요하고 이동 과정에서 실패하거나 목표를 변경할 수도 있기 때문에 Action 통신을 사용한다.

### 3-2. Nav2의 주요 Action Server

| Server | 역할 |
|---|---|
| Planner Server | 목표 지점까지의 Global Path 생성 |
| Controller Server | 경로 추종 및 선속도, 각속도 계산 |
| Behavior Server | Spin, BackUp, Wait 등의 행동 수행 |
| BT Navigator | 전체 Navigation 과정 및 실패 대응 관리 |

```text
Goal Pose
    ↓
BT Navigator
    ├── Planner Server
    │   └── Global Path
    │
    ├── Controller Server
    │   └── Velocity Command
    │
    └── Behavior Server
        └── Recovery Action
```

각각의 기능을 독립적인 Server로 구성하여 경로 계획, 주행 제어, 실패 대응을 구분한다.

BT Navigator는 각 Server의 실행 결과를 바탕으로 다음에 수행할 행동을 결정한다.

실제 Nav2에는 위 Server 외에도 Velocity Smoother, Collision Monitor, Map Server 등 여러 구성 요소가 포함된다.

## 4. Lifecycle Node

Nav2에서는 Node의 초기화 및 실행 상태를 관리하기 위해 Lifecycle Node를 사용한다.

일반적인 Node와 달리 설정이 완료되었는지, 실제 기능을 수행할 수 있는 상태인지 등을 구분할 수 있다.

### 4-1. Lifecycle의 주요 상태

| State | 의미 |
|---|---|
| Unconfigured | Node는 생성되었으나 필요한 설정이 완료되지 않은 상태 |
| Inactive | 설정 및 초기화가 완료되었으나 실제 기능을 수행하지 않는 상태 |
| Active | 정상적으로 기능을 수행하는 상태 |
| Finalized | 종료 과정에 진입한 상태 |

```text
Unconfigured
     │ configure
     ▼
Inactive
     │ activate
     ▼
Active
     │ deactivate
     ▼
Inactive
     │ cleanup
     ▼
Unconfigured
```

Shutdown 과정에서는 사용하던 리소스를 정리하고 Finalized 상태로 전환할 수 있다.

Navigation에 필요한 Node들이 준비되지 않은 상태에서 주행을 시작하지 않도록 관리하는 데 사용된다.

### 4-2. Lifecycle 상태 확인

```bash
ros2 lifecycle nodes
```

```bash
ros2 lifecycle get /bt_navigator
ros2 lifecycle get /planner_server
ros2 lifecycle get /controller_server
ros2 lifecycle get /behavior_server
```

실제 Navigation을 수행하기 위해 관련 Server가 Active 상태인지 확인한다.

```bash
ros2 lifecycle set /controller_server configure
ros2 lifecycle set /controller_server activate
```

위 명령어는 Node의 현재 상태에 맞는 Transition을 직접 요청하는 예시이다.

Nav2에서는 Lifecycle Manager를 이용하여 여러 Node의 상태를 함께 관리할 수 있다.

`autostart:=true`를 사용하면 Bringup 과정에서 관련 Lifecycle Node의 초기화 및 활성화를 자동으로 진행하도록 설정할 수 있다.

## 5. Nav2 및 AMCL 실행

### 5-1. Gazebo 실행

이전 실습의 Custom World를 실행한다.

```bash
export TURTLEBOT3_MODEL=burger

ros2 launch 6_gazebo my_world.launch.py
```

### 5-2. Nav2 Bringup

```bash
ros2 launch nav2_bringup bringup_launch.py \
    map:=$HOME/robot_navigation/colcon_ws/map/custom_world.yaml \
    use_sim_time:=true \
    autostart:=true
```

| Argument | 역할 |
|---|---|
| map | 사용할 지도 YAML 파일의 경로 |
| use_sim_time | Gazebo 시뮬레이션 시간 사용 |
| autostart | Navigation 관련 Lifecycle Node 자동 활성화 |

Bringup은 Navigation에 필요한 Map Server, AMCL 및 각 Server의 실행 환경을 구성한다.

이번 실습에서는 기존에 작성하거나 제공받은 지도를 사용하기 때문에 SLAM으로 지도를 새롭게 작성할 필요는 없다.

### 5-3. RViz2 설정

| Display | Topic |
|---|---|
| RobotModel | /robot_description |
| LaserScan | /scan |
| Map | /map |
| PoseWithCovariance | /amcl_pose |
| ParticleCloud | /particle_cloud |
| Pose | /goal_pose |
| TF | 좌표계 관계 |

Fixed Frame은 `map`으로 설정한다.

Map의 Durability Policy는 Transient Local로 설정하여 늦게 구독하더라도 Publisher가 보존한 지도 데이터를 받을 수 있도록 한다.

ParticleCloud가 표시되지 않는 경우에는 Publisher의 QoS를 확인하고 Reliability Policy를 Best Effort로 변경한다.

### 5-4. Initial Pose와 Goal Pose

| 기능 | 단축키 | 역할 |
|---|---|---|
| 2D Pose Estimate | P | 로봇의 초기 위치 및 방향 설정 |
| 2D Goal Pose | G | 로봇이 이동할 목표 위치 및 방향 설정 |

Initial Pose를 설정하면 AMCL이 LiDAR Scan과 기존 지도를 비교하여 로봇의 위치를 추정한다.

Goal Pose는 최종 위치뿐 아니라 도착했을 때 로봇이 바라봐야 하는 방향까지 포함한다.

초기 위치가 설정되지 않은 경우 AMCL이 위치 추정을 시작하지 못해 map 관련 TF 오류가 발생할 수 있다.

```text
map
 └── odom
     └── base_footprint
         └── base_link
             └── base_scan
```

AMCL은 기존 지도에서 로봇의 위치를 추정하여 map과 odom 사이의 TF를 제공한다.

Gazebo의 Odometry 및 Robot State Publisher는 나머지 좌표계 관계를 구성하는 데 사용된다.

## 6. Navigation 실행 오류 및 원인 분석

### 6-1. 발생한 문제

Nav2를 실행하고 RViz2에서 목표 지점을 지정하였지만 로봇이 움직이지 않는 문제가 발생하였다.

Nav2의 로그에서는 경로 계획과 Controller Server로의 경로 전달이 이루어졌지만 로봇이 이동하지 못하면서 Navigation 및 Recovery Action이 실패하는 모습을 확인하였다.

처음에는 Lifecycle Node가 Active 상태인지 확인하였다.

하지만 관련 Server가 Active 상태여도 로봇의 주행 문제가 해결되지 않았다.

### 6-2. Topic 확인

```bash
ros2 topic list
ros2 topic info /cmd_vel
ros2 topic info /cmd_vel -v
```

`/cmd_vel` Topic에서 Publisher와 Subscriber가 사용하는 Message Type을 확인하였다.

| 구분 | Message Type |
|---|---|
| Nav2의 속도 명령 Publisher | geometry_msgs/msg/Twist |
| 기존 ROS-Gazebo Bridge Subscriber | geometry_msgs/msg/TwistStamped |

Topic 이름은 동일했지만 Message Type이 서로 달랐다.

ROS 2에서는 Publisher와 Subscriber 사이의 Topic 이름과 Message Type이 일치해야 정상적으로 데이터를 전달할 수 있다.

### 6-3. Twist와 TwistStamped

**Twist**

```text
geometry_msgs/msg/Twist
├── linear
│   ├── x
│   ├── y
│   └── z
└── angular
    ├── x
    ├── y
    └── z
```

**TwistStamped**

```text
geometry_msgs/msg/TwistStamped
├── header
│   ├── stamp
│   └── frame_id
└── twist
    ├── linear
    └── angular
```

TwistStamped는 Twist에 시간 및 좌표계 관련 Header 정보를 추가한 Message이다.

```python
# Twist
msg.linear.x = 0.2
msg.angular.z = 0.5
```

```python
# TwistStamped
msg.twist.linear.x = 0.2
msg.twist.angular.z = 0.5
```

두 Message는 내부 구조가 다르므로 Topic 이름이 같더라도 서로 연결되지 않는다.

### 6-4. 문제 발생 구조

```text
Nav2
  │
  │ /cmd_vel : Twist
  ▼
  X  Message Type 불일치
  │
ROS-Gazebo Bridge
  │ /cmd_vel : TwistStamped 구독
  ▼
Gazebo Robot
```

Nav2에서 속도 명령을 생성하더라도 Gazebo로 해당 명령이 전달되지 않기 때문에 로봇이 이동하지 못하였다.

따라서 Navigation에서 사용하는 Twist Message를 Bridge가 구독하도록 변경해야 한다.

---

## 7. 9_navigation 패키지

[9_navigation 패키지](./9_navigation/)

기존 `8_custom_config` 패키지의 Gazebo 실행 구조를 활용하여 Nav2와 호환되는 시뮬레이션 환경을 구성하였다.

### 7-1. 패키지 구조

```text
9_navigation/
├── 9_navigation/
│   └── __init__.py
├── launch/
│   ├── my_nav_world.launch.py
│   └── spawn_my_burger_edit.launch.py
├── config/
│   └── turtlebot3_burger_bridge.yaml
├── models/
│   └── turtlebot3_burger/
│       ├── model-1_4.sdf
│       ├── model.config
│       └── model.sdf
├── resource/
├── package.xml
├── setup.cfg
└── setup.py
```

### 7-2. 복사한 파일 및 원본 경로

이번 패키지에서는 `8_custom_config`에 존재하는 Launch, Config, Model 파일을 다시 활용하였다.

**World Launch의 최초 원본**

```text
/opt/ros/jazzy/share/turtlebot3_gazebo/launch/turtlebot3_world.launch.py
```

변경 과정:

```text
turtlebot3_world.launch.py
        ↓
6_gazebo/launch/my_world.launch.py
        ↓
8_custom_config/launch/my_world_edit.launch.py
        ↓
9_navigation/launch/my_nav_world.launch.py
```

**Spawn Launch의 최초 원본**

```text
/opt/ros/jazzy/share/turtlebot3_gazebo/launch/spawn_turtlebot3.launch.py
```

변경 과정:

```text
spawn_turtlebot3.launch.py
        ↓
8_custom_config/launch/spawn_my_burger.launch.py
        ↓
9_navigation/launch/spawn_my_burger_edit.launch.py
```

**Bridge YAML의 최초 원본**

```text
/opt/ros/jazzy/share/turtlebot3_gazebo/params/turtlebot3_burger_bridge.yaml
```

변경 과정:

```text
turtlebot3_gazebo/params/turtlebot3_burger_bridge.yaml
        ↓
8_custom_config/config/turtlebot3_burger_bridge.yaml
        ↓
9_navigation/config/turtlebot3_burger_bridge.yaml
```

**Model 파일의 최초 원본**

```text
/opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger/
```

모델 디렉토리 전체를 복사하여 현재 패키지에서 관리하도록 구성하였다.

### 7-3. 패키지 생성 및 파일 복사

```bash
cd ~/robot_navigation/colcon_ws/src

ros2 pkg create 9_navigation --build-type ament_python

cd 9_navigation
mkdir -p launch config models
```

```bash
cp ../8_custom_config/launch/my_world_edit.launch.py \
    launch/my_nav_world.launch.py

cp ../8_custom_config/launch/spawn_my_burger.launch.py \
    launch/spawn_my_burger_edit.launch.py

cp ../8_custom_config/config/turtlebot3_burger_bridge.yaml \
    config/

cp -r ../8_custom_config/models/turtlebot3_burger \
    models/
```

기존 파일을 그대로 사용하는 것이 아니라 현재 패키지의 파일을 참조하도록 내부 경로를 변경해야 한다.

## 8. my_nav_world.launch.py

[my_nav_world.launch.py](./9_navigation/launch/my_nav_world.launch.py)

### 8-1. 파일의 역할

Gazebo에서 Custom World를 실행하고 해당 환경에 TurtleBot3 Burger를 생성하기 위한 Launch 파일이다.

기존 `8_custom_config/launch/my_world_edit.launch.py`를 복사한 뒤 현재 패키지의 Spawn Launch를 사용하도록 수정하였다.

### 8-2. Launch 디렉토리 변경

```python
launch_file_dir = os.path.join(
    get_package_share_directory('turtlebot3_gazebo'),
    'launch'
)

launch_file_dir2 = os.path.join(
    get_package_share_directory('9_navigation'),
    'launch'
)
```

| 변수 | 참조 대상 |
|---|---|
| launch_file_dir | 기존 turtlebot3_gazebo 패키지 |
| launch_file_dir2 | 현재 9_navigation 패키지 |

기존 Robot State Publisher는 시스템 패키지의 파일을 그대로 사용하므로 두 경로를 분리하여 유지한다.

### 8-3. Custom World 참조

```python
world = os.path.join(
    get_package_share_directory('6_gazebo'),
    'worlds',
    'custom_world.world'
)
```

Custom World 자체는 `6_gazebo` 패키지에서 관리한다.

이번 패키지로 World 파일을 다시 복사하지 않았으므로 기존 `6_gazebo` 패키지가 설치되어 있어야 한다.

### 8-4. Spawn Launch 변경

```python
spawn_turtlebot_cmd = IncludeLaunchDescription(
    PythonLaunchDescriptionSource(
        os.path.join(
            launch_file_dir2,
            'spawn_my_burger_edit.launch.py'
        )
    ),
    launch_arguments={
        'x_pose': x_pose,
        'y_pose': y_pose
    }.items()
)
```

기존 `spawn_my_burger.launch.py` 대신 `9_navigation` 내부의 `spawn_my_burger_edit.launch.py`를 사용한다.

초기 위치는 상위 Launch에서 전달한다.

```python
x_pose = LaunchConfiguration('x_pose', default='-2.0')
y_pose = LaunchConfiguration('y_pose', default='-0.5')
```

### 8-5. 전체 실행 구조

```text
my_nav_world.launch.py
├── 6_gazebo/worlds/custom_world.world
├── ros_gz_sim/launch/gz_sim.launch.py
│   ├── Gazebo Server
│   └── Gazebo Client
├── turtlebot3_gazebo/launch/
│   └── robot_state_publisher.launch.py
└── 9_navigation/launch/
    └── spawn_my_burger_edit.launch.py
```

## 9. spawn_my_burger_edit.launch.py

[spawn_my_burger_edit.launch.py](./9_navigation/launch/spawn_my_burger_edit.launch.py)

### 9-1. Model 참조 경로 변경

```python
TURTLEBOT3_MODEL = os.environ['TURTLEBOT3_MODEL']
model_folder = 'turtlebot3_' + TURTLEBOT3_MODEL

urdf_path = os.path.join(
    get_package_share_directory('9_navigation'),
    'models',
    model_folder,
    'model.sdf'
)
```

TurtleBot3 모델의 환경 변수에 따라 사용할 모델 폴더를 결정한다.

Burger 모델을 사용하는 경우 다음 파일을 참조한다.

```text
9_navigation/models/turtlebot3_burger/model.sdf
```

변수명은 `urdf_path`이지만 실제 참조 파일은 SDF 형식이다.

### 9-2. 로봇 생성

`ros_gz_sim` 패키지의 `create` Executable에 모델 파일과 초기 위치를 전달하여 Gazebo에 로봇을 생성한다.

로봇 모델에는 LiDAR, IMU, 바퀴 구조 및 Differential Drive Plugin 등이 정의되어 있다.

현재 모델의 주요 설정은 다음과 같다.

| Parameter | 설정값 |
|---|---:|
| LiDAR Update Rate | 5Hz |
| LiDAR Noise Standard Deviation | 0.01 |
| IMU Update Rate | 200Hz |
| Wheel Separation | 0.160m |
| Wheel Radius | 0.033m |

### 9-3. Bridge 참조 경로 변경

이전 `8_custom_config`에서는 자체 패키지에 Bridge YAML을 복사하였지만 실제 Spawn Launch에서는 기존 시스템 패키지의 설정을 참조하고 있었다.

```python
# 8_custom_config
bridge_params = os.path.join(
    get_package_share_directory('turtlebot3_gazebo'),
    'params',
    model_folder+'_bridge.yaml'
)
```

이번 `9_navigation`에서는 Bridge YAML도 현재 패키지의 파일을 사용하도록 수정하였다.

```python
# 9_navigation
bridge_params = os.path.join(
    get_package_share_directory('9_navigation'),
    'config',
    model_folder+'_bridge.yaml'
)
```

최종적으로 다음 파일을 참조한다.

```text
9_navigation/config/turtlebot3_burger_bridge.yaml
```

### 9-4. Bridge Node 실행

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

`parameter_bridge`를 실행할 때 현재 패키지의 YAML 파일을 전달한다.

이제 시스템 파일을 변경하지 않고도 Gazebo와 ROS 2 사이의 Message 연결 방식을 변경할 수 있다.

## 10. turtlebot3_burger_bridge.yaml 수정

[turtlebot3_burger_bridge.yaml](./9_navigation/config/turtlebot3_burger_bridge.yaml)

### 10-1. 기존 설정

```yaml
- ros_topic_name: "cmd_vel"
  gz_topic_name: "cmd_vel"
  ros_type_name: "geometry_msgs/msg/TwistStamped"
  gz_type_name: "gz.msgs.Twist"
  direction: ROS_TO_GZ
```

### 10-2. 변경한 설정

```yaml
- ros_topic_name: "cmd_vel"
  gz_topic_name: "cmd_vel"
  ros_type_name: "geometry_msgs/msg/Twist"
  gz_type_name: "gz.msgs.Twist"
  direction: ROS_TO_GZ
```

ROS 2에서 구독할 Message Type을 TwistStamped에서 Twist로 변경하였다.

Gazebo 측 Message Type인 `gz.msgs.Twist`와 데이터 전달 방향은 그대로 유지한다.

### 10-3. 변경 후 데이터 흐름

```text
Nav2
  │
  │ /cmd_vel : geometry_msgs/msg/Twist
  ▼
ROS-Gazebo Bridge
  │
  │ cmd_vel : gz.msgs.Twist
  ▼
Differential Drive Plugin
  │
  ▼
Gazebo Robot Movement
```

Nav2에서 생성한 Twist Message를 Bridge가 구독할 수 있도록 설정하여 주행 명령의 Message Type 불일치 문제를 해결하는 구조를 구성하였다.

### 10-4. 기존 주행 코드와의 호환성

이전 `3_lidar` 패키지에서 구현한 장애물 회피 Node는 TwistStamped를 사용한다.

따라서 해당 Node를 Twist 기반 Bridge가 실행된 환경에서 사용하면 다시 Message Type 불일치 문제가 발생할 수 있다.

기존 SLAM 환경과 Nav2 환경의 Bridge 설정을 구분하거나 주행 Node에서 사용하는 Message Type을 실행 환경에 맞춰 변경해야 한다.

이번 실습에서는 기존 8번 패키지를 유지하고 9번 패키지에서 별도로 Twist를 사용하는 Bridge를 구성하였다.

## 11. 9_navigation의 setup.py

[setup.py](./9_navigation/setup.py)

Launch, Config, Model 파일을 빌드 및 설치 대상으로 등록한다.

```python
from glob import glob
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

| Pattern | 설치 대상 |
|---|---|
| launch/*.launch.py | Launch 파일 2개 |
| config/*.yaml | Bridge 설정 파일 |
| models/turtlebot3_burger/* | 로봇 모델 파일 3개 |

Launch에서 사용하는 파일은 빌드 이후 패키지의 Share 디렉토리에서 찾게 된다.

```text
install/9_navigation/share/9_navigation/
├── launch/
├── config/
└── models/
```

현재 패키지는 Launch와 설정 파일을 관리하기 위한 패키지이므로 별도로 실행할 Python Node는 등록하지 않았다.

### 11-1. 빌드 및 실행

```bash
cd ~/robot_navigation/colcon_ws

colcon build --packages-select 9_navigation
source install/setup.bash

export TURTLEBOT3_MODEL=burger

ros2 launch 9_navigation my_nav_world.launch.py
```

`6_gazebo` 패키지는 미리 빌드 및 설치되어 있어야 한다.

이후 별도의 Terminal에서 Nav2를 실행한다.

```bash
ros2 launch nav2_bringup bringup_launch.py \
    map:=$HOME/robot_navigation/colcon_ws/map/custom_world.yaml \
    use_sim_time:=true \
    autostart:=true
```

```bash
ros2 topic info /cmd_vel -v
```

Bridge Subscriber의 Message Type이 Twist로 변경되었는지 확인한다.

### 11-2. Navigation 실습

RViz2에서 Initial Pose를 설정하고 Goal Pose를 지정하여 Navigation을 수행한다.

![Nav2 Practice](./Nav2_practice.png)

로봇의 현재 위치가 정확하지 않더라도 이동 과정에서 AMCL이 위치를 보정할 수 있다.

하지만 초기 Pose의 오차가 지나치게 크거나 주변 환경을 구분하기 어려운 경우 Localization 및 Navigation이 실패할 수 있다.

이때 Nav2에서는 Behavior Tree를 통해 회전, 후진 등의 Recovery Action을 수행하고 Navigation을 다시 시도할 수 있다.

---

## 12. Costmap

### 12-1. Costmap의 필요성

Occupancy Grid Map은 장애물이 존재하는 공간과 빈 공간을 구분한다.

하지만 로봇은 일정한 크기를 가지기 때문에 지도에서 빈 공간으로 표현된 모든 지점을 안전하게 통과할 수 있는 것은 아니다.

```text
Wall
██████████████████████

        ○
     Robot Center
```

로봇의 중심이 장애물에 직접 닿지 않더라도 로봇의 몸체가 장애물과 충돌할 수 있다.

또한 충돌하지 않는 경로라도 벽에 지나치게 가까운 경로는 안전하지 않을 수 있다.

따라서 장애물의 위치뿐 아니라 로봇의 크기와 안전거리까지 고려한 Costmap을 사용한다.

### 12-2. Cost Value

Nav2의 내부 Costmap은 uint8 값을 이용하여 각 Cell의 비용을 0부터 255까지 표현한다.

| Value | Name | 의미 |
|---:|---|---|
| 255 | NO_INFORMATION | 점유 여부를 알 수 없는 영역 |
| 254 | LETHAL_OBSTACLE | 장애물이 존재하는 영역 |
| 253 | INSCRIBED_INFLATED_OBSTACLE | 로봇의 내접 반지름을 고려할 때 충돌 위험이 있는 영역 |
| 1~252 | Inflated Cost | 장애물과의 거리에 따라 부여되는 비용 |
| 0 | FREE_SPACE | 추가적인 장애물 비용이 없는 공간 |

```text
장애물
██████
 254 │253│252 ... 100 ... 1│ 0
     │← 로봇 반지름 →│
     │←──── Inflation 영역 ────→│
```

장애물에 가까운 공간에는 높은 비용을 부여하고 장애물에서 멀어질수록 비용을 감소시킨다.

255는 단순히 장애물보다 더 위험하다는 의미가 아니라 해당 공간에 대한 정보가 없음을 나타내는 특별한 값이다.

Unknown 영역의 탐색 가능 여부는 Planner 및 Costmap의 설정에 따라 달라진다.

### 12-3. Occupancy Grid Map과 Costmap

| 구분 | Occupancy Grid Map | Costmap |
|---|---|---|
| 목적 | 환경의 점유 정보 표현 | 주행 경로의 비용 표현 |
| 주요 데이터 | Free, Occupied, Unknown | 장애물, 로봇 크기, 안전거리 |
| 내부 표현 | 점유 확률 또는 점유 상태 | 0~255의 Cost |
| 활용 | Mapping, Localization | Planning, Control |

Costmap은 단순한 환경 지도가 아니라 로봇이 어느 위치를 통과하는 것이 적절한지를 판단하기 위한 지도이다.

## 13. Costmap Layer

Costmap은 여러 Layer를 이용하여 작성한다.

### 13-1. Static Layer

기존에 저장된 Occupancy Grid Map을 기반으로 장애물 정보를 구성한다.

벽과 같은 고정된 장애물을 표현하는 데 사용한다.

새로운 장애물이 발생하더라도 기존 지도에 존재하지 않았다면 Static Layer에서는 해당 장애물을 바로 표현하지 못한다.

### 13-2. Obstacle Layer

LiDAR 등의 센서 데이터를 이용하여 실시간으로 장애물을 감지한다.

기존 지도에 존재하지 않는 물체나 이동하는 장애물도 반영할 수 있다.

| Parameter | 역할 |
|---|---|
| marking | 새로운 장애물을 Costmap에 추가 |
| clearing | 센서 관측을 통해 장애물이 사라진 영역의 비용 제거 |
| obstacle_max_range | 장애물을 등록하는 최대 거리 |
| raytrace_max_range | Raytracing을 이용해 빈 공간을 확인하는 최대 거리 |

`marking`을 비활성화하면 새롭게 발생한 장애물을 반영하지 못할 수 있다.

`clearing`을 비활성화하면 이미 사라진 장애물이 Costmap에 남는 문제가 발생할 수 있다.

### 13-3. Voxel Layer

Voxel은 3차원 공간에서 Pixel과 유사한 역할을 하는 단위이다.

Voxel Layer는 장애물의 높이 정보를 포함하는 공간 표현을 사용하여 장애물을 관리할 수 있다.

이번 실습의 Local Costmap에서는 Voxel Layer를 사용하지만 실제 입력 센서는 2D LiDAR의 `/scan`이다.

따라서 Voxel Layer를 사용한다고 해서 현재 로봇에서 3D 센서 정보까지 얻을 수 있는 것은 아니다.

### 13-4. Inflation Layer

장애물 주변에 비용을 부여하여 로봇이 벽이나 장애물에 지나치게 가까운 경로를 선택하는 것을 줄인다.

로봇의 크기와 추가적인 안전거리를 고려하는 Layer이다.

```text
Static Layer ─────────┐
                       │
Obstacle Layer ────────┼── Combined Costmap
                       │
Inflation Layer ───────┘
```

실제 패키지에서는 Global Costmap과 Local Costmap에 서로 다른 Layer 구성을 사용할 수 있다.

## 14. Global Costmap과 Local Costmap

### 14-1. Global Costmap

전체 지도에 대한 비용 정보를 제공한다.

Global Planner가 출발 위치부터 목표 지점까지의 경로를 계획할 때 사용한다.

### 14-2. Local Costmap

로봇 주변의 일정한 범위에 대한 비용 정보를 관리한다.

로봇이 이동할 때 주변 환경을 지속적으로 관측하고 Costmap을 갱신하여 실시간 장애물 회피에 사용한다.

```text
┌────────────── Global Costmap ──────────────┐
│                                           │
│      ┌──── Local Costmap ────┐             │
│      │                       │             │
│      │        Robot          │             │
│      │          ●            │             │
│      └───────────────────────┘             │
│                                           │
│                                 Goal      │
└───────────────────────────────────────────┘
```

Local Costmap처럼 로봇을 따라 이동하는 지도 영역을 Rolling Window라고 한다.

### 14-3. 실제 YAML 설정 비교

| Parameter | Global Costmap | Local Costmap |
|---|---|---|
| global_frame | map | odom |
| robot_base_frame | base_link | base_link |
| update_frequency | 1.0Hz | 5.0Hz |
| publish_frequency | 1.0Hz | 2.0Hz |
| resolution | 0.05m | 0.05m |
| robot_radius | 0.22m | 0.22m |
| inflation_radius | 0.7m | 0.70m |
| cost_scaling_factor | 3.0 | 3.0 |
| rolling_window | 전체 지도 사용 | true |
| width, height | 지도 범위 | 3m × 3m |
| plugins | Static, Obstacle, Inflation | Voxel, Inflation |

위 값은 현재 `10_costmap/config/nav2_params.yaml`에 저장된 설정이다.

Local Costmap의 기준 Frame은 `base_link`가 아니라 `odom`이며, Rolling Window가 로봇의 위치에 따라 이동한다.

Global Costmap과 Local Costmap의 로봇 반경 및 Inflation 설정은 각각 다르게 조절할 수 있다.

예를 들어 Global Costmap에서는 비교적 보수적인 경로를 계획하도록 설정하고, Local Costmap에서는 실제 로봇의 크기와 주변 장애물 회피 성능을 고려할 수 있다.

다만 Local Costmap의 안전거리를 지나치게 줄이면 실제 충돌 위험이 증가할 수 있다.

---

## 15. 10_costmap 패키지

[10_costmap 패키지](./10_costmap/)

기존 Nav2의 설정 파일을 자체 패키지에서 관리하고 Costmap 및 Navigation 관련 Parameter를 변경하기 위해 구성하였다.

### 15-1. 패키지 구조

```text
10_costmap/
├── 10_costmap/
│   └── __init__.py
├── launch/
│   └── nav_bringup_costmap.launch.py
├── config/
│   └── nav2_params.yaml
├── resource/
├── package.xml
├── setup.cfg
└── setup.py
```

### 15-2. 원본 파일의 경로

이번 실습에서는 `nav2_bringup` 패키지의 Launch 파일과 Config 파일을 가져왔다.

**Bringup Launch 원본**

```text
/opt/ros/jazzy/share/nav2_bringup/launch/bringup_launch.py
```

복사 후:

```text
10_costmap/launch/nav_bringup_costmap.launch.py
```

**Nav2 Parameter 원본**

```text
/opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml
```

복사 후:

```text
10_costmap/config/nav2_params.yaml
```

| 파일 | 복사한 이유 |
|---|---|
| bringup_launch.py | 자체 Nav2 Parameter를 참조하도록 변경 |
| nav2_params.yaml | Costmap, Planner, Controller 등의 설정 관리 |

YAML 파일만 복사한 경우 기존 Bringup Launch에서는 시스템 패키지의 YAML을 계속 참조하게 된다.

따라서 두 파일을 함께 가져오고 Launch에서 참조하는 경로를 변경해야 한다.

### 15-3. 패키지 생성 및 파일 복사

```bash
cd ~/robot_navigation/colcon_ws/src

ros2 pkg create 10_costmap --build-type ament_python

cd 10_costmap
mkdir -p launch config
```

```bash
cp /opt/ros/jazzy/share/nav2_bringup/launch/bringup_launch.py \
    launch/nav_bringup_costmap.launch.py

cp /opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml \
    config/nav2_params.yaml
```

## 16. nav_bringup_costmap.launch.py

[nav_bringup_costmap.launch.py](./10_costmap/launch/nav_bringup_costmap.launch.py)

### 16-1. 패키지 경로 구분

```python
bringup_dir = get_package_share_directory('nav2_bringup')
bringup_dir2 = get_package_share_directory('10_costmap')

launch_dir = os.path.join(bringup_dir, 'launch')
```

| 변수 | 역할 |
|---|---|
| bringup_dir | 기존 nav2_bringup 패키지의 경로 |
| bringup_dir2 | 현재 10_costmap 패키지의 경로 |
| launch_dir | 시스템 Nav2 Launch 파일의 경로 |

기존 Navigation의 실행 구조는 유지하고 Parameter 파일의 참조 위치만 변경한다.

### 16-2. Parameter 파일 경로 변경

```python
declare_params_file_cmd = DeclareLaunchArgument(
    'params_file',
    default_value=os.path.join(
        bringup_dir2,
        'config',
        'nav2_params.yaml'
    ),
    description='Full path to the ROS2 parameters file to use for all launched nodes',
)
```

기존 시스템 패키지의 `params/nav2_params.yaml` 대신 현재 패키지의 `config/nav2_params.yaml`을 기본 설정 파일로 사용하도록 변경하였다.

### 16-3. 기존 Navigation Launch 활용

`nav_bringup_costmap.launch.py`에는 다음 시스템 Launch 파일을 포함하는 구조가 존재한다.

```text
/opt/ros/jazzy/share/nav2_bringup/launch/
├── slam_launch.py
├── localization_launch.py
└── navigation_launch.py
```

| Launch | 역할 |
|---|---|
| slam_launch.py | SLAM을 사용하는 실행 환경 구성 |
| localization_launch.py | 기존 지도 및 AMCL 기반 Localization |
| navigation_launch.py | Navigation 관련 Server 실행 |

이번 실습은 기존 지도를 사용하는 방식이므로 기본 설정에서는 Localization 및 Navigation Launch가 실행된다.

SLAM Toolbox를 이용하여 지도를 새롭게 작성하는 구조와는 구분된다.

### 16-4. 주요 Launch Argument

| Argument | 기본값 | 역할 |
|---|---|---|
| slam | False | SLAM 사용 여부 |
| use_localization | True | Localization 실행 여부 |
| map | 빈 문자열 | 지도 YAML 경로 |
| use_sim_time | false | 시뮬레이션 시간 사용 여부 |
| autostart | true | Lifecycle 자동 활성화 |
| use_composition | True | Component 기반 실행 여부 |
| params_file | 자체 YAML 경로 | Navigation 설정 파일 |

Gazebo 환경에서 실행할 경우 `use_sim_time:=true`를 전달한다.

### 16-5. 실행 파일 연결 관계

```text
nav_bringup_costmap.launch.py
├── 10_costmap/config/nav2_params.yaml
├── nav2_container
├── nav2_bringup/launch/
│   ├── localization_launch.py
│   │   ├── Map Server
│   │   └── AMCL
│   └── navigation_launch.py
│       ├── Planner Server
│       ├── Controller Server
│       ├── Behavior Server
│       └── BT Navigator
└── Lifecycle Manager 관련 실행 구조
```

Nav2의 알고리즘 자체를 새로 구현한 것이 아니라 기존 Nav2 패키지를 실행하면서 자체 설정 파일을 전달하도록 구성하였다.

## 17. nav2_params.yaml

[nav2_params.yaml](./10_costmap/config/nav2_params.yaml)

Nav2에서 사용하는 주요 설정들을 하나의 YAML 파일에서 관리한다.

```text
nav2_params.yaml
├── amcl
├── bt_navigator
├── controller_server
├── local_costmap
├── global_costmap
├── map_saver
├── planner_server
├── smoother_server
├── behavior_server
├── waypoint_follower
├── route_server
├── velocity_smoother
├── collision_monitor
├── docking_server
└── loopback_simulator
```

| 항목 | 역할 |
|---|---|
| amcl | 지도 기반 위치 추정 |
| bt_navigator | Behavior Tree 및 Navigation 관리 |
| controller_server | 경로 추종 및 속도 계산 |
| local_costmap | 로봇 주변의 비용 지도 |
| global_costmap | 전역 비용 지도 |
| planner_server | Global Path 생성 |
| smoother_server | 경로 평활화 |
| behavior_server | 회전, 후진 등의 행동 |
| velocity_smoother | 속도 및 가속도 명령 조절 |
| collision_monitor | 충돌 위험에 대한 추가적인 대응 |

이번 실습에서는 주로 Costmap, Planner Server, Controller Server 및 Behavior Tree 관련 설정을 살펴보았다.

## 18. Costmap Parameter Tuning

### 18-1. Robot Radius

Robot Radius는 Costmap에서 고려할 로봇의 반경이다.

강의에서는 TurtleBot3 Burger의 반경을 약 0.105m로 설명하였다.

현재 YAML의 설정값은 다음과 같다.

```yaml
robot_radius: 0.22
```

로봇의 실제 크기보다 크게 설정하면 안전거리를 추가로 확보할 수 있지만 물리적으로 통과 가능한 좁은 공간까지 통과하지 못한다고 판단할 수 있다.

```text
실제 로봇 크기       Costmap에서 고려하는 크기

      ○                       ◯
   r = 0.105m              r = 0.22m
```

강의 중에는 Robot Radius를 0.5m처럼 크게 설정하거나 0.105m에 가깝게 변경하여 Costmap이 어떻게 달라지는지 확인하였다.

현재 저장된 YAML의 Global 및 Local Costmap은 모두 0.22m로 설정되어 있다.

실제 로봇에 적용할 때에는 로봇의 외형 전체를 고려한 Footprint와 위치 추정 오차, 제어 성능 등을 함께 고려해야 한다.

### 18-2. Inflation Radius

장애물 주변에 비용을 부여하는 범위를 결정한다.

```yaml
inflation_layer:
  plugin: "nav2_costmap_2d::InflationLayer"
  cost_scaling_factor: 3.0
  inflation_radius: 0.7
```

| 설정 | 예상되는 영향 |
|---|---|
| Inflation Radius 증가 | 장애물 주변의 비용 부여 범위 증가 |
| Inflation Radius 감소 | 장애물 주변의 비용 부여 범위 감소 |
| 지나치게 큰 값 | 좁은 통로의 대부분에 높은 비용 부여 |
| 지나치게 작은 값 | 장애물과 가까운 경로를 선택할 가능성 증가 |

Inflation Radius를 크게 설정한다고 모든 팽창 영역이 통과 불가능한 공간이 되는 것은 아니다. 비용의 크기에 따라 경로 계획 및 제어에서 해당 영역을 피하려는 정도가 달라진다.

### 18-3. Cost Scaling Factor

장애물로부터 멀어질 때 Cost가 감소하는 정도를 결정한다.

| 설정 | 특징 |
|---|---|
| cost_scaling_factor 증가 | 장애물에서 멀어질수록 비용이 빠르게 감소 |
| cost_scaling_factor 감소 | 장애물에서 떨어져도 비교적 높은 비용 유지 |

Inflation Radius는 비용을 부여하는 범위를 결정하고 Cost Scaling Factor는 그 범위 안에서 비용이 감소하는 형태에 영향을 준다.

따라서 두 Parameter를 함께 고려해야 한다.

### 18-4. Resolution

```yaml
resolution: 0.05
```

현재 지도에서 하나의 Cell은 실제 공간의 5cm를 나타낸다.

Resolution을 0.01로 변경하면 장애물과 곡선 구조를 더 세밀하게 표현할 수 있지만 연산량과 메모리 사용량이 증가한다.

Local Costmap의 크기는 3m × 3m로 설정되어 있다.

| Resolution | Local Costmap 크기 | Cell 수 |
|---|---|---:|
| 0.05m | 60 × 60 | 3,600 |
| 0.01m | 300 × 300 | 90,000 |

Resolution을 0.05에서 0.01로 변경할 경우 동일한 범위에서 Cell 수는 25배 증가한다.

### 18-5. 실시간 Parameter 변경

설정값을 변경할 때마다 YAML을 수정하고 프로그램을 다시 실행하는 것은 번거롭기 때문에 지원되는 Parameter는 `ros2 param set`으로 변경하며 확인할 수 있다.

```bash
ros2 param get /global_costmap/global_costmap robot_radius
```

```bash
ros2 param set /global_costmap/global_costmap robot_radius 0.15
```

```bash
ros2 param set /global_costmap/global_costmap \
    inflation_layer.inflation_radius 0.4
```

```bash
ros2 param set /local_costmap/local_costmap \
    resolution 0.01
```

위 명령어는 실험을 위한 변경 예시이다.

모든 Parameter가 실행 중 변경 가능한 것은 아니므로 실제 변경 성공 여부와 Costmap 갱신 상태를 확인해야 한다.

최종적으로 사용할 설정값은 `nav2_params.yaml`에 직접 기록하여 재실행하거나 다른 개발 환경에서도 동일한 설정을 사용하도록 해야 한다.

### 18-6. Parameter Tuning 시 고려할 점

Parameter 변경의 목적은 단순히 로봇이 움직이도록 만드는 것이 아니다.

- 실제 통과 가능한 좁은 공간을 주행할 수 있는가?
- 벽 및 장애물과 충분한 거리를 유지하는가?
- 지도 해상도에 비해 불필요하게 많은 연산을 수행하지 않는가?
- Global Path와 Local Path의 차이가 지나치게 커지지 않는가?
- 동적인 장애물이 추가되었을 때 Costmap이 정상적으로 갱신되는가?

각 설정값을 선택한 이유와 변경 전후의 차이를 함께 기록해야 한다.

## 19. Costmap 실행 및 시각화

### 19-1. setup.py

[10_costmap/setup.py](./10_costmap/setup.py)

```python
from glob import glob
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
],
```

10번 패키지에는 별도의 모델 파일이 존재하지 않으므로 `models` 디렉토리에 대한 설치 설정은 사용하지 않는다.

### 19-2. 빌드

```bash
cd ~/robot_navigation/colcon_ws

colcon build --packages-select 9_navigation 10_costmap
source install/setup.bash
```

### 19-3. Gazebo 실행

```bash
export TURTLEBOT3_MODEL=burger

ros2 launch 9_navigation my_nav_world.launch.py
```

### 19-4. Custom Nav2 실행

```bash
ros2 launch 10_costmap nav_bringup_costmap.launch.py \
    map:=$HOME/robot_navigation/colcon_ws/map/custom_world.yaml \
    use_sim_time:=true \
    autostart:=true
```

기존 `nav2_bringup` 대신 직접 구성한 `10_costmap` 패키지를 실행한다.

### 19-5. RViz2 Costmap 설정

현재 저장소에는 다음 RViz2 설정 파일이 포함되어 있다.

- [example.rviz](./example.rviz)
- [example_costmap.rviz](./example_costmap.rviz)

`example_costmap.rviz`는 기존 지도 및 로봇 모델 외에 Costmap과 Trajectory를 확인하기 위한 Display가 추가된 설정이다.

```bash
rviz2 -d ~/.rviz2/example_costmap.rviz
```

위 명령어를 사용하려면 해당 위치에 저장한 설정 파일이 존재해야 한다.

저장소의 RViz2 파일을 직접 실행할 때에는 실제 다운로드 경로를 지정한다.

| Display | Topic |
|---|---|
| Global Costmap | /global_costmap/costmap |
| Global Static Layer | /global_costmap/static_layer |
| Global Obstacle Layer | /global_costmap/obstacle_layer |
| Global Footprint | /global_costmap/published_footprint |
| Local Costmap | /local_costmap/costmap |
| Local Voxel Layer | /local_costmap/voxel_layer |
| Local Footprint | /local_costmap/published_footprint |
| Clearing Endpoints | /local_costmap/clearing_endpoints |

![Costmap Practice](./costmap.png)

RViz2의 Color Scheme을 Costmap으로 변경하면 비용의 분포를 확인하기 편리하다.

Global Costmap과 Local Costmap을 함께 표시하고 Alpha를 조절하여 두 지도의 차이를 확인할 수 있다.

---

## 20. Global Planner와 Global Path

Global Planner는 Global Costmap을 기반으로 출발 위치부터 목적지까지의 전체 경로를 계획한다.

생성된 전체 경로를 Global Path라고 한다.

```text
Start
  ● ──────────┐
              │
         ███  │
         ███  │
              └────────── ● Goal
```

Global Planner의 목적은 단순히 이동 거리가 짧은 경로를 찾는 것이 아니라 Costmap의 비용을 고려한 경로를 생성하는 것이다.

## 21. Dijkstra와 A* 알고리즘

### 21-1. Dijkstra

출발점에서 현재 위치까지 이동하는 데 발생한 누적 비용을 기준으로 탐색한다.

**f(n) = g(n)**

g(n)은 출발점부터 Node n까지의 누적 비용이다.

비용이 낮은 Node부터 탐색하며 목적지까지의 최소 비용 경로를 찾는다.

Dijkstra는 모든 Edge의 비용이 동일한 경우 BFS와 유사하게 탐색할 수 있지만, 일반적으로 가중치가 존재하는 그래프에서 누적 비용을 기준으로 탐색한다는 차이가 있다.

### 21-2. A*

Dijkstra의 누적 비용에 목표 지점까지 남은 예상 비용인 Heuristic을 추가한다.

**f(n) = g(n) + h(n)**

| 항목 | 의미 |
|---|---|
| g(n) | 출발점부터 현재 Node까지의 누적 비용 |
| h(n) | 현재 Node에서 목표까지의 예상 비용 |
| f(n) | 탐색의 우선순위를 결정하는 비용 |

Heuristic을 이용하여 목적지에 가까워지는 방향을 우선적으로 탐색할 수 있다.

### 21-3. Heuristic

**Manhattan Distance**

**h(n) = |x_goal - x| + |y_goal - y|**

격자의 상하좌우 이동 거리를 표현하기에 적합하다.

**Euclidean Distance**

**h(n) = √((x_goal - x)² + (y_goal - y)²)**

두 위치 사이의 직선거리를 나타낸다.

| 구분 | Dijkstra | A* |
|---|---|---|
| 평가 기준 | g(n) | g(n) + h(n) |
| 목표 방향 활용 | X | O |
| 탐색 범위 | 상대적으로 넓을 수 있음 | Heuristic에 따라 감소 가능 |
| 최적 경로 | 음이 아닌 비용에서 보장 | 적절한 Heuristic 및 탐색 조건에서 보장 |

A*가 Dijkstra보다 항상 덜 최적화된 경로를 생성하는 것은 아니다.

Heuristic과 탐색 조건이 적절하다면 최적 경로를 유지하면서 탐색량을 줄일 수 있다.

### 21-4. 실제 Navfn Planner 설정

현재 `nav2_params.yaml`의 Planner Server는 다음과 같이 설정되어 있다.

```yaml
planner_server:
  ros__parameters:
    expected_planner_frequency: 20.0
    planner_plugins: ["GridBased"]
    costmap_update_timeout: 1.0

    GridBased:
      plugin: "nav2_navfn_planner::NavfnPlanner"
      tolerance: 0.5
      use_astar: false
      allow_unknown: true
```

| Parameter | 역할 |
|---|---|
| plugin | 사용할 Global Planner |
| use_astar | Dijkstra 또는 A* 선택 |
| tolerance | 목표 지점 주변의 허용 범위 |
| allow_unknown | Unknown 영역을 경로 탐색에 허용할지 여부 |
| expected_planner_frequency | 기대하는 Planner 실행 빈도 관련 설정 |

```yaml
use_astar: false
```

현재 설정에서는 Dijkstra 방식을 사용한다.

```yaml
use_astar: true
```

A*를 사용하려면 해당 값을 변경한다.

`allow_unknown`은 true로 설정되어 있으므로 현재 Navfn 설정에서는 Unknown 영역을 탐색할 수 있다. 따라서 Unknown 영역이 항상 탐색에서 제외된다고 볼 수는 없다.

`expected_planner_frequency: 20.0`은 실제 Global Path가 반드시 20Hz로 재계획된다는 의미가 아니다. 실제 재계획 요청 주기는 Behavior Tree 등의 실행 구조에 영향을 받는다.

강의에서는 Dijkstra와 A*의 원리를 학습하였지만 별도의 Python 알고리즘 비교 실습은 진행하지 않았다.

## 22. Frontier Exploration

기존 Navigation은 작성된 지도를 기반으로 목표 지점까지 이동하는 방식이다.

하지만 아직 관측하지 않은 환경에서는 이동 가능한 공간인지 장애물이 존재하는지 알 수 없다.

Frontier Exploration은 알려진 빈 공간과 Unknown 영역이 만나는 경계를 이용하여 미관측 환경을 탐색하는 방법이다.

```text
Known Free Space │ Unknown Space
                 │
      Robot      │ ? ? ? ? ?
        ●        │ ? ? ? ? ?
                 │ ? ? ? ? ?
                 ↑
              Frontier
```

Frontier를 목표 지점으로 설정하고 해당 위치까지 Navigation을 수행하면 새로운 환경을 관측할 수 있다.

```text
Current Map
    ↓
Frontier Detection
    ↓
Frontier Candidate Selection
    ↓
Navigation
    ↓
New Observation
    ↓
Map Update
    ↓
Repeat
```

Frontier 후보를 선택할 때에는 다음과 같은 요소를 고려할 수 있다.

- 현재 로봇 위치와의 거리
- Frontier까지 이동하는 비용
- 해당 위치에서 추가로 관측할 수 있는 공간
- 장애물 및 이동 가능 여부

가장 가까운 Frontier를 선택하는 것이 항상 가장 효율적인 탐색을 의미하지는 않는다.

![Exploration](./Exploration.png)

이번 수업에서는 Frontier Exploration의 개념을 학습하였으며 별도의 Exploration Node 구현은 진행하지 않았다.

## 23. Local Planner와 Local Path

Global Path는 목표 지점까지의 전체 이동 경로를 제공한다.

하지만 실제 주행 중에는 센서에서 새롭게 관측한 장애물이나 로봇의 움직임을 함께 고려해야 한다.

Local Planner 또는 Local Controller는 Global Path를 추종하기 위한 주행 방법을 계산하고 실제 로봇의 선속도와 각속도를 결정한다.

```text
Global Path
    ↓
Local Costmap
    ↓
Local Controller
    ↓
Local Trajectory 및 Velocity Command
    ↓
Robot Movement
```

| 구분 | Global Planner | Local Controller |
|---|---|---|
| 주요 입력 | Global Costmap | Local Costmap, Global Path |
| 목적 | 전체 이동 경로 계획 | 실제 주행 명령 생성 |
| 범위 | 출발점부터 목적지 | 로봇 주변 및 일정 예측 범위 |
| 실행 | 경로 계획 및 재계획 | 비교적 높은 주기의 제어 |
| 결과 | Global Path | Trajectory 및 Velocity Command |

동적인 장애물이 발생하면 Local Controller는 기존 Global Path를 그대로 따라가지 않고 주변 상황에 맞게 다른 주행 궤적을 선택할 수 있다.

필요한 경우 Global Planner에서도 새로운 경로를 생성한다.

## 24. Trajectory 시각화

RViz2에서 Global Path와 Local Controller가 선택한 Trajectory를 함께 표시할 수 있다.

| Topic | 역할 |
|---|---|
| /plan | Global Planner가 생성한 경로 |
| /transformed_global_plan | Controller에서 사용하는 변환된 경로 |
| /optimal_trajectory | MPPI가 선택한 주행 궤적 |

![Trajectory](./trajectory.png)

Global Path와 실제 제어에 사용되는 Trajectory를 비교하면 로봇이 장애물을 회피하거나 후진을 선택하는 이유를 확인하는 데 도움이 된다.

다만 현재 저장된 `example_costmap.rviz`에는 Path Display 두 개가 모두 `/transformed_global_plan`을 참조하고 있다.

강의에서 설명한 세 가지 경로를 각각 구분하여 확인하려면 그중 하나를 `/plan`으로 변경해야 한다.

또한 ParticleCloud의 Reliability가 Reliable로 저장되어 있으므로 표시되지 않는 경우 Best Effort로 변경하여 확인한다.

## 25. Waypoint와 Lookahead

### 25-1. Waypoint

지도에서 생성한 경로는 연속적인 곡선처럼 보이지만 실제로는 여러 개의 Pose 또는 Waypoint로 구성된다.

```text
P0 ●──● P1
          \
           ● P2
              \
               ●──● P4
               P3
```

이러한 Waypoint를 실제 로봇이 부드럽게 추종할 수 있도록 제어 명령으로 변환해야 한다.

### 25-2. Lookahead

Lookahead는 로봇 바로 앞에 존재하는 Waypoint만 바라보는 대신 경로상 일정 거리만큼 앞에 존재하는 지점을 추종 대상으로 선택하는 방식이다.

```text
Robot
  ●──○──○──○──◎──○──○
             Lookahead Point
```

기본적인 과정은 다음과 같다.

1. 로봇의 현재 Pose를 확인한다.
2. 경로에서 로봇과 가까운 Waypoint를 찾는다.
3. 일정 거리만큼 앞의 Waypoint를 선택한다.
4. 선택한 지점을 로봇 좌표계로 변환한다.
5. 곡률을 계산하고 주행 명령을 생성한다.

### 25-3. 곡률 계산

Lookahead를 이용한 경로 추종 방법의 예로 Pure Pursuit 방식의 곡률 계산을 살펴보았다.

로봇의 중심을 원점으로 설정하고 로봇이 바라보는 방향을 X축으로 설정한다.

```text
             Y
             ↑
             │       ● Lookahead Point (x, y)
             │     ╱
             │   ╱
Robot        │ ╱
  ●──────────┴────────────────→ X
```

Lookahead Point의 로봇 기준 좌표가 (x, y)일 때 곡률은 다음과 같이 계산할 수 있다.

**κ = 2y / (x² + y²)**

| 곡률 | 의미 |
|---|---|
| κ > 0 | 좌측 방향으로 회전 |
| κ = 0 | 직진 |
| κ < 0 | 우측 방향으로 회전 |

곡률의 단위는 1/m이다.

### 25-4. 선속도와 각속도

계산한 곡률과 선속도를 이용하여 각속도를 구할 수 있다.

**ω = v × κ**

- v: 선속도(m/s)
- ω: 각속도(rad/s)
- κ: 곡률(1/m)

선속도를 일정하게 설정한 경우 곡률에 따라 각속도를 변경하여 곡선 형태의 주행을 수행할 수 있다.

### 25-5. Differential Drive

선속도와 각속도를 실제 좌우 바퀴의 속도로 변환한다.

**v_R = v + ωL/2**

**v_L = v - ωL/2**

| 변수 | 의미 |
|---|---|
| v_R | 우측 바퀴의 선속도 |
| v_L | 좌측 바퀴의 선속도 |
| v | 로봇 중심의 선속도 |
| ω | 로봇의 각속도 |
| L | 좌우 바퀴 사이의 거리 |

바퀴의 각속도가 필요한 경우 바퀴의 선속도를 반경으로 나누어 계산할 수 있다.

**ω_R = v_R / r**

**ω_L = v_L / r**

ROS 2에서 사용하는 Twist의 선속도와 각속도를 실제 MCU의 좌우 모터 제어에 활용하기 위해 이러한 변환이 필요하다.

### 25-6. Lookahead Distance의 한계

| 설정 | 문제점 |
|---|---|
| 너무 짧은 경우 | 작은 방향 변화에 과민하게 반응하여 진동이나 지그재그 주행 발생 가능 |
| 너무 긴 경우 | 급격한 코너에서 경로를 가로지르거나 장애물과 가까워질 가능성 |

특히 U자 형태의 경로에서는 지나치게 먼 Waypoint를 바라보면 원래의 경로를 따라가지 않고 코너를 가로지르려 할 수 있다.

이를 보완하기 위해 곡률, 이동 속도 및 목표 지점의 방향 등을 고려하여 Lookahead Distance를 조절하는 방식도 사용할 수 있다.

이번에 실제 Nav2에서 사용한 Controller는 MPPI이며, 위 Pure Pursuit 수식은 경로 추종과 차동 구동의 원리를 이해하기 위한 이론 내용이다.

---

## 26. Local Controller 알고리즘

### 26-1. DWA(Dynamic Window Approach)

로봇이 현재 속도와 가속도 제한을 고려했을 때 실행 가능한 선속도와 각속도 조합을 생성한다.

```text
현재 Robot State
       ↓
(v, ω) 후보 생성
       ↓
후보별 Trajectory 예측
       ↓
충돌 여부 및 경로 평가
       ↓
Velocity Command 선택
```

비교적 짧은 시간 범위의 주행 후보를 평가하기 때문에 복잡한 환경에서 Local Minimum 문제가 발생할 수 있다.

### 26-2. DWB

DWA의 개념을 기반으로 여러 평가 기준을 이용하여 주행 궤적을 평가하는 Nav2 Controller이다.

후보 Trajectory에 대한 Critic 점수를 계산하여 적절한 주행 명령을 선택한다.

### 26-3. TEB(Timed Elastic Band)

경로상의 Pose와 시간 간격을 최적화하여 장애물 회피, 주행 시간, 로봇의 운동학적 제약 등을 함께 고려하는 방법이다.

기존 경로를 탄성을 가진 Band와 유사한 형태로 생각하여 장애물 및 이동 제약을 고려한 궤적을 생성한다.

### 26-4. MPPI(Model Predictive Path Integral)

여러 제어 입력에 Noise를 추가하여 미래의 주행 궤적들을 예측하고 각 궤적의 비용을 평가하는 방식이다.

예측한 궤적의 비용을 이용하여 제어 입력을 갱신하고 실제 주행에 필요한 명령을 결정한다.

| 구분 | DWA / DWB | TEB | MPPI |
|---|---|---|---|
| 방식 | 속도 후보 및 궤적 평가 | 경로 및 시간 최적화 | 확률적 제어 입력 샘플링 |
| 주요 고려 사항 | 속도 제약, 장애물, 경로 | 장애물, 시간, 운동학 | 예측 모델, 제약, 비용 함수 |
| 특징 | 비교적 단순한 후보 평가 | 비선형 최적화 | 여러 미래 궤적 예측 |
| 한계 | Local Minimum 가능성 | 최적화 연산량 | 샘플 수에 따른 연산량 |

이번 실습에서는 MPPI Controller를 사용한다.

## 27. MPPI Controller

### 27-1. 동작 원리

MPPI는 현재 로봇의 상태와 기존 제어 입력을 기준으로 여러 제어 입력 시퀀스를 생성한다.

각 시퀀스에 Noise를 추가하고 로봇의 Motion Model을 이용하여 미래 궤적을 예측한다.

```text
Current Robot State
          ↓
Control Input Sampling
          ↓
Noise 추가
          ↓
Motion Model 기반 미래 궤적 예측
          ↓
Critic을 이용한 Cost 평가
          ↓
비용에 따른 제어 입력 갱신
          ↓
Velocity Command
          ↓
다음 제어 주기에서 반복
```

단순히 하나의 최저 비용 궤적을 선택하는 개념을 넘어, 여러 샘플의 비용에 따른 가중치를 이용해 제어 입력을 갱신하는 방식이다.

### 27-2. 실제 MPPI 설정

현재 `nav2_params.yaml`의 Controller Plugin은 다음과 같다.

```yaml
controller_server:
  ros__parameters:
    controller_frequency: 20.0
    controller_plugins: ["FollowPath"]

    FollowPath:
      plugin: "nav2_mppi_controller::MPPIController"
      time_steps: 56
      model_dt: 0.05
      batch_size: 2000
      motion_model: "DiffDrive"
      iteration_count: 1
      visualize: true
      regenerate_noises: true
```

| Parameter | 설정값 | 역할 |
|---|---:|---|
| controller_frequency | 20.0Hz | Controller 실행 주기 |
| time_steps | 56 | 미래 예측 단계 수 |
| model_dt | 0.05초 | 각 예측 단계의 시간 간격 |
| batch_size | 2000 | 샘플링하는 제어 시퀀스 수 |
| motion_model | DiffDrive | 차동 구동 로봇 모델 |
| iteration_count | 1 | 제어 갱신 과정의 반복 설정 |
| visualize | true | 예측 궤적 시각화 |
| regenerate_noises | true | Noise 재생성 |

### 27-3. 미래 예측 시간

**Prediction Horizon = time_steps × model_dt**

**56 × 0.05 = 2.8초**

현재 MPPI는 약 2.8초 범위의 미래 궤적을 예측하도록 설정되어 있다.

Controller의 실행 주기인 20Hz는 약 0.05초마다 새로운 제어 명령을 계산하도록 설정한 값이다.

미래 예측 시간과 실제 제어 실행 주기는 서로 다른 개념이다.

### 27-4. 속도 및 Noise 설정

```yaml
vx_max: 0.5
vx_min: -0.35
wz_max: 1.9

vx_std: 0.2
vy_std: 0.2
wz_std: 0.4
```

| Parameter | 역할 |
|---|---|
| vx_max | 최대 전진 선속도 |
| vx_min | 후진 선속도 하한 |
| wz_max | 최대 각속도 |
| vx_std | X축 속도 샘플링 Noise |
| vy_std | Y축 속도 샘플링 Noise 설정 |
| wz_std | 각속도 샘플링 Noise |

현재 Motion Model은 `DiffDrive`이므로 횡방향으로 직접 이동할 수 없는 차동 구동 로봇의 운동 특성을 고려한다.

최대 속도를 변경할 때에는 MPPI 설정뿐 아니라 Velocity Smoother 및 실제 로봇의 구동 성능도 함께 고려해야 한다.

## 28. MPPI Critic

MPPI에서는 여러 Critic을 이용하여 예측한 주행 궤적의 비용을 평가한다.

각 Critic은 로봇의 물리적 제약, 장애물 회피, 경로 추종, 목적지 접근 등 서로 다른 요소를 평가한다.

### 28-1. 현재 사용 중인 Critic

| Critic | 역할 | cost_weight | cost_power |
|---|---|---:|---:|
| ConstraintCritic | 로봇의 운동 제약 및 속도 범위 고려 | 4.0 | 1 |
| CostCritic | Costmap 기반 장애물 비용 평가 | 3.81 | 1 |
| GoalCritic | 목표 위치에 접근하도록 평가 | 5.0 | 1 |
| GoalAngleCritic | 목표 지점에서의 방향 평가 | 3.0 | 1 |
| PathAlignCritic | Global Path와의 정렬 및 일치 정도 평가 | 14.0 | 1 |
| PathFollowCritic | Global Path를 따라 진행하도록 평가 | 5.0 | 1 |
| PathAngleCritic | 경로상 목표 방향과 로봇의 방향 평가 | 2.0 | 1 |
| PreferForwardCritic | 전진 방향의 주행 선호 | 5.0 | 1 |

위 값은 현재 저장소에 존재하는 YAML의 실제 설정값이며, 수업 이후 성능을 최적화한 결과값은 아니다.

### 28-2. Cost Weight와 Cost Power

`cost_weight`는 해당 Critic이 전체 비용 평가에 미치는 영향의 크기를 조절한다.

`cost_power`는 비용 항에 대한 거듭제곱을 이용해 높은 비용에 더 큰 Penalty를 부여하는 데 사용된다.

개념적으로 다음과 같은 형태로 이해할 수 있다.

**Total Cost = Σ Critic Cost**

각 Critic의 세부 비용 계산 방식은 서로 다르므로 모든 Critic이 완전히 동일한 수식을 사용한다고 볼 수는 없다.

Weight를 증가시키면 해당 평가 기준의 영향이 커질 수 있으며, Power를 증가시키면 비용 차이에 대한 반응이 더 민감해질 수 있다.

### 28-3. CostCritic

```yaml
CostCritic:
  enabled: true
  cost_power: 1
  cost_weight: 3.81
  near_collision_cost: 253
  critical_cost: 300.0
  consider_footprint: false
  collision_cost: 1000000.0
  near_goal_distance: 1.0
  trajectory_point_step: 2
```

Costmap을 이용하여 장애물에 접근하거나 충돌 위험이 있는 궤적의 비용을 평가한다.

다른 Critic의 경로 추종 비용과 함께 고려되므로 CostCritic의 Weight만 높인다고 모든 주행 문제가 해결되는 것은 아니다.

### 28-4. PathAlignCritic

```yaml
PathAlignCritic:
  enabled: true
  cost_power: 1
  cost_weight: 14.0
  max_path_occupancy_ratio: 0.05
  trajectory_point_step: 4
  threshold_to_consider: 0.5
  offset_from_furthest: 20
  use_path_orientations: false
```

예측한 궤적이 Global Path와 얼마나 잘 정렬되는지 평가한다.

경로와의 일치 정도가 중요하지만 지나치게 강하게 설정하면 새로운 장애물을 피하기 위한 경로 이탈이 불리하게 평가될 수 있다.

### 28-5. PathFollowCritic

```yaml
PathFollowCritic:
  enabled: true
  cost_power: 1
  cost_weight: 5.0
  offset_from_furthest: 5
  threshold_to_consider: 1.4
```

Global Path를 따라 진행할 수 있도록 미래 궤적을 평가한다.

PathAlignCritic이 경로와의 정렬 정도를 고려한다면 PathFollowCritic은 경로를 따라 앞으로 진행하는 행동을 유도하는 데 관련된다.

### 28-6. PathAngleCritic

```yaml
PathAngleCritic:
  enabled: true
  cost_power: 1
  cost_weight: 2.0
  offset_from_furthest: 4
  threshold_to_consider: 0.5
  max_angle_to_furthest: 1.0
  mode: 0
```

경로상 목표 지점의 방향과 로봇의 방향 관계를 고려한다.

`offset_from_furthest`는 경로상의 진행 위치를 기준으로 추가로 참조할 Path Point의 Index와 관련된다.

단순히 일정한 미터 단위의 Lookahead Distance와 동일한 값은 아니다.

### 28-7. Critic 사이의 상호작용

각 Critic은 독립적으로 최종 주행 명령을 결정하지 않는다.

여러 Critic의 비용이 함께 고려되므로 특정 주행 현상에는 여러 Parameter가 동시에 영향을 줄 수 있다.

| 발생 가능한 현상 | 함께 고려할 Critic |
|---|---|
| 벽과 지나치게 가까운 주행 | CostCritic, PathAlignCritic |
| Global Path에서 과도하게 벗어나는 주행 | PathAlignCritic, PathFollowCritic |
| 코너에서 부자연스러운 방향 전환 | PathAngleCritic, PathAlignCritic |
| 불필요한 후진 | PreferForwardCritic, GoalAngleCritic |
| 목적지 도착 이후 방향 불일치 | GoalAngleCritic, GoalCritic |
| 목적지까지 진행하지 못하는 상황 | GoalCritic, PathFollowCritic, CostCritic |

예를 들어 PathAlignCritic의 Weight를 높이면 기존 Global Path에 가까운 궤적을 선호할 수 있다.

하지만 기존 경로에 새로운 장애물이 생긴 경우에는 CostCritic에서 평가하는 장애물 비용도 충분히 반영되어야 한다.

따라서 특정 Critic 하나의 값을 최대한 높이는 것보다 서로 다른 Critic 사이의 관계를 고려하여 설정해야 한다.

## 29. Parameter Tuning 방향

최종 프로젝트에서 Parameter를 변경할 때에는 수치 자체보다 해당 수치를 선택한 이유를 설명하는 것이 중요하다.

| 구분 | 주요 Parameter | 고려할 요소 |
|---|---|---|
| 로봇 크기 | robot_radius, footprint | 실제 물리적 외형과 안전 여유 |
| 장애물 안전거리 | inflation_radius | 통로 폭, 충돌 위험 |
| Cost 감소 형태 | cost_scaling_factor | 장애물과의 거리 선호 |
| 지도 정밀도 | resolution | 센서 성능 및 연산량 |
| Global Planner | use_astar | 경로 탐색 방식 및 처리 성능 |
| MPPI 예측 | time_steps, model_dt | 미래 예측 범위 |
| MPPI Sampling | batch_size | 계산량 및 탐색하는 후보 수 |
| MPPI Critic | cost_weight, cost_power | 평가 기준 사이의 균형 |
| 속도 제어 | vx_max, wz_max | 로봇의 실제 운동 성능 |

Parameter Tuning은 다음과 같은 과정으로 진행할 수 있다.

```text
기본 설정으로 주행
       ↓
발생한 문제 확인
       ↓
관련 Parameter 선정
       ↓
설정 변경
       ↓
동일한 조건에서 재실험
       ↓
변경 전후 결과 비교
       ↓
변경 이유 및 최종값 기록
```

이번 실습에서는 설정 파일의 구조 및 Parameter 변경 방법을 학습하였다.

현재 저장소의 YAML 값은 실습 종료 시 저장된 값이며 별도의 반복 실험을 통해 최적화가 완료된 값은 아니다.

---

## 30. Finite State Machine

FSM(Finite State Machine)은 여러 State와 State 사이의 Transition으로 행동을 표현하는 방식이다.

이전 장애물 회피 실습에서 작성한 `simple_yaw_oa.py`와 `simple_escape.py`에서도 State Machine의 개념을 사용하였다.

```text
MOVE
  │
  │ 전방 장애물 감지
  ▼
TURN
  │
  │ 회전 완료
  ▼
MOVE
```

코너 탈출과 같은 추가 행동이 필요하면 Reverse 또는 Recovery 관련 State를 추가할 수 있다.

State의 수가 적은 경우에는 행동 구조를 이해하고 구현하기 편하다.

하지만 다양한 조건과 예외 상황이 추가되면 State 사이의 Transition이 많아지고 코드의 복잡성이 증가한다.

복잡한 로봇의 행동을 관리하기 위해 Behavior Tree를 사용할 수 있다.

## 31. Behavior Tree

Behavior Tree는 로봇의 조건 판단과 행동을 Tree 구조로 표현하는 방식이다.

```text
Root
 └── Control Node
     ├── Condition
     └── Action
```

Nav2에서는 BT Navigator가 Behavior Tree를 이용하여 경로 계획, 주행 제어, Recovery Action 등의 실행을 관리한다.

### 31-1. 주요 용어

| 용어 | 의미 |
|---|---|
| Root | Tree의 시작 Node |
| Parent | 하위 Node를 가지는 Node |
| Child | Parent에 연결된 하위 Node |
| Leaf | 가장 끝에 위치한 실행 Node |
| Branch | Node 사이의 연결 |
| Blackboard | Node 사이에서 데이터를 공유하기 위한 저장 공간 |
| Tick | Tree의 실행 및 상태 확인 단위 |

Blackboard에는 목표 Pose, 생성된 경로, 오류 코드 등 여러 Node에서 함께 사용하는 데이터를 저장할 수 있다.

### 31-2. Node 실행 결과

| Status | 의미 |
|---|---|
| SUCCESS | 작업 성공 |
| FAILURE | 작업 실패 |
| RUNNING | 작업 진행 중 |

각 Node의 실행 결과는 Parent로 전달된다.

Parent는 Child의 결과에 따라 다음 Child를 실행하거나 자신의 결과를 반환한다.

### 31-3. Behavior Tree와 FSM 비교

| 구분 | FSM | Behavior Tree |
|---|---|---|
| 구조 | State와 Transition | Tree |
| 행동 관리 | 현재 State와 전이 조건 | Child의 실행 결과 |
| 예외 처리 | State 및 전이 추가 | Recovery 및 Control Node 활용 |
| 재사용 | State 구현 방식에 따라 다름 | Subtree 및 Node 단위 재사용 가능 |
| 복잡한 행동 | 전이 관계 증가 가능 | 행동을 계층적으로 관리 가능 |

Behavior Tree도 복잡한 시스템에서는 설계가 어려워질 수 있지만 행동과 조건을 계층적으로 구분하여 관리할 수 있다는 장점이 있다.

## 32. Behavior Tree Node의 종류

### 32-1. Execution Node

Tree의 가장 끝에서 실제 행동을 수행하거나 조건을 확인한다.

| Node | 역할 |
|---|---|
| Action | 실제 행동 실행 |
| Condition | 특정 조건 만족 여부 확인 |

예를 들어 경로 계산, 회전, 후진, 목표 도달 여부 확인 등의 작업을 수행할 수 있다.

### 32-2. Decorator

하나의 Child를 가지며 Child의 실행 결과나 반복 방식 등을 변경한다.

| Decorator | 역할 |
|---|---|
| Inverter | SUCCESS와 FAILURE 반전 |
| Repeat | 지정한 횟수 또는 조건에 따라 반복 |
| Retry | 실패한 작업을 재시도 |
| ForceSuccess | 작업 종료 결과를 SUCCESS로 처리 |
| ForceFailure | 작업 종료 결과를 FAILURE로 처리 |

실제 Node 이름과 동작은 사용하는 Behavior Tree 라이브러리의 구현을 기준으로 확인한다.

### 32-3. Sequence

Child를 왼쪽부터 순서대로 실행한다.

```text
Sequence (→)
├── Condition A
├── Action B
└── Action C
```

- 모든 Child가 SUCCESS이면 SUCCESS
- Child 중 하나가 FAILURE이면 FAILURE
- 실행 중인 Child가 RUNNING이면 RUNNING

여러 행동을 순서대로 수행하는 데 사용한다.

### 32-4. Fallback(Selector)

Child를 순서대로 실행하면서 성공 가능한 행동을 찾는다.

```text
Fallback (?)
├── Action A
├── Action B
└── Action C
```

- Child 중 하나가 SUCCESS이면 SUCCESS
- 모든 Child가 FAILURE이면 FAILURE
- 실행 중인 Child가 RUNNING이면 RUNNING

한 행동이 실패했을 때 다른 대체 행동을 선택할 수 있다.

### 32-5. Parallel

여러 Child의 상태를 함께 관리한다.

설정한 성공 및 실패 기준에 따라 Parent의 결과가 결정된다.

Parallel을 사용한다고 모든 Child가 반드시 별도의 Thread에서 실행되는 것은 아니다.

## 33. Nav2의 주요 Behavior Tree Control Node

### 33-1. ReactiveFallback

일반적인 Fallback과 달리 새로운 Tick에서 이전 조건과 우선순위가 높은 Child를 다시 확인할 수 있다.

```text
ReactiveFallback
├── 긴급 상황에 대한 행동
└── 일반 주행 행동
```

일반 주행이 RUNNING 상태더라도 새로운 상황이 발생하면 이를 다시 판단할 수 있도록 구성한다.

### 33-2. ReactiveSequence

새로운 Tick에서 앞쪽 Child의 조건을 다시 확인한다.

```text
ReactiveSequence
├── 주행 가능 여부 확인
├── 안전 조건 확인
└── Navigation
```

앞쪽 조건이 만족되지 않으면 현재 진행 중인 행동을 중단하고 새로운 상황에 대응할 수 있다.

### 33-3. PipelineSequence

앞쪽 작업과 이후 작업을 함께 관리하는 데 사용한다.

```text
PipelineSequence
├── Global Path 계산 및 갱신
└── Path 추종
```

일반적인 Sequence와 달리 이후 작업이 진행 중인 상태에서도 앞쪽 작업을 다시 Tick할 수 있는 구조이다.

Navigation에서 경로를 추종하면서 필요에 따라 Global Path를 다시 계산하는 구조를 구성할 수 있다.

### 33-4. RecoveryNode

Main Action과 Recovery Action의 두 Child로 구성된다.

```text
RecoveryNode
├── Main Action
└── Recovery Action
```

```text
Main Action
     │
     ├── SUCCESS → 종료
     │
     └── FAILURE
             ↓
       Recovery Action
             │
             ├── SUCCESS → Main Action 재시도
             │
             └── FAILURE → 최종 실패
```

설정한 재시도 횟수를 초과하면 최종 실패로 종료한다.

Navigation 중 경로 계획이나 제어에 실패했을 때 회복 행동을 수행한 뒤 Navigation을 다시 시도하는 데 활용된다.

### 33-5. RoundRobin

여러 Child를 순환하며 실행할 수 있도록 관리하는 Control Node이다.

```text
RoundRobin
├── Costmap Clearing
├── Spin
├── Wait
└── BackUp
```

한 번의 Recovery Action에만 의존하지 않고 이전 실행 상태를 고려하여 다음 회복 행동을 시도하는 구조에 활용할 수 있다.

실제 동작 및 반환 조건은 Nav2의 RoundRobin 구현을 기준으로 확인해야 한다.

## 34. Nav2 Recovery Action

Navigation 중 다음과 같은 상황이 발생할 수 있다.

- 초기 Pose 설정 오류
- Localization 실패
- 장애물로 인해 경로가 막힌 경우
- Global Path 생성 실패
- Local Controller의 경로 추종 실패
- 좁은 공간에서 이동하지 못하는 경우

현재 YAML의 Behavior Server에는 다음 Plugin이 등록되어 있다.

```yaml
behavior_plugins: [
  "spin",
  "backup",
  "drive_on_heading",
  "assisted_teleop",
  "wait"
]
```

| Behavior | 역할 |
|---|---|
| Spin | 제자리 회전 |
| BackUp | 후진 |
| DriveOnHeading | 지정한 방향으로 이동 |
| AssistedTeleop | 보조 원격 제어 |
| Wait | 일정 시간 대기 |

회전을 통해 주변 환경을 다른 방향에서 관측할 수 있으며 후진을 통해 장애물과의 거리를 확보할 수 있다.

다만 회전이나 후진을 수행한다고 Localization 실패가 반드시 해결되는 것은 아니다.

또한 Behavior Server에 Plugin이 등록되어 있다고 모든 행동이 현재 Behavior Tree에서 사용되는 것은 아니다. 실제 XML에서 해당 행동을 호출하는 구조가 존재해야 한다.

Behavior Tree에서는 Main Action과 Recovery Action의 관계를 설계하고 각 실패 상황에 적절한 행동을 연결하는 것이 중요하다.

이러한 Recovery 구조를 수정하는 실습은 별도의 Project #2에서 진행한다.

[Project #2 - Behavior Tree 기반 Navigation Recovery 개선](../Project%232/README.md)

---

## 35. 전체 실습 패키지 연결 관계

```mermaid
flowchart TD
    A["9_navigation<br/>my_nav_world.launch.py"]
    B["6_gazebo<br/>custom_world.world"]
    C["spawn_my_burger_edit.launch.py"]
    D["9_navigation<br/>model.sdf"]
    E["9_navigation<br/>Bridge YAML"]
    F["Gazebo TurtleBot3"]
    G["10_costmap<br/>nav_bringup_costmap.launch.py"]
    H["nav2_params.yaml"]
    I["Map Server & AMCL"]
    J["BT Navigator"]
    K["Planner Server"]
    L["MPPI Controller"]
    M["Behavior Server"]
    N["ROS-Gazebo Bridge"]
    O["RViz2"]

    A --> B
    A --> C
    C --> D
    C --> E
    D --> F
    E --> N

    G --> H
    G --> I
    G --> J

    J --> K
    J --> L
    J --> M

    F --> N
    N -->|"/scan"| I
    N -->|"센서 및 TF"| K
    N -->|"센서 및 TF"| L
    K -->|"Global Path"| L
    L -->|"/cmd_vel 제어 흐름"| N
    M -->|"Behavior 제어 흐름"| N
    N --> F

    I --> O
    K --> O
    L --> O
```

실제 속도 명령은 Velocity Smoother와 Collision Monitor 등의 추가적인 구성 요소를 거칠 수 있으며, 위 그림에서는 전체적인 연결 관계를 중심으로 표현하였다.

### 35-1. 패키지별 역할

| Package | 역할 |
|---|---|
| 6_gazebo | Custom World 제공 |
| 8_custom_config | 기존 Custom SLAM 실행 환경 |
| 9_navigation | Nav2와 호환되는 Gazebo 및 Bridge 구성 |
| 10_costmap | Nav2 Parameter 관리 및 Navigation 실행 |

8번 패키지는 기존 SLAM 실습을 위한 실행 환경이고 9번과 10번 패키지는 이번 Navigation 실습을 위한 환경이다.

모든 패키지가 하나의 Launch에서 함께 실행되는 구조는 아니다.

Navigation 실습에서는 9번 패키지로 Gazebo를 실행한 뒤 10번 패키지로 자체 설정을 사용하는 Nav2를 실행한다.

## 36. 수정한 파일의 원본 경로 정리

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
```

| 원본 파일 | 최종 활용 |
|---|---|
| turtlebot3_world.launch.py | 9_navigation의 my_nav_world.launch.py |
| spawn_turtlebot3.launch.py | 9_navigation의 spawn_my_burger_edit.launch.py |
| turtlebot3_burger_bridge.yaml | Twist 기반 Bridge 설정으로 변경 |
| turtlebot3_burger 모델 | 자체 패키지의 로봇 모델 관리 |

### Nav2 Bringup

```text
/opt/ros/jazzy/share/nav2_bringup/
├── launch/
│   └── bringup_launch.py
└── params/
    └── nav2_params.yaml
```

| 원본 파일 | 최종 활용 |
|---|---|
| bringup_launch.py | 10_costmap의 nav_bringup_costmap.launch.py |
| nav2_params.yaml | 자체 Costmap, Planner, Controller 설정 관리 |

기존 시스템의 Launch 파일을 기반으로 실행 구조를 구성하되 수정이 필요한 설정 파일은 자체 패키지에서 관리하도록 참조 경로를 변경하였다.

## 37. 실습 파일 정리

```text
.
├── 8_custom_config/
├── 9_navigation/
├── 10_costmap/
├── map/
│   ├── custom_world.pgm
│   ├── custom_world.yaml
│   ├── world_map.pgm
│   ├── world_map.yaml
│   ├── world_map_0.1.pgm
│   └── world_map_0.1.yaml
├── example.rviz
├── example_costmap.rviz
├── Exploration.png
├── Nav2_practice.png
├── costmap.png
├── trajectory.png
└── README.md
```

| 파일 | 내용 |
|---|---|
| example.rviz | 기본 SLAM 시각화 설정 |
| example_costmap.rviz | Navigation, Costmap 및 Trajectory 시각화 설정 |
| Nav2_practice.png | Navigation 실습 자료 |
| costmap.png | Costmap 실습 자료 |
| trajectory.png | 경로 및 Trajectory 관련 실습 자료 |
| Exploration.png | Exploration 관련 자료 |

## 38. 실습 과정에서 확인한 문제 및 개선 사항

### 38-1. Message Type 확인

Topic 이름이 동일하더라도 Message Type이 다르면 Node 사이의 통신이 이루어지지 않는다.

이번 Navigation 문제는 `/cmd_vel`의 Twist와 TwistStamped 불일치를 확인하고 자체 Bridge 설정을 변경하여 대응하였다.

### 38-2. Launch 참조 경로

파일을 복사하고 setup.py에 등록하더라도 실제 Launch에서 해당 파일을 참조하지 않으면 변경한 설정이 적용되지 않는다.

이번 실습에서는 9번 패키지의 Model 및 Bridge 설정, 10번 패키지의 Nav2 Parameter 파일을 자체 패키지에서 참조하도록 변경하였다.

### 38-3. 기존 SLAM 실행 환경과의 호환성

8번 패키지의 Spawn Launch는 시스템 Bridge를 참조하고 9번 패키지는 자체 Twist Bridge를 참조한다.

각각의 환경에 맞는 주행 Node 및 Message Type을 사용해야 한다.

기존 `custom_slam.launch.py`에 남아 있는 `simple_escape.py` 실행 명령어도 실제 `3_lidar/setup.py`의 Entry Point인 `simple_escape`와 일치하는지 확인할 필요가 있다.

### 38-4. RViz2 설정

현재 저장한 RViz2 설정 중 일부는 강의에서 설명한 설정과 차이가 있다.

ParticleCloud의 QoS, 기본 Map의 Durability 및 Path Display의 Topic을 확인하고 필요에 따라 변경한 뒤 다시 저장해야 한다.

### 38-5. Parameter 변경 및 검증

실시간 Parameter 변경은 설정값의 영향을 확인하는 데 편리하지만 변경한 값을 YAML 파일에 저장하지 않으면 재실행 이후 유지되지 않을 수 있다.

현재 GitHub에 저장된 Costmap과 MPPI 설정은 실습 단계의 설정이며 최종적으로 최적화된 값은 아니다.

동일한 환경에서 반복적으로 실험하며 주행 성능과 안전성을 함께 비교할 필요가 있다.

### 38-6. Behavior Tree 적용 범위

이번 수업에서는 Behavior Tree의 구조와 Recovery Action을 학습하였다.

현재 `nav2_params.yaml`에는 자체 Behavior Tree XML을 참조하는 설정이 추가되어 있지 않으며 11번 BT 패키지도 아직 작성하지 않았다.

Behavior Tree의 수정 및 적용은 Project #2에서 별도로 진행한다.

## 39. 학습 내용 정리

이전 실습에서는 SLAM을 이용하여 지도를 작성하고 로봇의 위치를 추정하는 과정을 학습하였다.

이번 실습에서는 작성된 지도와 위치 정보를 바탕으로 실제 목적지까지 이동하는 Navigation을 다루었다.

Nav2를 실행하는 과정에서 Topic 이름이 같더라도 Message Type이 다르면 로봇의 주행 명령이 전달되지 않는다는 문제를 확인하였다.

이를 해결하기 위해 기존 ROS-Gazebo Bridge 설정을 자체 패키지로 가져오고 Twist Message를 사용하도록 변경하였다.

또한 Occupancy Grid Map만으로는 로봇의 크기와 장애물 사이의 안전거리를 충분히 고려할 수 없기 때문에 Costmap을 사용한다는 점을 이해하였다.

Global Planner는 전체 경로를 계획하고 Local Controller는 주변 환경과 로봇의 운동 특성을 고려하여 실제 속도 명령을 계산한다.

MPPI에서는 여러 미래 궤적을 예측하고 Critic을 이용하여 비용을 평가한다. 각 Critic의 설정은 서로 영향을 주므로 단순히 하나의 Weight를 변경하기보다 주행 현상과 관련된 여러 평가 기준을 함께 고려해야 한다.

마지막으로 복잡한 Navigation 과정에서 발생하는 예외 상황을 관리하기 위한 Behavior Tree와 Recovery Action을 학습하였다.

단순한 자율주행 구현에서 나아가 로봇의 물리적 특성, 센서 정보, 경로 계획, 제어, 실패 대응을 하나의 시스템으로 연결하는 과정의 중요성을 확인하였다.

