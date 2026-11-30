# [3주차 - 11/29] TF 좌표 변환 실습, SLAM 및 Localization


## 학습 내용

- Static TF와 Dynamic TF 구현
- TF Broadcaster, Listener 및 Buffer
- RViz2의 Fixed Frame에 따른 좌표계 변화
- LaserScan 데이터의 좌표 변환
- LiDAR 포인트 누적 및 시각화
- SLAM의 필요성과 Input/Output
- SLAM Toolbox를 이용한 지도 작성
- Odometry와 Localization의 차이
- Differential Drive와 Wheel Odometry
- LiDAR Odometry와 Scan Matching
- ICP(Iterative Closest Point)
- Bayesian Estimation과 Kalman Filter
- Monte Carlo Estimation
- Particle Filter와 Resampling
- AMCL(Adaptive Monte Carlo Localization)

## 1. TF(Transform) 복습

지난 강의에서는 로봇과 센서의 좌표계 관계를 관리하기 위해 TF를 사용한다는 것을 학습했다.

TF는 두 좌표계 사이의 Translation과 Rotation을 나타낸다.

| 구분 | 의미 |
|---|---|
| Translation | X, Y, Z축 방향의 위치 차이 |
| Rotation | 두 좌표계 사이의 회전 관계 |
| Parent Frame | 기준이 되는 좌표계 |
| Child Frame | Parent Frame을 기준으로 정의되는 좌표계 |

로봇 몸체에 LiDAR와 IMU가 장착되어 있다면 각 센서의 위치와 방향을 로봇 몸체를 기준으로 정의할 수 있다.

```text
base_link
 ├── LiDAR
 └── IMU
```

실제 로봇에서는 센서의 장착 위치와 방향을 측정하여 각 Frame 사이의 관계를 설정해야 한다.

### 1-1. Static TF와 Dynamic TF

| 구분 | Static TF | Dynamic TF |
|---|---|---|
| 좌표 관계 | 고정 | 시간에 따라 변화 |
| 방송 방식 | 초기 설정 시 방송 | 주기적으로 방송 |
| Topic | `/tf_static` | `/tf` |
| 사용 클래스 | `StaticTransformBroadcaster` | `TransformBroadcaster` |
| 예시 | 로봇 몸체와 LiDAR | odom과 로봇 몸체 |

Static TF는 센서와 로봇 몸체처럼 상대적인 위치가 변하지 않는 좌표계 관계에 사용한다.

Dynamic TF는 로봇의 이동에 따라 계속 변화하는 좌표계 관계에 사용한다.

## 2. Static TF Broadcaster

### 2-1. 가상 좌표계 구성

이번 실습에서는 실제 로봇이나 Gazebo를 실행하지 않고 가상의 로봇과 센서 Frame을 직접 정의한다.

```text
hello_base_link
 ├── hello_laser
 └── hello_imu
```

각 Frame의 Translation은 다음과 같이 설정한다.

| Child Frame | X | Y | Z |
|---|---:|---:|---:|
| hello_laser | 0.2 | 0.3 | 1.0 |
| hello_imu | 0.0 | 0.0 | -1.0 |

두 센서 모두 로봇 몸체에 대해 상대적인 회전이 없는 것으로 설정한다.

**Quaternion = (0, 0, 0, 1)**

LiDAR는 로봇 몸체에서 X축 방향으로 0.2m, Y축 방향으로 0.3m, Z축 방향으로 1.0m 떨어진 위치에 존재한다.

IMU는 로봇 몸체보다 Z축 방향으로 1.0m 아래에 존재한다.

```text
              hello_laser
                   ●
                   │
                   │ Z = 1.0
                   │
hello_base_link    ●
                   │
                   │ Z = -1.0
                   │
                   ●
               hello_imu
```

### 2-2. StaticTransformBroadcaster

고정된 좌표계 관계를 방송하기 위해 다음 클래스를 사용한다.

```python
from geometry_msgs.msg import TransformStamped
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
```

Broadcaster 객체를 생성한다.

```python
self.broadcaster = StaticTransformBroadcaster(self)
```

`TransformStamped` 객체를 생성하고 Parent Frame과 Child Frame을 설정한다.

```python
tf = TransformStamped()

tf.header.stamp = self.get_clock().now().to_msg()
tf.header.frame_id = 'hello_base_link'
tf.child_frame_id = 'hello_laser'
```

Translation을 설정한다.

```python
tf.transform.translation.x = 0.2
tf.transform.translation.y = 0.3
tf.transform.translation.z = 1.0
```

Rotation을 Quaternion으로 설정한다.

```python
tf.transform.rotation.x = 0.0
tf.transform.rotation.y = 0.0
tf.transform.rotation.z = 0.0
tf.transform.rotation.w = 1.0
```

설정한 Transform을 방송한다.

```python
self.broadcaster.sendTransform(tf)
```

일반적인 Publisher에서는 `publish()`를 사용하지만 TF Broadcaster에서는 `sendTransform()`을 사용한다.

Static TF는 좌표계 관계가 고정되어 있으므로 이번 실습에서는 클래스의 `__init__()`에서 방송하도록 구성한다.

## 3. TF Listener

### 3-1. Listener와 Buffer

Broadcaster가 좌표계 사이의 관계를 방송하면 Listener는 해당 정보를 수신한다.

Listener에서 수신한 TF 정보는 Buffer에 저장되며, 필요한 좌표 변환을 수행할 때 사용한다.

```text
TF Broadcaster
       │
       │ Transform
       ↓
TF Listener
       ↓
TF Buffer
       ↓
좌표계 관계 조회 및 좌표 변환
```

| 구성 요소 | 역할 |
|---|---|
| Broadcaster | 좌표계 사이의 관계 방송 |
| Listener | 방송된 TF 정보 수신 |
| Buffer | 수신한 TF 정보를 저장하고 조회 |
| Transform | 특정 좌표계의 데이터를 다른 좌표계로 변환 |

Buffer는 여러 좌표계의 관계를 기록하는 공간으로 이해할 수 있다. 필요한 순간에 Buffer를 조회하면 현재 좌표가 다른 Frame에서는 어떤 값으로 표현되는지 계산할 수 있다.

### 3-2. Listener 초기화

```python
from tf2_ros import Buffer, TransformListener

self.tf_buffer = Buffer()
self.tf_listener = TransformListener(
    self.tf_buffer,
    self
)
```

TF를 주기적으로 확인하려는 경우 Timer를 사용할 수 있다.

```python
self.timer = self.create_timer(
    0.5,
    self.lookup_tf
)
```

### 3-3. PointStamped

특정 좌표계에서 정의된 점을 다른 좌표계로 변환하기 위해 `PointStamped` Message를 사용한다.

```text
geometry_msgs/msg/PointStamped
├── header
│   ├── stamp
│   └── frame_id
└── point
    ├── x
    ├── y
    └── z
```

단순히 X, Y, Z 값만으로는 실제 공간에서 점의 위치를 알 수 없다.

같은 좌표값이라도 기준 Frame에 따라 실제 공간에서의 위치가 달라지기 때문이다.

따라서 좌표를 표현할 때는 다음 두 가지 정보가 필요하다.

- 점의 좌표값(X, Y, Z)
- 좌표값의 기준이 되는 Frame

### 3-4. PointStamped 좌표 변환

`hello_base_link`의 원점에 존재하는 점을 생성한다.

```python
from geometry_msgs.msg import PointStamped
import tf2_geometry_msgs

point = PointStamped()

point.header.frame_id = 'hello_base_link'

point.point.x = 0.0
point.point.y = 0.0
point.point.z = 0.0
```

이 점을 `hello_laser` 기준 좌표로 변환한다.

```python
transformed_point = self.tf_buffer.transform(
    point,
    'hello_laser'
)
```

변환 방향은 다음과 같다.

```text
Source Frame : hello_base_link
Target Frame : hello_laser
```

앞서 정의한 LiDAR의 위치는 로봇 몸체 기준 (0.2, 0.3, 1.0)이다.

반대로 LiDAR를 원점으로 설정했을 때 로봇 몸체는 반대 방향에 존재한다.

**변환 전 좌표 = (0.0, 0.0, 0.0)**

**변환 후 좌표 = (-0.2, -0.3, -1.0)**

같은 물리적인 점이라도 어느 좌표계를 기준으로 표현하는지에 따라 좌표값이 달라진다.

실제 구현에서는 TF 정보가 아직 Buffer에 존재하지 않는 경우를 고려하여 예외 처리도 필요하다.

## 4. Dynamic TF Broadcaster

### 4-1. Dynamic TF 구성

Static TF에서는 로봇 몸체와 센서 사이의 고정된 관계를 정의했다.

이번에는 로봇이 이동하는 상황을 가정하고 `hello_odom`과 `hello_base_link` 사이의 관계를 주기적으로 변경한다.

```text
hello_odom
 └── hello_base_link
      ├── hello_laser
      └── hello_imu
```

Dynamic TF를 구현하기 위해 `TransformBroadcaster`를 사용한다.

```python
from tf2_ros import TransformBroadcaster

self.broadcaster = TransformBroadcaster(self)
```

### 4-2. 원형 이동 구현

로봇의 위치가 원형으로 변화하도록 X축과 Y축의 위치를 sin, cos 함수로 계산한다.

원형 경로를 표현하는 기본적인 식은 다음과 같다.

**x = r × cos(θ)**

**y = r × sin(θ)**

- r: 원의 반지름
- θ: 현재 각도
- x, y: 로봇의 위치

반지름을 1m로 설정하면 각도에 따라 X축과 Y축의 좌표가 -1과 1 사이에서 변화한다.

```text
                 Y
                 ↑
             ● ● ● ●
           ●         ●
           ●  odom   ●
           ●         ●
             ● ● ● ●
                 └────────→ X
```

위 식을 이용하면 실제 모터를 움직이지 않고도 TF를 통해 로봇이 원형 경로를 이동하는 상황을 표현할 수 있다.

### 4-3. Timer와 TF 갱신

Dynamic TF는 좌표계 관계가 계속 변화하므로 Timer를 이용하여 주기적으로 방송한다.

```python
self.timer = self.create_timer(
    0.1,
    self.publish_tf
)
```

**Frequency = 1 / Period**

**1 / 0.1 = 10Hz**

따라서 0.1초마다 TF를 방송하면 초당 10회 좌표계 관계를 갱신한다.

실습 원리를 나타낸 코드는 다음과 같다.

```python
import math

def publish_tf(self):

    tf = TransformStamped()

    tf.header.stamp = self.get_clock().now().to_msg()
    tf.header.frame_id = 'hello_odom'
    tf.child_frame_id = 'hello_base_link'

    tf.transform.translation.x = math.cos(self.angle)
    tf.transform.translation.y = math.sin(self.angle)
    tf.transform.translation.z = 0.0

    tf.transform.rotation.w = 1.0

    self.broadcaster.sendTransform(tf)

    self.angle += 0.05
```

위 코드에서는 위치만 원형으로 변경하고 로봇의 Orientation은 변경하지 않는다.

원형으로 위치가 이동하는 것과 로봇 자체가 회전하는 것은 서로 다른 개념이다.

## 5. RViz2의 Fixed Frame

### 5-1. Fixed Frame의 의미

RViz2의 Fixed Frame은 전체 데이터를 어느 좌표계를 기준으로 시각화할지 설정하는 항목이다.

같은 TF 데이터를 사용하더라도 Fixed Frame에 따라 화면에 표시되는 움직임이 달라진다.

RViz2를 실행한다.

```bash
rviz2
```

이번 실습에서는 실제 로봇 모델을 사용하지 않으므로 RobotModel 대신 TF Display를 추가한다.

```text
Add → TF
Global Options → Fixed Frame
```

### 5-2. base_link를 기준으로 시각화

Fixed Frame을 `hello_base_link`로 설정하면 로봇 몸체가 RViz2의 기준 원점이 된다.

로봇은 화면 중앙에 고정되어 있고, 로봇의 움직임에 따라 `hello_odom`의 상대적인 위치가 변화하는 것처럼 보인다.

```text
Fixed Frame : hello_base_link

          odom
            ↘
      ┌───────────┐
      │   Robot   │
      └───────────┘
```

### 5-3. odom을 기준으로 시각화

Fixed Frame을 `hello_odom`으로 변경하면 Odometry의 기준 좌표계가 화면의 원점이 된다.

이 경우 로봇이 원형 경로를 따라 이동하는 모습을 확인할 수 있다.

| Fixed Frame | 시각화 결과 |
|---|---|
| `hello_base_link` | 로봇이 고정되고 odom의 상대 위치가 변화 |
| `hello_odom` | odom이 고정되고 로봇이 이동 |
| `map` | 지도 기준으로 로봇의 위치 및 움직임 확인 |

일반적인 로봇 주행이나 SLAM 실습에서는 `odom` 또는 `map`을 Fixed Frame으로 사용하면 로봇의 이동을 확인하기 편하다.

## 6. LaserScan 데이터의 좌표 변환

### 6-1. 거리 데이터와 좌표의 차이

LiDAR의 `ranges`에는 각 방향에서 측정한 거리값이 저장된다.

```text
ranges = [1.0, 1.414, 1.0, ...]
```

이 값은 센서에서 장애물까지의 거리이며 X, Y 좌표가 아니다.

거리 정보를 공간상의 점으로 표현하려면 각 측정값에 해당하는 각도를 알아야 한다.

### 6-2. 측정 각도 계산

LaserScan Message에 포함된 다음 정보를 사용한다.

| Field | 역할 |
|---|---|
| `angle_min` | 첫 번째 측정점의 각도 |
| `angle_max` | 마지막 측정점의 각도 |
| `angle_increment` | 측정점 사이의 각도 간격 |
| `ranges` | 거리값 배열 |
| `header.frame_id` | 거리 측정의 기준 Frame |
| `header.stamp` | 측정 시간 |

i번째 측정값의 각도는 다음과 같다.

**θᵢ = angle_min + i × angle_increment**

LiDAR마다 측정점의 개수와 각도 간격이 다르므로 항상 360개의 거리 데이터가 들어온다고 가정해서는 안 된다.

Message에 포함된 정보를 활용하면 서로 다른 LiDAR에도 동일한 계산 방식을 적용할 수 있다.

### 6-3. Polar Coordinate와 Cartesian Coordinate

LiDAR의 거리와 각도는 극좌표(Polar Coordinate) 형태로 해석할 수 있다.

이를 직교좌표(Cartesian Coordinate)로 변환한다.

```text
Y
↑
│           ● Obstacle
│          /│
│         / │ y
│      r /  │
│       / θ │
│ LiDAR ────┘
│         x
└────────────────→ X
```

**x = r × cos(θ)**

**y = r × sin(θ)**

**z = 0**

2D LiDAR는 하나의 평면에서 측정하므로 LiDAR 자체의 좌표계에서는 Z값을 0으로 설정한다.

다른 좌표계로 변환하면 센서의 설치 높이나 기울기에 따라 Z값이 달라질 수 있다.

### 6-4. 가상 LaserScan 실습

이번 실습에서는 실제 LiDAR 대신 가상의 LaserScan 데이터를 사용한다.

측정점의 개수와 각도 간격을 미리 설정하지 않고 Message에 포함된 정보를 통해 확인한다.

```bash
ros2 topic echo /scan
```

강의에서 사용한 가상 LaserScan은 약 45° 간격의 거리 데이터를 포함하고 있으며 총 8개의 점을 이용하여 정사각형 형태를 표현한다.

```text
●────────●────────●
│                 │
│                 │
●       LiDAR     ●
│                 │
│                 │
●────────●────────●
```

거리와 각도를 이용하여 각 점의 좌표를 계산한 뒤 TF를 통해 원하는 기준 Frame으로 변환한다.

### 6-5. LaserScan Callback

기존 TF Listener에서는 Timer를 이용하여 일정 주기로 좌표 변환을 수행했다.

하지만 이번 실습에서는 LiDAR 데이터가 수신되는 순간 좌표를 계산하면 되므로 Subscriber Callback을 사용한다.

```text
LaserScan 수신
       ↓
scan_callback() 실행
       ↓
거리 및 각도 확인
       ↓
X, Y 좌표 계산
       ↓
PointStamped 생성
       ↓
TF 좌표 변환
       ↓
변환된 좌표 출력
```

```python
self.subscription = self.create_subscription(
    LaserScan,
    '/scan',
    self.scan_callback,
    qos_profile_sensor_data
)
```

Timer를 별도로 사용하지 않고 센서 데이터가 수신될 때마다 변환 작업을 수행한다.

### 6-6. 좌표 변환 코드

```python
def scan_callback(self, msg):

    for i, distance in enumerate(msg.ranges):

        angle = (
            msg.angle_min
            + i * msg.angle_increment
        )

        if not math.isfinite(distance):
            continue

        if not msg.range_min <= distance <= msg.range_max:
            continue

        point = PointStamped()
        point.header = msg.header

        point.point.x = distance * math.cos(angle)
        point.point.y = distance * math.sin(angle)
        point.point.z = 0.0

        transformed_point = self.tf_buffer.transform(
            point,
            'hello_base_link'
        )

        self.get_logger().info(
            f'[{i}] '
            f'x: {transformed_point.point.x:.2f}, '
            f'y: {transformed_point.point.y:.2f}, '
            f'z: {transformed_point.point.z:.2f}'
        )
```

코드에서 중요한 부분은 다음과 같다.

- `enumerate()`: 각 거리값과 배열의 Index를 함께 확인
- `angle_min`, `angle_increment`: 해당 측정점의 각도 계산
- `math.isfinite()`: inf, nan 등 유효하지 않은 값 제외
- `point.header = msg.header`: LaserScan의 기준 좌표계와 측정 시간 유지
- `transform()`: PointStamped를 원하는 좌표계 기준으로 변환

위 코드는 좌표 변환의 핵심 구조를 나타낸 예시이며, Import와 TF 예외 처리 등은 생략했다.

### 6-7. Callback을 구분하는 이유

ROS 2에서는 특정 함수가 언제 실행되는지 파악하는 것이 중요하다.

| Callback | 실행 조건 |
|---|---|
| Timer Callback | 설정한 시간이 경과했을 때 |
| Subscription Callback | Topic의 Message를 수신했을 때 |
| Service Callback | Client의 요청을 수신했을 때 |

이번 실습에서는 LaserScan을 수신한 후 좌표 변환을 수행해야 한다.

따라서 별도의 Timer에서 좌표 변환을 수행하기보다는 `scan_callback()` 내부에서 거리값 처리와 좌표 변환을 함께 진행하는 방식이 적합하다.

## 7. LiDAR Mapper

### 7-1. LiDAR Scan 누적

지금까지는 현재 시점에서 측정한 LiDAR 데이터를 시각화했다.

로봇이 이동하면 LiDAR 자체의 좌표계도 함께 이동하기 때문에 각 측정점의 상대적인 좌표가 달라진다.

서로 다른 위치에서 측정한 데이터를 누적하려면 공통 좌표계로 변환해야 한다.

```text
LaserScan
    ↓
LiDAR Frame 기준 좌표 계산
    ↓
TF를 이용한 odom Frame 변환
    ↓
변환된 점 저장
    ↓
이전 측정점과 함께 누적
    ↓
RViz2 시각화
```

이번 실습에서는 `odom` Frame을 공통 좌표계로 사용한다.

### 7-2. LiDAR Scan과 누적 데이터의 차이

| 구분 | LaserScan | LiDAR Mapper |
|---|---|---|
| 데이터 | 현재 스캔 | 여러 시점의 스캔 |
| 기준 좌표계 | LiDAR Frame | odom Frame |
| 이전 데이터 | 기본적으로 유지하지 않음 | 변환 후 저장 |
| 시각화 | 현재 보이는 환경 | 이동하며 측정한 환경 |

LaserScan은 로봇이 현재 위치에서 관측하고 있는 정보를 나타낸다.

LiDAR Mapper는 여러 위치에서 얻은 측정점을 공통 좌표계에 변환하여 누적한다.

### 7-3. Marker와 MarkerArray

저장한 좌표들을 RViz2에서 표시하기 위해 `visualization_msgs`를 사용한다.

```python
from visualization_msgs.msg import Marker, MarkerArray
```

- `Marker`: 점, 선, 화살표 등의 시각화 객체 정의
- `MarkerArray`: 여러 Marker를 배열 형태로 전달

Marker에는 다음과 같은 정보를 설정할 수 있다.

| Field | 의미 |
|---|---|
| `header.frame_id` | 기준 좌표계 |
| `id` | Marker 식별 번호 |
| `type` | 시각화 객체의 종류 |
| `pose` | 위치 및 방향 |
| `scale` | 객체의 크기 |
| `color` | 객체의 색상 |

실습에서는 최대 2,000개의 점을 시각화하도록 구성했다.

### 7-4. LiDAR Mapper 데이터 처리

기존 LaserScan 좌표 변환 코드에서 Target Frame을 `odom`으로 변경한다.

```python
transformed_point = self.tf_buffer.transform(
    point,
    'odom'
)
```

변환된 좌표를 리스트에 저장한다.

```python
self.points.append([
    transformed_point.point.x,
    transformed_point.point.y,
    transformed_point.point.z
])
```

저장한 점들을 MarkerArray로 구성하여 발행한다.

전체 구조는 다음과 같다.

```text
/scan
   ↓
LiDAR Mapper Node
   ├── 거리 및 각도 계산
   ├── PointStamped 생성
   ├── odom 기준 좌표 변환
   ├── 좌표 저장
   └── MarkerArray 발행
              ↓
         /lidar_points
              ↓
            RViz2
```

`/lidar_points`는 실습의 데이터 흐름을 나타내기 위한 Topic 이름 예시이다.

### 7-5. Gazebo 및 RViz2 실습

TurtleBot3 World를 실행한다.

```bash
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

RViz2를 실행한다.

```bash
rviz2
```

RViz2 설정은 다음과 같다.

| Display | 설정 |
|---|---|
| Fixed Frame | `odom` |
| RobotModel | `/robot_description` |
| LaserScan | `/scan` |
| MarkerArray | LiDAR Mapper가 발행하는 Topic |
| LaserScan Color Transformer | FlatColor |
| LaserScan Size | 약 0.03 |

기존 장애물 회피 및 탈출 알고리즘을 실행하여 로봇이 주변 환경을 이동하도록 한다.

로봇이 이동하는 동안 현재 LaserScan과 이전에 저장한 점들을 함께 확인할 수 있다.

현재 LaserScan과 누적된 점을 서로 다른 색상으로 표시하면 두 데이터의 차이를 확인하기 편하다.

### 7-6. LiDAR Mapper의 한계

LiDAR Mapper는 센서에서 측정한 점들을 공통 좌표계로 변환하여 저장하는 방식이다.

하지만 다음과 같은 문제가 존재한다.

- Odometry 오차가 누적되면 점들의 위치도 함께 틀어진다.
- LiDAR의 측정 Noise가 그대로 누적된다.
- 동일한 벽을 여러 번 측정하면 점이 중복될 수 있다.
- 로봇의 위치를 별도로 보정하지 않는다.
- 공간의 점유 여부를 판단하는 지도 정보가 생성되는 것은 아니다.

```text
Odometry Error
       ↓
잘못된 로봇 위치 추정
       ↓
잘못된 LiDAR 좌표 변환
       ↓
누적된 환경 데이터 왜곡
```

따라서 단순히 LiDAR 데이터를 누적하는 것만으로 정확한 지도를 작성하기는 어렵다.

이 문제를 해결하기 위해 로봇의 위치 추정과 지도 작성을 함께 수행하는 SLAM을 사용한다.

## 8. SLAM(Simultaneous Localization and Mapping)

### 8-1. SLAM의 정의

SLAM은 로봇이 주변 환경의 지도를 작성하면서 동시에 자신의 위치와 방향을 추정하는 기술이다.

- Simultaneous: 동시에 수행
- Localization: 위치 및 방향 추정
- Mapping: 지도 작성

로봇이 목적지까지 이동하려면 주변 환경의 구조뿐 아니라 지도상에서 자신이 어디에 있는지도 알아야 한다.

따라서 SLAM은 자율주행 파이프라인의 Perception 단계에서 중요한 역할을 한다.

### 8-2. SLAM이 필요한 이유

Localization을 수행하려면 로봇의 센서 측정값을 비교할 지도가 필요하다.

반대로 Mapping을 수행하려면 센서 데이터를 지도상의 올바른 위치에 배치하기 위해 로봇의 현재 위치를 알아야 한다.

```text
Localization
     │
     │ 로봇의 위치 정보
     ↓
Mapping
     │
     │ 주변 환경의 지도
     ↓
Localization
```

| 작업 | 필요한 정보 |
|---|---|
| Localization | 주변 환경의 지도 |
| Mapping | 로봇의 현재 위치 및 방향 |

두 작업이 서로의 결과를 필요로 한다는 점에서 닭과 달걀 문제(Chicken and Egg Problem)라고 설명할 수 있다.

SLAM은 위치 추정과 지도 작성을 함께 수행하면서 서로의 오차를 줄이는 방식으로 이 문제를 해결한다.

### 8-3. Odometry와 Localization

Odometry는 로봇의 이동량을 누적하여 위치를 추정하는 방법이다.

하지만 로봇이 이동을 시작한 위치가 지도상의 어느 지점인지 알지 못하면 지도 기준 위치를 정확하게 판단할 수 없다.

또한 실제 로봇에서는 다음과 같은 오차가 발생한다.

- Encoder 측정 오차
- 바퀴의 미끄러짐(Wheel Slip)
- 불규칙한 바닥
- 장애물에 의한 바퀴의 헛돎
- IMU 및 LiDAR의 측정 Noise

이러한 오차는 이동 거리가 증가할수록 누적될 수 있다.

Localization은 센서로 관측한 환경과 지도 정보를 비교하여 로봇의 위치를 추정하고 보정하는 과정이다.

| 구분 | Odometry | Localization |
|---|---|---|
| 기준 | 초기 위치 및 상대 이동량 | 지도 |
| 주요 목적 | 이동량 추정 | 지도상의 Pose 추정 |
| 오차 | 이동에 따라 누적 가능 | 환경 관측을 통해 보정 가능 |
| 대표적인 방법 | Wheel Odometry, LiDAR Odometry | Scan-to-Map Matching, AMCL |

Odometry가 로봇이 얼마나 이동했는지를 추정한다면 Localization은 지도상에서 로봇이 어디에 있는지를 추정한다.

### 8-4. SLAM의 Input과 Output

SLAM에서는 여러 센서의 측정값을 입력으로 사용할 수 있다.

| Input | 정보 |
|---|---|
| LiDAR | 주변 환경의 거리 및 구조 |
| Camera | 이미지 및 시각적 특징 |
| Encoder | 바퀴의 이동량 |
| IMU | 가속도 및 각속도 |
| GNSS | 실외 위치 정보 |

SLAM의 주요 Output은 두 가지이다.

- Map: 주변 환경의 지도
- Robot Pose: 로봇의 위치 및 방향

```text
LiDAR ──────┐
            │
Encoder ────┼──→ SLAM ──┬──→ Map
            │            │
IMU ────────┘            └──→ Robot Pose
```

2D 평면에서 로봇의 Pose는 다음과 같이 표현할 수 있다.

**Robot Pose = (x, y, θ)**

이번 실습에서는 LiDAR와 Encoder 기반 Odometry를 이용한 2D LiDAR SLAM을 중심으로 다룬다.

### 8-5. SLAM의 종류

| 구분 | 주요 센서 | 특징 |
|---|---|---|
| LiDAR SLAM | LiDAR | 거리 및 공간 구조를 이용한 위치 추정 |
| Visual SLAM | Camera | 이미지 및 시각적 특징을 이용한 위치 추정 |

어떤 센서를 중심으로 사용하는지에 따라 SLAM의 구현 방식과 처리하는 데이터가 달라진다.

SLAM의 지도 표현 방식도 목적에 따라 달라질 수 있다.

- 2D Map
- 3D Point Cloud Map
- Mesh Map
- Topological Map

Topological Map은 공간을 노드로 표현하고 각 공간 사이의 연결 관계를 그래프 형태로 관리하는 지도이다.

## 9. SLAM Toolbox 실습

### 9-1. 시뮬레이션 실행

TurtleBot3 World를 실행한다.

```bash
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

새로운 터미널에서 RViz2를 실행한다.

```bash
rviz2
```

다음 Display를 추가한다.

- RobotModel
- LaserScan
- TF
- Map

SLAM을 실행하기 전에는 아직 `/map` Topic이 생성되지 않을 수 있다.

### 9-2. SLAM Toolbox 실행

```bash
ros2 launch slam_toolbox online_async_launch.py
```

SLAM Toolbox가 실행되면 `/map` Topic이 생성되고 RViz2의 Map Display에서 지도를 확인할 수 있다.

```bash
ros2 topic list
ros2 topic info /map
```

RViz2의 Map Topic을 `/map`으로 설정한다.

### 9-3. 장애물 회피 알고리즘과 연결

앞선 강의에서 구현한 장애물 회피 및 탈출 알고리즘을 실행하여 로봇이 주변 환경을 이동하도록 한다.

```text
Obstacle Avoidance Node
            ↓
         /cmd_vel
            ↓
       Robot Movement
         │       │
         ↓       ↓
       /scan    /odom 및 TF
         │       │
         └───┬───┘
             ↓
       SLAM Toolbox
             │
             ├── /map
             └── map → odom TF
```

로봇이 이동하면서 새로운 LiDAR 데이터를 수집하고, SLAM Toolbox는 해당 데이터를 이용해 지도와 위치 정보를 갱신한다.

이번 방식은 기존 장애물 회피 알고리즘과 SLAM을 연결한 실습이다. 미탐색 영역을 분석하여 목표 지점을 결정하는 탐사 알고리즘이나 목적지 기반 경로 계획은 포함하지 않는다.

### 9-4. LiDAR Mapper와 SLAM Toolbox 비교

| 구분 | LiDAR Mapper | SLAM Toolbox |
|---|---|---|
| 주요 입력 | LaserScan, TF | LaserScan, Odometry 관련 TF |
| 데이터 처리 | 좌표 변환 및 누적 | Scan Matching 및 위치 보정 |
| 위치 보정 | X | O |
| 지도 표현 | 누적된 점 | 2D Occupancy Grid Map |
| 주요 목적 | 좌표 변환 원리 확인 | 지도 작성 및 위치 추정 |

LiDAR Mapper에서는 Odometry를 통해 계산된 위치를 그대로 사용했다.

SLAM Toolbox에서는 주변 환경의 관측 정보를 이용하여 위치 오차를 보정하면서 지도를 작성한다.

## 10. SLAM 실행 이후 TF Tree

### 10-1. TF Tree 확인

ROS 2에서는 `tf2_tools`를 이용해 현재 좌표계 사이의 연결 관계를 확인할 수 있다.

```bash
ros2 run tf2_tools view_frames
```

명령어를 실행하면 현재 디렉토리에 TF Tree를 확인할 수 있는 PDF 파일이 생성된다.

일반적인 TurtleBot3의 TF Tree는 다음과 같다.

```text
map
 └── odom
      └── base_footprint
           └── base_link
                ├── base_scan
                ├── imu_link
                ├── wheel_left_link
                └── wheel_right_link
```

SLAM을 실행하기 전에는 `map` Frame이 존재하지 않을 수 있다.

SLAM Toolbox 실행 이후에는 `map`과 `odom` 사이의 Transform이 추가된다.

### 10-2. map과 odom의 차이

| Frame | 역할 |
|---|---|
| `map` | 지도 기준 위치 |
| `odom` | 연속적인 상대 이동 추정 |
| `base_footprint` | 로봇의 바닥 기준 위치 |
| `base_link` | 로봇 몸체 기준 좌표계 |
| `base_scan` | LiDAR 기준 좌표계 |

`odom → base_footprint`는 로봇의 상대적인 움직임을 나타낸다.

`map → odom`은 지도와 Odometry 좌표계 사이의 관계를 나타내며, Localization 및 SLAM에서 발생하는 위치 보정을 반영할 수 있다.

```text
map
 │
 │ 지도 기준 위치 보정
 ↓
odom
 │
 │ 상대 이동량 추정
 ↓
base_footprint
 │
 ↓
base_link
 │
 ↓
base_scan
```

Odometry의 누적 오차를 보정하더라도 로봇의 연속적인 움직임을 표현하는 odom 좌표계는 유지할 수 있다.

## 11. Online/Offline SLAM과 Sync/Async

### 11-1. Online SLAM

로봇이 이동하면서 센서 데이터를 수집하고 실시간으로 지도 작성과 위치 추정을 수행하는 방식이다.

```text
Sensor Data → SLAM → Map Update
```

- 실시간으로 환경 정보 확인 가능
- 로봇의 주행과 동시에 지도 작성 가능
- 실시간 처리를 위한 연산량 및 처리 시간 고려 필요

### 11-2. Offline SLAM

로봇이 이동하면서 수집한 데이터를 저장하고 이후 해당 데이터를 이용해 SLAM을 수행하는 방식이다.

```text
Robot Movement
      ↓
Sensor Data Collection
      ↓
Data Storage
      ↓
Offline Processing
      ↓
Map
```

실시간 처리에 대한 제약이 적으므로 더 많은 연산을 사용할 수 있다.

지도 품질을 개선하기 위한 추가적인 최적화도 가능하다.

### 11-3. Sync와 Async

| 구분 | Synchronous | Asynchronous |
|---|---|---|
| 처리 방식 | 데이터의 순서와 처리를 관리하며 진행 | 데이터 수신과 처리를 비동기적으로 진행 |
| 특징 | 입력 데이터의 순차적 처리에 유리 | 실시간 데이터 처리에 유리 |
| 고려 사항 | 처리 지연 및 데이터 누적 | 연산량에 따른 스캔 처리 및 생략 |

Online/Offline은 SLAM을 언제 수행하는지에 대한 구분이고, Sync/Async는 센서 데이터를 어떻게 처리하는지에 대한 구분이다.

이번 실습에서는 실시간으로 주행하면서 지도를 작성하기 위해 Online Asynchronous 방식의 SLAM Toolbox를 사용했다.

## 12. Localization

### 12-1. Localization의 정의

Localization은 로봇이 지도상에서 자신의 위치와 방향을 추정하는 문제이다.

2D 평면에서 추정하는 로봇의 상태는 다음과 같다.

**State = (x, y, θ)**

- x: X축 위치
- y: Y축 위치
- θ: 로봇이 바라보는 방향

Robot Pose 또는 Robot State를 추정하는 과정으로 이해할 수 있다.

### 12-2. Kidnapped Robot Problem

로봇이 정상적으로 이동하고 있는 도중 외부 요인에 의해 다른 위치로 갑자기 옮겨지는 상황을 Kidnapped Robot Problem이라고 한다.

```text
로봇이 추정한 위치 : A

실제 로봇의 위치   : B
```

로봇의 바퀴가 움직이지 않은 상태에서 외부에 의해 위치가 변경되면 Wheel Odometry만으로는 해당 이동을 감지하기 어렵다.

또한 지도에 비슷하거나 대칭적인 구조가 존재하면 다른 위치에서도 유사한 센서 데이터가 측정될 수 있다.

이번 Localization 이론에서는 다음과 같은 일반적인 상황을 중심으로 설명한다.

- 초기 로봇 위치가 주어짐
- 로봇이 정상적으로 이동함
- 갑작스러운 외부 위치 변경은 고려하지 않음

### 12-3. Localization의 접근 방식

이번 강의에서는 위치 추정 방법을 크게 측정값 기반의 추정과 확률 기반의 추정으로 나누어 살펴봤다.

```text
Localization
 ├── Measurement-based Estimation
 │    ├── Wheel Odometry
 │    ├── LiDAR Odometry
 │    └── Scan-to-Map Matching
 │
 └── Bayesian Estimation
      ├── Kalman Filter
      └── Particle Filter
```

Wheel Odometry와 LiDAR Odometry는 상대적인 움직임을 추정하는 방법이며, 이러한 추정 결과는 지도 기반 Localization의 입력으로 활용될 수 있다.

## 13. Differential Drive와 Wheel Odometry

### 13-1. Differential Drive

Differential Drive는 좌우 바퀴의 이동 속도 차이를 이용하여 로봇의 이동과 회전을 제어하는 방식이다.

```text
     Left Wheel       Right Wheel

         │                 │
         │      Robot      │
         │                 │
         └─────────────────┘
```

| 왼쪽 바퀴 | 오른쪽 바퀴 | 로봇 동작 |
|---|---|---|
| 전진 | 전진, 동일 속도 | 직진 |
| 저속 전진 | 고속 전진 | 좌회전 |
| 고속 전진 | 저속 전진 | 우회전 |
| 후진 | 전진, 동일 속력 | 제자리 좌회전 |
| 전진 | 후진, 동일 속력 | 제자리 우회전 |

자동차의 조향 장치처럼 바퀴 자체의 방향을 변경하지 않고 좌우 바퀴의 움직임 차이를 이용한다.

좁은 공간에서도 제자리 회전이 가능하기 때문에 AMR에 많이 사용된다.

### 13-2. Encoder와 PPR

Encoder는 바퀴 또는 모터의 회전량을 전기 신호로 측정하는 센서이다.

PPR(Pulses Per Revolution)은 한 바퀴 회전하는 동안 발생하는 Pulse의 개수를 의미한다.

예를 들어 PPR이 10이라면 바퀴가 한 바퀴 회전하는 동안 총 10개의 Pulse가 발생한다.

**한 Pulse의 회전 각도 = 360° / PPR**

**PPR = 10일 때 한 Pulse = 36°**

바퀴가 일정 횟수만큼 회전했는지 Pulse를 누적하여 확인할 수 있다.

### 13-3. 바퀴 이동 거리 계산

바퀴의 반지름을 r, 측정한 Pulse의 개수를 n이라고 하면 이동 거리는 다음과 같다.

**d = 2πr × (n / PPR)**

- d: 바퀴 이동 거리
- r: 바퀴 반지름
- n: 측정한 Pulse 개수
- PPR: 한 바퀴당 Pulse 개수

시뮬레이션처럼 바퀴의 회전 각도를 직접 얻을 수 있다면 다음 식을 사용할 수 있다.

**d = r × Δθ**

여기서 Δθ의 단위는 rad이다.

좌우 바퀴 각각에 대해 이동 거리를 계산한다.

### 13-4. 로봇의 이동 거리와 회전량

좌우 바퀴의 이동량을 이용하여 로봇 중심의 이동 거리와 회전량을 계산할 수 있다.

```text
        Left Wheel        Right Wheel
            │                  │
            │←────── L ───────→│
            │                  │

           Δs_L               Δs_R
```

- Δs_L: 왼쪽 바퀴 이동 거리
- Δs_R: 오른쪽 바퀴 이동 거리
- L: 좌우 바퀴 사이의 거리
- Δs: 로봇 중심의 이동 거리
- Δθ: 로봇의 회전량

로봇 중심의 이동 거리는 두 바퀴의 이동 거리 평균으로 계산한다.

**Δs = (Δs_L + Δs_R) / 2**

로봇의 회전량은 좌우 바퀴의 이동 거리 차이를 바퀴 사이의 거리로 나누어 계산한다.

**Δθ = (Δs_R - Δs_L) / L**

좌우 바퀴가 동일한 거리만큼 이동하면 회전량은 0이 된다.

오른쪽 바퀴가 더 많이 이동하면 양의 회전량을 가지며, 일반적인 ROS 좌표계에서는 좌회전에 해당한다.

### 13-5. 원호를 이용한 이동량 계산

좌우 바퀴의 속도가 일정하게 유지된다면 회전 중인 로봇은 원호를 따라 이동한다고 가정할 수 있다.

```text
                     Final Pose
                         ●
                       ╱
                    ╱
                 ╱
 Initial Pose ●
             곡선 이동 경로
```

이때 Δs는 시작 위치와 종료 위치 사이의 직선 거리가 아니라 실제 이동한 원호의 길이이다.

회전 반지름은 다음과 같이 계산한다.

**R = Δs / Δθ**

로봇의 초기 방향이 로컬 X축과 일치하는 경우 다음 식을 이용할 수 있다.

**Δx = R × sin(Δθ)**

**Δy = R × (1 - cos(Δθ))**

회전량이 0인 경우에는 별도로 직선 이동으로 처리한다.

**Δx = Δs**

**Δy = 0**

계산한 로컬 이동량을 현재 로봇의 방향에 맞춰 기준 좌표계로 변환하고 기존 위치에 누적하면 새로운 Pose를 얻을 수 있다.

### 13-6. Wheel Odometry의 한계

Wheel Odometry는 Encoder가 측정한 바퀴의 움직임을 이용하므로 실제 로봇의 이동량과 항상 일치하지 않는다.

예를 들어 바퀴가 미끄러지면 Encoder는 회전량을 기록하지만 로봇은 그만큼 이동하지 않을 수 있다.

```text
Encoder 측정 이동량
          ≠
로봇의 실제 이동량
```

회전 오차도 이동 거리와 함께 누적되므로 장시간 주행할수록 위치 추정값이 실제 위치에서 벗어날 수 있다.

이를 보완하기 위해 LiDAR 등 외부 환경을 측정하는 센서를 함께 사용한다.

## 14. LiDAR Odometry

### 14-1. Scan Matching

Scan Matching은 서로 다른 위치 또는 시점에서 측정한 LiDAR Scan의 정합 관계를 찾는 과정이다.

```text
Previous Scan
      │
      ├── Scan Matching
      │
Current Scan
      ↓
Translation + Rotation
```

로봇이 이동하면 동일한 환경이라도 LiDAR 좌표계를 기준으로 측정한 점들의 위치가 달라진다.

두 Scan을 정렬하는 데 필요한 Translation과 Rotation을 계산하면 두 측정 시점 사이의 상대적인 움직임을 추정할 수 있다.

### 14-2. Scan-to-Scan Matching

이전 LiDAR Scan과 현재 LiDAR Scan을 비교하는 방식이다.

```text
Scan at t-1
      ↓
    Matching
      ↑
Scan at t
      ↓
Relative Motion
```

**Input**

- 이전 시점의 LiDAR Scan
- 현재 시점의 LiDAR Scan

**Output**

- Translation
- Rotation

두 Scan 사이의 상대적인 이동량을 계산하여 기존 Pose에 누적하면 LiDAR Odometry를 얻을 수 있다.

Wheel Odometry가 바퀴의 회전량을 기반으로 움직임을 추정한다면 LiDAR Odometry는 주변 환경의 관측값을 기반으로 움직임을 추정한다.

## 15. ICP(Iterative Closest Point)

### 15-1. ICP의 목적

ICP는 두 Point Cloud 사이의 대응 관계를 반복적으로 계산하여 정합에 필요한 Rotation과 Translation을 추정하는 알고리즘이다.

- Iterative: 반복적인 계산
- Closest Point: 가장 가까운 대응점

```text
Before Registration

● ● ● ●
  ● ● ●

         ○ ○ ○ ○
           ○ ○ ○


After Registration

⊙ ⊙ ⊙ ⊙
  ⊙ ⊙ ⊙
```

두 Point Cloud가 최대한 일치하도록 변환 관계를 계산하는 것이 목적이다.

### 15-2. ICP 알고리즘

```text
Source Point Cloud
Target Point Cloud
        ↓
가장 가까운 대응점 탐색
        ↓
Rotation 및 Translation 계산
        ↓
Source Point Cloud 변환
        ↓
정합 오차 계산
        ↓
종료 조건 만족 여부 확인
        │
        ├── No → 대응점 탐색 반복
        │
        └── Yes → 최종 Transform 반환
```

ICP는 한 번의 계산으로 종료되지 않고 대응점 탐색과 좌표 변환을 반복한다.

일반적인 종료 조건은 다음과 같다.

- 정합 오차가 일정 수준으로 수렴한 경우
- 이전 Iteration과의 변화량이 충분히 작은 경우
- 최대 Iteration 횟수에 도달한 경우

### 15-3. Correspondence

Correspondence는 두 Point Cloud 사이에서 서로 대응되는 점의 관계이다.

실제로는 이전 Scan의 특정 점이 현재 Scan의 어느 점과 대응하는지 알 수 없다.

ICP에서는 Source Point Cloud의 각 점과 가장 가까운 Target Point Cloud의 점을 찾아 대응점으로 사용한다.

```text
Source            Target

 P1 ● ─────────── ○ Q2

 P2 ● ─────────── ○ Q1

 P3 ● ───────┐
             ├─── ○ Q3
 P4 ● ───────┘
```

가장 가까운 점을 사용하는 방식에서는 여러 Source Point가 동일한 Target Point에 대응될 수도 있다.

### 15-4. Centroid 계산

대응점 사이의 Rotation과 Translation을 계산하기 위해 두 Point Cloud의 무게중심(Centroid)을 구한다.

**C_P = (p₁ + p₂ + ... + pₙ) / N**

**C_Q = (q₁ + q₂ + ... + qₙ) / N**

각 Point에서 해당 Point Cloud의 Centroid를 빼준다.

**pᵢ′ = pᵢ - C_P**

**qᵢ′ = qᵢ - C_Q**

```text
Before Centering

       ● P
       │
       │           ● Q
       │           │
───────┴───────────┴─────


After Centering

       ● P′, Q′
       │
───────┴────────────────
      Origin
```

각 Point Cloud의 Centroid가 원점에 위치하도록 이동시키면 Translation의 영향을 분리하여 Rotation을 계산하기 편하다.

Centroid를 일치시켰다고 해서 두 Point Cloud의 정합이 완료된 것은 아니다.

### 15-5. SVD(Singular Value Decomposition)

SVD는 행렬을 여러 행렬의 곱으로 분해하는 방법이다.

ICP에서는 대응점의 위치 관계를 이용하여 두 Point Cloud 사이의 Rotation을 계산하는 데 활용할 수 있다.

중심을 제거한 Point Cloud를 행렬 P′, Q′로 표현한다.

**H = P′ᵀ × Q′**

행렬 H에 SVD를 적용한다.

**H = UΣVᵀ**

위와 같이 H를 정의한 경우 Rotation을 계산하는 기본적인 식은 다음과 같다.

**R = V × Uᵀ**

실제 구현에서는 반사 변환이 발생하지 않도록 행렬식에 따른 보정이 필요할 수 있다.

2D Rotation Matrix는 다음과 같은 형태를 가진다.

```text
    ┌                     ┐
R = │ cos(θ)     -sin(θ)  │
    │ sin(θ)      cos(θ)  │
    └                     ┘
```

SVD를 통해 얻은 Rotation Matrix로부터 두 Point Cloud 사이의 회전 각도를 확인할 수 있다.

### 15-6. Translation 계산

Rotation을 계산한 후 두 Point Cloud의 Centroid 관계를 이용하여 Translation을 구한다.

**t = C_Q - R × C_P**

최종적으로 Source Point에 Rotation과 Translation을 적용하면 다음과 같다.

**p_transformed = R × p + t**

이 과정을 반복하면서 두 Point Cloud 사이의 정합 오차를 줄인다.

### 15-7. ICP의 정합 오차

Point-to-Point ICP에서는 대응점 사이의 유클리드 거리를 이용하여 정합 오차를 계산할 수 있다.

**E = Σ‖R × pᵢ + t - qᵢ‖²**

- pᵢ: Source Point
- qᵢ: 대응되는 Target Point
- R: Rotation Matrix
- t: Translation Vector
- E: 정합 오차

ICP는 대응점을 반복적으로 갱신하면서 정합 오차를 줄이는 방향으로 Transform을 추정한다.

### 15-8. ICP와 Scan-to-Scan Matching의 한계

**복도와 같이 특징이 부족한 환경**

```text
Wall
─────────────────────────────

      Robot A → Robot B

─────────────────────────────
Wall
```

로봇이 벽과 평행한 방향으로 이동하면 이동 전후의 LiDAR Scan이 유사하게 측정될 수 있다.

이 경우 벽을 따라 이동한 거리를 정확하게 추정하기 어렵다.

**대칭적인 환경**

서로 다른 위치에서 유사한 형태의 Scan이 측정되면 잘못된 대응점에 정합될 수 있다.

**측정 범위의 한계**

로봇이 이동하면 기존 Scan에서 관측했던 일부 공간은 사라지고 새로운 공간이 측정된다.

따라서 두 Scan의 모든 점이 동일한 물리적 위치를 나타내는 것은 아니다.

ICP를 이용하더라도 센서 Noise, 초기 정렬 상태, 환경 구조 등에 따라 오차가 발생할 수 있다.

## 16. Scan-to-Map Matching

### 16-1. Scan-to-Scan의 누적 오차

Scan-to-Scan Matching은 인접한 두 Scan 사이의 상대적인 이동량을 계산한다.

```text
Scan 1 → Scan 2 → Scan 3 → Scan 4
```

각 단계에서 발생한 오차가 누적되면 시간이 지날수록 전체 위치 추정 오차가 증가할 수 있다.

따라서 상대적인 이동량 추정 외에 지도 정보를 이용한 위치 보정이 필요하다.

### 16-2. Scan-to-Map Matching

현재 LiDAR Scan을 이전 Scan 하나와 비교하는 것이 아니라 전체 지도 또는 지도 내 주변 영역과 비교하는 방식이다.

```text
Odometry
    ↓
현재 로봇 위치 예측
    ↓
현재 위치에서 예상되는 지도 정보
    │
    ├── Matching
    │
실제 LiDAR Scan
    ↓
위치 오차 계산
    ↓
Robot Pose 보정
```

먼저 Odometry를 통해 로봇이 이동했을 것으로 예상되는 위치를 계산한다.

이후 예상 위치에서 관측할 수 있는 지도 정보와 실제 LiDAR Scan을 비교하여 로봇의 위치를 보정한다.

### 16-3. Scan Matching 비교

| 구분 | Scan-to-Scan | Scan-to-Map |
|---|---|---|
| 비교 대상 | 이전 Scan과 현재 Scan | 현재 Scan과 지도 |
| 주요 목적 | 상대 이동량 추정 | 지도 기준 위치 추정 및 보정 |
| 결과 | 상대적인 Transform | 보정된 Pose |
| 활용 | LiDAR Odometry | Localization, SLAM |
| 주요 한계 | 오차 누적 | 지도 품질 및 정합 정확도에 의존 |

Wheel Odometry와 LiDAR Odometry를 함께 사용하여 움직임을 추정하고, 환경 관측과 지도 정보를 이용하여 위치를 보정할 수 있다.

## 17. Bayesian Estimation

### 17-1. 확률 기반 위치 추정

센서의 측정값에는 Noise가 포함되어 있으므로 현재 측정값을 그대로 실제 로봇의 위치라고 판단하기 어렵다.

Bayesian Estimation은 이전까지 추정한 상태와 현재 측정값을 함께 이용하여 새로운 상태를 추정하는 방식이다.

```text
Previous State
       ↓
Prediction
       │
       ├── Current Measurement
       ↓
Update
       ↓
Estimated Current State
```

로봇의 이전 움직임을 통해 현재 위치를 예측한 뒤 센서의 측정값을 이용하여 예측 결과를 보정한다.

### 17-2. Prediction과 Update

| 구분 | 역할 |
|---|---|
| Prediction | 이전 상태와 움직임 정보를 이용해 현재 상태 예측 |
| Update | 현재 센서 측정값을 이용해 예측 결과 보정 |

Odometry를 이용하여 로봇의 이동을 예측하고, LiDAR 등의 센서 정보를 이용해 실제 환경과의 차이를 확인할 수 있다.

## 18. Kalman Filter

### 18-1. Kalman Filter의 개념

Kalman Filter는 이전 상태와 현재 측정값을 이용하여 시스템의 상태를 추정하는 알고리즘이다.

위치, 속도, 자세 추정뿐 아니라 물체 Tracking에도 활용할 수 있다.

```text
Previous Estimate
        ↓
     Prediction
        ↓
  Predicted State
        │
        ├── Sensor Measurement
        ↓
       Update
        ↓
  Corrected State
```

Prediction에서는 이전 상태와 시스템의 움직임 모델을 이용하여 현재 상태를 예측한다.

Update에서는 실제 측정값과 예측값 사이의 차이를 이용해 상태를 보정한다.

센서의 측정값 자체를 정답으로 사용하는 것이 아니라 예측값과 측정값의 불확실성을 함께 고려한다는 점이 중요하다.

### 18-2. Kalman Filter의 장점

- 센서 Noise를 고려한 상태 추정 가능
- 이전 상태를 활용하여 연속적인 상태 추정 가능
- 일시적으로 측정값이 누락되더라도 움직임 모델을 이용한 예측 가능

### 18-3. Kalman Filter의 한계

기본적인 Kalman Filter는 선형 시스템과 Gaussian Noise를 가정한다.

로봇의 움직임이나 센서 모델이 비선형적인 경우 기본 Kalman Filter를 그대로 적용하기 어렵다.

또한 기본 Kalman Filter는 상태의 불확실성을 평균과 공분산으로 표현하기 때문에 서로 떨어진 여러 위치 후보를 동시에 나타내는 다봉분포(Multimodal Distribution)를 표현하기 어렵다.

```text
가능한 위치 A             가능한 위치 B
      ●                         ●
```

대칭적인 환경에서는 로봇이 A에 있을 가능성과 B에 있을 가능성이 동시에 존재할 수 있다.

이처럼 여러 위치 가설을 유지해야 하는 경우 Particle Filter를 사용할 수 있다.

## 19. Monte Carlo Estimation

### 19-1. Monte Carlo Method

Monte Carlo Method는 다수의 무작위 Sample을 이용하여 확률이나 특정 값을 근사하는 방법이다.

Sample 수가 적으면 실제 확률과 추정 결과의 차이가 클 수 있다.

Sample 수를 증가시키면 일반적으로 추정의 통계적 오차를 줄일 수 있다.

독립적인 무작위 Sampling의 일반적인 오차 감소 경향은 다음과 같다.

**Error ∝ 1 / √N**

- N: Sample 개수

Sample 수를 늘리면 근사 정확도를 높일 수 있지만 처리해야 하는 연산량도 증가한다.

### 19-2. Localization에 적용

로봇의 정확한 위치를 하나로 결정하는 대신 여러 개의 가능한 위치를 Sample로 표현할 수 있다.

각 Sample이 실제 로봇의 위치일 가능성을 계산하고, 새로운 센서 데이터가 수신될 때마다 해당 가능성을 갱신한다.

이러한 접근 방식을 Monte Carlo Localization이라고 한다.

## 20. Particle Filter

### 20-1. Particle의 의미

Particle Filter에서는 로봇이 존재할 수 있는 여러 위치를 Particle로 표현한다.

각 Particle은 하나의 로봇 Pose 가설이다.

**Particle = (x, y, θ)**

각 Particle에는 해당 Pose가 실제 로봇의 Pose일 가능성을 나타내는 Weight가 부여된다.

**Particle State = (x, y, θ, w)**

- x, y: 위치 가설
- θ: 방향 가설
- w: 가중치

```text
┌───────────────────────────┐
│  ·    ·         ·         │
│        ·    ·             │
│  ·              ·    ·    │
│      ·    ·               │
│           ·      ·        │
└───────────────────────────┘

· : 로봇의 위치 및 방향 가설
```

Particle은 실제 공간에 존재하는 물리적인 입자가 아니라 로봇의 위치를 추정하기 위한 가상의 Sample이다.

### 20-2. Particle Filter의 전체 과정

```text
Initialization
       ↓
Prediction
       ↓
Update
       ↓
Normalization
       ↓
Resampling
       │
       └──────→ Prediction 반복
```

Particle Filter의 주요 단계는 Initialization, Prediction, Update, Resampling으로 구분할 수 있다.

Normalization은 Update 단계에서 계산한 가중치를 정규화하는 과정이다.

### 20-3. Initialization

지도상에 로봇이 존재할 수 있는 여러 위치를 Particle로 생성한다.

초기 위치를 알고 있는 경우에는 해당 위치 주변에 Particle을 분포시킬 수 있다.

초기 위치를 모르는 경우에는 지도 전체에 Particle을 분포시키는 방법도 사용할 수 있다.

초기 Particle의 개수가 N개이고 모든 Particle에 동일한 가중치를 부여한다면 다음과 같다.

**wᵢ = 1 / N**

모든 가중치의 합은 1이다.

**Σwᵢ = 1**

### 20-4. Prediction

로봇이 이동하면 Odometry로 계산한 이동량을 각 Particle에도 적용한다.

예를 들어 로봇이 전진한 것으로 측정되었다면 각 Particle도 자신의 방향을 기준으로 이동하도록 한다.

실제로는 Wheel Slip이나 측정 오차가 발생할 수 있으므로 모든 Particle을 완전히 동일하게 이동시키지 않고 Noise를 추가한다.

```text
Odometry Movement
        ↓
Particle Movement
        +
Motion Noise
        ↓
Predicted Particles
```

예를 들어 1m 이동했다는 Odometry 정보가 들어왔다면 Particle마다 0.9m, 1.0m, 1.1m 등 조금씩 다른 이동량을 적용할 수 있다.

이 과정은 실제 로봇의 움직임이 Odometry의 추정값과 정확하게 일치하지 않을 가능성을 반영한다.

### 20-5. Update

각 Particle이 실제 로봇의 위치라고 가정했을 때 지도에서 관측될 센서 정보와 실제 LiDAR Scan을 비교한다.

```text
Particle Pose
      ↓
지도에서 예상되는 LiDAR 관측
      │
      ├── 비교
      │
실제 LiDAR Scan
      ↓
Particle Weight 계산
```

실제 센서 측정값과 지도 정보가 유사한 Particle의 가중치는 높아진다.

반대로 관측 결과가 일치하지 않는 Particle의 가중치는 낮아진다.

| Particle | 센서 관측 일치 정도 | Weight |
|---|---|---|
| A | 높음 | 증가 |
| B | 보통 | 상대적으로 낮음 |
| C | 낮음 | 감소 |

### 20-6. Weight Normalization

Update 이후에는 모든 Particle의 가중치 합이 1이 되도록 정규화한다.

**wᵢ_normalized = wᵢ / Σwⱼ**

**Σwᵢ_normalized = 1**

가중치를 정규화하면 각 Particle의 상대적인 가능성을 비교하고 Resampling 과정에서 선택 확률로 사용할 수 있다.

### 20-7. Resampling

정규화된 가중치를 바탕으로 다음 단계에서 사용할 Particle을 다시 추출한다.

가중치가 높은 Particle은 여러 번 선택될 가능성이 높고, 가중치가 낮은 Particle은 선택되지 않을 가능성이 높다.

```text
Before Resampling

A : 0.10
B : 0.60
C : 0.20
D : 0.10

        ↓

After Resampling (예시)

B  B  C  B
```

동일한 Particle을 여러 번 선택하는 것도 가능하다.

단순히 가중치가 높은 순서대로 Particle을 정렬하여 상위 Sample만 선택하는 방식과는 다르다.

낮은 가중치를 가진 Particle도 선택될 가능성이 남아 있지만, 실제 Resampling 과정에서 해당 Particle이 모두 제거될 수도 있다.

### 20-8. Particle의 수렴

Prediction, Update, Resampling을 반복하면 실제 로봇의 위치와 일치하는 Particle이 많아진다.

```text
Initialization

·       ·       ·
    ·       ·
·       ·       ·


Prediction / Update

        ·
     · · ·
          ·
  ·


Convergence

        ···
       ·····
        ···
```

로봇이 이동하면서 다양한 환경 정보를 얻으면 위치 가설을 점차 좁혀나갈 수 있다.

## 21. Particle Filter의 문제점과 개선 방법

### 21-1. Particle Diversity 감소

Resampling 과정에서는 가중치가 높은 Particle이 여러 번 선택될 수 있다.

이러한 과정이 반복되면 Particle의 위치 가설이 특정 영역에만 집중되어 다양성이 감소할 수 있다.

```text
다양한 위치 후보
        ↓
가중치가 높은 Particle 반복 선택
        ↓
특정 위치 후보에 집중
        ↓
다른 위치의 가능성 감소
```

실제로 로봇이 다른 위치에 존재하더라도 해당 위치의 Particle이 모두 제거되면 위치를 다시 추정하기 어려워진다.

### 21-2. 잘못된 위치로의 수렴

대칭적인 공간에서는 서로 다른 위치에서도 유사한 LiDAR 데이터가 측정될 수 있다.

```text
┌─────────┐       ┌─────────┐
│ A 영역  │       │ B 영역  │
│         │       │         │
│ Robot   │       │   ···   │
└─────────┘       └─────────┘

실제 위치           추정 위치
```

잘못된 위치에 존재하는 Particle의 가중치가 우연히 높아지면 해당 위치를 중심으로 Particle이 수렴할 수 있다.

강의에서는 이를 Local Minima와 유사하게 잘못된 위치 가설에 갇히는 문제로 설명했다.

### 21-3. Sample 수 증가

가장 간단한 개선 방법은 Particle의 개수를 늘리는 것이다.

다양한 위치 가설을 더 많이 표현할 수 있지만 연산량이 증가한다.

따라서 Sample 수만 늘리는 방식에는 한계가 있다.

### 21-4. Jittering

Resampling 과정에서 복제된 Particle에 작은 Noise를 추가하여 서로 조금씩 다른 위치와 방향을 가지도록 만드는 방식이다.

```text
Resampling

      ●
      ●
      ●

        ↓ Jittering

      ·  ·
        ·
```

중복된 Particle이 완전히 동일한 상태로 존재하는 것을 줄이고 주변 위치의 가능성을 다시 고려할 수 있다.

### 21-5. Systematic Resampling

정규화된 가중치를 누적한 CDF(Cumulative Distribution Function)를 이용하여 일정한 간격으로 Sample을 추출하는 방식이다.

```text
0.0                                1.0
├────┼────────────────┼──────┼─────┤
  A          B           C       D
```

가중치가 높은 Particle은 더 넓은 누적 확률 구간을 가지므로 여러 번 선택될 수 있다.

무작위로 독립적인 Sampling을 반복하는 방식과 비교하여 Sample 추출 과정의 변동을 줄일 수 있다.

다만 가중치가 낮은 모든 Particle의 생존을 보장하는 것은 아니다.

### 21-6. ESS(Effective Sample Size)

ESS는 현재 Particle의 가중치 분포를 바탕으로 유효한 Sample의 수를 추정하는 지표이다.

정규화된 가중치를 사용하는 경우 대표적인 계산식은 다음과 같다.

**ESS = 1 / Σ(wᵢ²)**

모든 Particle의 가중치가 동일하면 ESS는 전체 Particle 수와 같다.

반대로 소수의 Particle에 가중치가 집중되면 ESS가 감소한다.

| 가중치 상태 | ESS |
|---|---|
| 모든 Particle의 가중치가 유사 | 높음 |
| 일부 Particle에 가중치 집중 | 낮음 |

매번 Resampling을 수행하는 대신 ESS가 일정 기준보다 낮아졌을 때만 Resampling을 수행할 수 있다.

이를 통해 불필요한 Resampling을 줄일 수 있다.

ESS는 가중치의 집중 정도를 나타내는 지표이며, 로봇의 실제 위치를 얼마나 확실하게 알고 있는지를 직접 나타내는 것은 아니다.

### 21-7. 새로운 Particle 생성

기존 Particle만으로 위치를 제대로 추정하지 못하는 경우 새로운 Particle을 생성하여 다른 위치의 가능성을 다시 고려하는 방법도 있다.

```text
잘못된 위치로 Particle 수렴
              ↓
새로운 Particle 생성
              ↓
다양한 위치 가설 확보
              ↓
센서 정보를 이용한 재추정
```

이러한 방식은 제거된 위치 가설을 다시 고려하는 데 도움이 되지만 모든 상황에서 정확한 위치를 복구할 수 있는 것은 아니다.

## 22. MAP(Maximum A Posteriori)

### 22-1. MAP 추정

MAP는 관측한 데이터를 바탕으로 사후확률이 가장 높은 상태를 선택하는 추정 방식이다.

Particle Filter에서 가장 높은 가중치를 가진 Particle을 선택하는 단순화된 예시는 다음과 같다.

| Particle | Pose | Weight |
|---|---|---:|
| P1 | (1, 2, 0.1) | 0.15 |
| P2 | (2, 3, 0.2) | 0.65 |
| P3 | (3, 2, 0.1) | 0.20 |

가중치가 가장 높은 Particle은 P2이다.

**i_best = argmax(wᵢ)**

**Estimated Pose = Particle[i_best].pose**

`argmax`는 가장 큰 값을 반환하는 것이 아니라 가장 큰 값을 가지는 원소의 Index를 반환한다.

이는 여러 위치 후보 중 가장 가능성이 높은 위치를 선택하는 원리를 이해하기 위한 예시이다. 실제 위치 추정 시스템에서는 Particle의 분포나 Cluster를 함께 이용할 수도 있다.

## 23. AMCL(Adaptive Monte Carlo Localization)

### 23-1. AMCL의 정의

AMCL은 Particle Filter를 기반으로 이미 작성된 지도에서 로봇의 위치와 방향을 추정하는 알고리즘이다.

Adaptive 방식으로 Particle의 개수를 조절하여 위치 추정의 정확도와 연산 효율을 함께 고려한다.

### 23-2. AMCL의 Input과 Output

| 구분 | 데이터 |
|---|---|
| Input | 기존 지도 |
| Input | LiDAR Scan |
| Input | Odometry 및 관련 TF |
| Input | 초기 로봇 Pose |
| Output | 추정된 로봇 Pose |
| Output | 지도와 Odometry 사이의 좌표 변환 |

```text
Map ────────────┐
                │
LiDAR Scan ─────┤
                ↓
Odometry ────→ AMCL
                ↑
Initial Pose ───┘
                │
                ├── Estimated Pose
                └── map → odom TF
```

SLAM은 지도 작성과 위치 추정을 동시에 수행하지만 AMCL은 이미 작성된 지도를 이용하여 위치를 추정한다.

### 23-3. Adaptive Sampling

Particle의 개수가 항상 일정하면 위치가 충분히 추정된 상황에서도 많은 연산을 수행해야 한다.

AMCL에서는 상태 추정에 필요한 Particle 수를 상황에 따라 조절한다.

**위치 추정이 안정적인 경우**

```text
Particle 2,000개
        ↓
Downsampling
        ↓
Particle 500개
```

Particle 수를 줄여 불필요한 연산량을 감소시킬 수 있다.

**위치의 불확실성이 증가한 경우**

```text
Particle 500개
        ↓
Particle 추가 생성
        ↓
Particle 1,500개
```

더 다양한 위치 가설을 표현하도록 Particle 수를 증가시킬 수 있다.

위 숫자는 강의에서 Adaptive Sampling의 원리를 설명하기 위해 사용한 예시이다.

실제 AMCL의 Particle 수 조절 방식과 설정값은 구현에 따라 달라지며, ESS 기반 Resampling과 Adaptive Particle 수 조절을 동일한 개념으로 볼 수는 없다.

### 23-4. 환경에 따른 Particle 분포 변화

**특징이 많은 환경**

벽이나 장애물 등 구분할 수 있는 환경 정보가 충분하면 LiDAR Scan과 지도를 비교하기 쉽다.

따라서 Particle이 실제 로봇의 위치 주변으로 수렴할 가능성이 높아진다.

**특징이 부족한 환경**

넓은 공간이나 반복적인 구조에서는 현재 위치를 구분할 수 있는 정보가 부족하다.

이 경우 Particle의 분포가 넓어지거나 위치 추정의 불확실성이 증가할 수 있다.

```text
특징이 많은 공간

       ···
      ·····
       ···


특징이 부족한 공간

   ·      ·       ·
       ·      ·
  ·         ·     ·
```

로봇이 이동하거나 회전하면서 새로운 환경을 관측하면 위치 가설을 다시 구분할 수 있다.

### 23-5. AMCL의 한계

- 정확한 지도 정보가 필요하다.
- 초기 위치 설정이 부정확하면 수렴하기 어려울 수 있다.
- 대칭적인 환경에서 잘못된 위치로 수렴할 수 있다.
- LiDAR의 측정 Noise와 Odometry 오차에 영향을 받는다.
- Kidnapped Robot Problem에서 위치 복구가 어려울 수 있다.
- Particle 수가 많아지면 연산량이 증가한다.

Adaptive Sampling과 새로운 Particle 생성은 이러한 문제를 완화할 수 있지만 정확한 위치 추정을 항상 보장하는 것은 아니다.

### 23-6. SLAM과 AMCL 비교

| 구분 | SLAM | AMCL |
|---|---|---|
| 지도 | 작성 및 갱신 | 기존 지도 사용 |
| 위치 추정 | O | O |
| 지도 작성 | O | X |
| 주요 목적 | 미지 환경의 지도 작성 및 위치 추정 | 이미 알려진 환경에서 위치 추정 |
| 주요 입력 | 센서 데이터, Odometry 등 | 지도, LiDAR, Odometry 등 |

일반적인 로봇 내비게이션에서는 SLAM을 이용하여 지도를 작성한 뒤, 작성된 지도에서 AMCL을 이용하여 로봇의 위치를 추정할 수 있다.

## 24. 위치 추정 방법 비교

| 알고리즘 | 입력 | 출력 | 주요 특징 |
|---|---|---|---|
| Wheel Odometry | Encoder | 상대 이동량 및 Pose | 바퀴 회전량 이용 |
| LiDAR Odometry | 연속된 LiDAR Scan | 상대 이동량 및 Pose | Scan Matching 이용 |
| ICP | 두 Point Cloud | Rotation, Translation | 반복적인 대응점 정합 |
| Scan-to-Map | 현재 Scan, 지도 | 보정된 Pose | 지도 기준 위치 보정 |
| Kalman Filter | 이전 상태, 측정값 | 상태 추정값 | 평균 및 공분산 기반 추정 |
| Particle Filter | 이동 정보, 센서 정보 | 위치 가설의 확률분포 | 여러 위치 후보 유지 |
| AMCL | 지도, LiDAR, Odometry | 지도 기준 Pose | Adaptive Particle 기반 위치 추정 |

각 알고리즘은 동일한 역할을 수행하는 것이 아니라 서로 다른 목적과 입력 데이터를 가진다.

예를 들어 ICP는 두 Scan의 정합 관계를 계산하는 알고리즘이고, LiDAR Odometry는 ICP와 같은 Scan Matching 알고리즘을 이용하여 로봇의 상대적인 이동량을 추정할 수 있다.

AMCL은 Odometry와 센서 관측을 이용해 지도상의 로봇 위치를 추정한다.

## 25. ROS 2 실습 명령어 정리

| 명령어 | 역할 |
|---|---|
| `ros2 topic list` | Topic 목록 확인 |
| `ros2 topic echo /scan` | LiDAR 데이터 확인 |
| `ros2 topic echo /odom` | Odometry 데이터 확인 |
| `ros2 topic info /map` | 지도 Topic 정보 확인 |
| `ros2 run tf2_tools view_frames` | TF Tree PDF 생성 |
| `rviz2` | 데이터 시각화 |
| `colcon build` | Workspace 빌드 |
| `source install/setup.bash` | 빌드된 Package 환경 적용 |

### Gazebo 실행

```bash
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

### SLAM Toolbox 실행

```bash
ros2 launch slam_toolbox online_async_launch.py
```

### TF Tree 확인

```bash
ros2 run tf2_tools view_frames
```

### TF 관련 오류 확인

- Parent Frame과 Child Frame의 이름이 정확한지 확인
- RViz2의 Fixed Frame이 실제로 존재하는지 확인
- Static TF 및 Dynamic TF Broadcaster 실행 여부 확인
- LaserScan Message의 `header.frame_id` 확인
- Listener의 Buffer에 필요한 TF가 수신되었는지 확인
- LaserScan의 측정 시간에 해당하는 Transform이 존재하는지 확인
- `/tf`, `/tf_static` Topic 및 TF Tree 확인

## 26. 학습 내용 정리

이번 실습에서는 지난 시간에 학습한 TF를 직접 구현하고 LiDAR 데이터를 서로 다른 좌표계로 변환했다.

LiDAR의 거리값을 X, Y 좌표로 변환한 뒤 odom 좌표계에 누적하면 주변 환경의 형태를 표현할 수 있다. 하지만 Odometry의 오차와 센서 Noise 때문에 단순한 좌표 누적만으로는 정확한 지도를 작성하기 어렵다.

이를 해결하기 위해 SLAM Toolbox를 사용하여 위치 추정과 지도 작성을 동시에 수행하는 과정을 확인했다.

```text
LiDAR Scan
     ↓
거리 및 각도를 이용한 좌표 계산
     ↓
TF 좌표 변환
     ↓
LiDAR Point 누적
     ↓
Odometry 누적 오차 발생
     ↓
SLAM
     ├── Localization
     └── Mapping
```

Localization 이론에서는 먼저 Wheel Odometry와 LiDAR Odometry를 통해 로봇의 움직임을 추정하는 방법을 학습했다.

이후 ICP를 이용한 Scan Matching, 지도 기반 위치 보정, Kalman Filter, Particle Filter로 이어지는 위치 추정 방법을 살펴봤다.

```text
Encoder / LiDAR
       ↓
Relative Motion Estimation
       ↓
Odometry
       ↓
환경 정보와 비교
       ↓
Localization
       ↓
Robot Pose
```

Particle Filter는 여러 위치 가설을 동시에 유지하면서 센서 측정값을 통해 각 가설의 가능성을 갱신한다.

AMCL은 이러한 Particle Filter를 기반으로 Particle 수를 조절하면서 기존 지도상에서 로봇의 위치를 추정한다.

따라서 이번 강의에서는 좌표 변환이 지도 작성과 위치 추정에 어떻게 연결되는지 확인하고, SLAM과 Localization의 기본 원리를 학습했다.
