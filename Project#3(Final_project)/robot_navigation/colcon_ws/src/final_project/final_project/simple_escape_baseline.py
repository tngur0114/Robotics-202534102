"""3_LiDAR의 MOVE, TURN, ESCAPE 제어기와 시연용 주행 스위치."""

import math

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_srvs.srv import SetBool


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def mean_distance(ranges):
    values = [d for d in ranges if math.isfinite(d)]
    return sum(values) / len(values) if values else 0.0


class SimpleYawObstacleAvoider(Node):
    def __init__(self):
        super().__init__('simple_escape')
        self.driving = self.declare_parameter('autostart', True).value
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.create_subscription(LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.odom_callback, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, '/map', self.map_callback,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_service(SetBool, '/set_driving', self.set_driving)
        self.create_timer(0.5, self.report_status)
        self.front_threshold = 0.25
        self.linear_speed = 0.2
        self.angular_speed = 0.5
        self.yaw_tolerance = 0.05
        self.rotation_angle = math.pi / 6
        self.escape_rotation_angle = 5 * math.pi / 6
        self.escape_time = 1.0
        self.odom_time = None
        self.scan_time = None
        self.known_cells = 0
        self.escape_count = 0
        self.reset_motion()

    def reset_motion(self):
        self.state = 'MOVE'
        self.turn_count = 0
        self.turn_position = None

    def set_driving(self, request, response):
        if request.data != self.driving:
            self.driving = request.data
            self.reset_motion()
            self.publish_velocity()
        response.success = True
        response.message = 'running' if self.driving else 'stopped'
        return response

    def odom_callback(self, msg):
        q = msg.pose.pose.orientation
        position = msg.pose.pose.position
        norm_sq = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w
        if (not all(map(math.isfinite, (position.x, position.y, norm_sq)))
                or norm_sq < 1e-12):
            self.odom_time = None
            self.publish_velocity()
            return
        self.current_yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                                     norm_sq - 2 * (q.y * q.y + q.z * q.z))
        self.current_position = (position.x, position.y)
        self.odom_time = self.get_clock().now()

    def map_callback(self, msg):
        # 지도는 화면의 관측 면적 표시용이다. 회피 판단은 scan과 odom만 사용한다.
        self.known_cells = len(msg.data) - msg.data.count(-1)
        self.cell_area = msg.info.resolution ** 2

    def report_status(self):
        now = self.get_clock().now()
        if any(t is None or not 0 <= (now - t).nanoseconds <= 1_000_000_000
               for t in (self.scan_time, self.odom_time)):
            self.publish_velocity()
            return
        if self.known_cells and self.cmd_pub.get_subscription_count():
            mode = self.state if self.driving else 'READY'
            area = self.known_cells * self.cell_area
            self.get_logger().info(f'DEMO {mode} {self.escape_count} {area:.2f}')

    def publish_velocity(self, linear=0.0, angular=0.0):
        command = TwistStamped()
        command.header.stamp = self.get_clock().now().to_msg()
        command.twist.linear.x = linear
        command.twist.angular.z = angular
        self.cmd_pub.publish(command)

    def scan_callback(self, scan):
        now = self.get_clock().now()
        if (len(scan.ranges) != 360 or not math.isfinite(scan.angle_min)
                or not math.isfinite(scan.angle_max) or abs(scan.angle_min) > 0.01
                or abs(scan.angle_max - math.tau) > 0.03):
            self.scan_time = None
            self.publish_velocity()
            return
        self.scan_time = now
        if (not self.driving or self.odom_time is None
                or not 0 <= (now - self.odom_time).nanoseconds <= 1_000_000_000):
            self.publish_velocity()
            return

        # 비교용 코드는 0°부터 시작하는 360점 스캔 전용이다. 앞쪽 ±30°가 배열의 양 끝에 나뉜다.
        left, right = scan.ranges[:31], scan.ranges[-30:]
        front_min = min((d for d in left + right if not math.isnan(d)), default=0.0)
        direction = 1 if mean_distance(left) > mean_distance(right) else -1
        if self.state == 'TURN':
            self.turn()
        elif self.state == 'ESCAPE':
            self.escape(now, scan.ranges[150:211], direction)
        elif front_min > self.front_threshold:
            self.publish_velocity(linear=self.linear_speed)
        else:
            self.avoid(now, direction)

    def avoid(self, now, direction):
        # 전방이 잠시 열려도 첫 회피 위치에서 10 cm를 벗어나기 전까지 횟수를 유지한다.
        if (self.turn_position is None
                or math.dist(self.current_position, self.turn_position) >= 0.10):
            self.turn_position = self.current_position
            self.turn_count = 0
        # 같은 반경 10 cm 안에서 두 번 회전한 뒤 다시 막히면 후방 여유를 확인한다.
        if self.turn_count >= 2:
            self.state = 'ESCAPE'
            self.escape_count += 1
            self.escape_start = now
            self.turn_count = 0
            self.turn_position = None
            self.publish_velocity()
            return
        self.state = 'TURN'
        self.turn_count += 1
        self.target_yaw = normalize_angle(self.current_yaw + direction * self.rotation_angle)
        self.publish_velocity(angular=self.angular_speed * direction)

    def turn(self):
        # ±π 경계에서 불필요하게 한 바퀴 돌지 않도록 가장 짧은 쪽의 각도 오차를 구한다.
        error = normalize_angle(self.target_yaw - self.current_yaw)
        if abs(error) <= self.yaw_tolerance:
            self.state = 'MOVE'
            self.publish_velocity()
            return
        ratio = max(-1.0, min(1.0, error / self.rotation_angle))
        self.publish_velocity(angular=self.angular_speed * ratio)

    def escape(self, now, rear, direction):
        elapsed = (now - self.escape_start).nanoseconds / 1e9
        if 0 <= elapsed < self.escape_time and all(d > self.front_threshold for d in rear):
            self.publish_velocity(linear=-self.linear_speed / 2)
            return
        self.target_yaw = normalize_angle(self.current_yaw + direction * self.escape_rotation_angle)
        self.state = 'TURN'
        self.publish_velocity()


def main():
    rclpy.init()
    node = SimpleYawObstacleAvoider()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.publish_velocity()
        node.destroy_node()
        rclpy.try_shutdown()
