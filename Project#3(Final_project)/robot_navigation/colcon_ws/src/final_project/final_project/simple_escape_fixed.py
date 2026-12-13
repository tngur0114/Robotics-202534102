#!/usr/bin/env python3
"""LiDAR obstacle avoidance with odometry-based loop escape (ROS 2 Jazzy).
Motion decisions use LaserScan and Odometry. For Gazebo simulation.
"""
import math
from collections import Counter, deque

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid, Odometry
from geometry_msgs.msg import Twist, TwistStamped
from std_srvs.srv import SetBool


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def cell(x, y):
    # 한 칸의 폭은 45 cm다. 음수 좌표도 원점 왼쪽 칸에 들어가도록 내림을 쓴다.
    return (math.floor(x / 0.45), math.floor(y / 0.45))


class SimpleYawObstacleAvoider(Node):
    def __init__(self):
        super().__init__('simple_yaw_obstacle_avoider')
        self.driving = self.declare_parameter('autostart', True).value
        self.declare_parameter('stamped_cmd', True)
        self.stamped = self.get_parameter('stamped_cmd').value
        self.pub = self.create_publisher(TwistStamped if self.stamped else Twist, '/cmd_vel', 10)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.odom_cb, qos_profile_sensor_data)
        self.create_subscription(
            OccupancyGrid, '/map', self.map_cb,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_service(SetBool, '/set_driving', self.set_driving)
        self.create_timer(0.10, self.tick)
        self.create_timer(2.0, self.report_status)
        self.scan = None
        self.scan_at = self.odom_at = -math.inf
        self.pos = None
        self.mapped_area = None
        self.yaw = 0.0
        self.visits = Counter()
        self.recent = deque(maxlen=24)
        self.progress = deque()
        self.front_stop = 0.30
        self.rear_stop = 0.32
        self.reset_motion()
        self.get_logger().info('MOVE: odometry loop detection enabled' if self.driving
                               else 'READY: waiting for /set_driving')

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def reset_motion(self):
        self.state = 'MOVE'
        self.state_at = self.now()
        self.target = 0.0
        self.turn_dir = 1
        self.turn_count = 0
        self.turn_anchor = None
        self.visits.clear()
        self.recent.clear()
        self.last_sample = None
        self.last_cell = None
        self.loop_pending = False
        self.last_escape = -math.inf
        self.escape_origin = None
        self.escape_attempts = 0
        self.escape_count = 0
        self.commit_origin = None
        self.progress.clear()

    def competing_publisher(self):
        return self.count_publishers(self.pub.topic_name) > 1

    def set_driving(self, request, response):
        if request.data and self.competing_publisher():
            response.success = False
            response.message = 'another /cmd_vel publisher is active'
            return response
        if request.data != self.driving:
            self.driving = request.data
            self.reset_motion()
            self.send()
            self.get_logger().info('MOVE: driving enabled' if self.driving else 'READY: stopped')
        response.success = True
        response.message = 'running' if self.driving else 'stopped'
        return response

    def transition(self, state, reason):
        self.state = state
        self.state_at = self.now()
        x, y = self.pos
        self.get_logger().info(
            f'{state}: {reason} | sim={self.state_at:.2f}s odom=({x:.2f},{y:.2f})',
        )

    def map_cb(self, msg):
        # Telemetry only. The motion controller uses /scan and /odom.
        # 점유 격자에서 -1은 미관측이다. 관측한 셀 수에 한 칸의 면적(m²)을 곱하며 장애물 셀도 포함한다.
        known = len(msg.data) - msg.data.count(-1)
        self.mapped_area = known * msg.info.resolution ** 2

    def report_status(self):
        if self.pos is None or self.mapped_area is None:
            return
        x, y = self.pos
        mode = self.state if self.driving else 'READY'
        self.get_logger().info(
            f'DEMO {mode} {self.escape_count} {self.mapped_area:.2f} '
            f'sim={self.now():.2f}s odom=({x:.2f},{y:.2f})',
        )

    def send(self, v=0.0, w=0.0):
        if self.competing_publisher():
            return
        if self.stamped:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            cmd = msg.twist
        else:
            msg = cmd = Twist()
        cmd.linear.x, cmd.angular.z = float(v), float(w)
        self.pub.publish(msg)

    def scan_cb(self, msg):
        if (not msg.ranges or not math.isfinite(msg.angle_increment)
                or not 0 < abs(msg.angle_increment) <= math.pi / 6
                or not math.isfinite(msg.angle_min)
                or not 0 <= msg.range_min < msg.range_max < math.inf):
            self.scan = None
            return
        self.scan, self.scan_at = msg, self.now()

    def odom_cb(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        norm_sq = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w
        if not all(map(math.isfinite, (p.x, p.y, norm_sq))) or norm_sq < 1e-12:
            self.odom_at = -math.inf
            return
        self.pos = (p.x, p.y)
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), norm_sq - 2 * (q.y * q.y + q.z * q.z))
        self.odom_at = self.now()
        # 22 cm 미만의 흔들림은 제외한다. 같은 셀에 머무는 동안에는 방문 횟수를 늘리지 않는다.
        if self.last_sample is not None and math.dist(self.pos, self.last_sample) < 0.22:
            return
        self.last_sample = self.pos
        c = cell(*self.pos)
        if c == self.last_cell:
            return
        self.last_cell = c
        previously_seen = self.visits[c] > 0
        self.visits[c] += 1
        self.recent.append(previously_seen)
        mostly_revisits = len(self.recent) >= 10 and sum(self.recent) / len(self.recent) >= 0.75
        if self.visits[c] >= 3 or mostly_revisits:
            self.loop_pending = True

    def sector(self, center, half_width):
        """Conservative min range, using scan angles rather than fixed indices.
        +inf means no return within sensor range; NaN is unknown, not free space.
        """
        s = self.scan
        values, total = [], 0
        for i, raw in enumerate(s.ranges):
            if abs(wrap(s.angle_min + i * s.angle_increment - center)) > half_width:
                continue
            total += 1
            # -∞는 측정 하한보다 가까운 반사다. 다른 유효점이 많아도 이 점을 무시하면 안 된다.
            if raw == -math.inf or raw == 0.0:
                return 0.0
            if raw == math.inf:
                values.append(s.range_max)
            elif math.isfinite(raw) and s.range_min <= raw <= s.range_max:
                values.append(raw)
        # 일부 각도만 보이는 스캔에서 남은 점 몇 개만으로 후방 전체를 비었다고 판단하지 않는다.
        expected = math.floor(2 * half_width / abs(s.angle_increment) + 1e-5)
        if total == 0 or len(values) < 0.8 * max(expected, total):
            return 0.0
        return min(values)

    def choose_heading(self, escape):
        """Score candidate headings by clearance and projected visit counts."""
        best = None
        for degrees in range(-180, 180, 15):
            if abs(degrees) < (45 if escape else 15):
                continue
            a = math.radians(degrees)
            clearance = self.sector(a, math.radians(25))
            if clearance < self.front_stop + 0.08:
                continue
            heading = wrap(self.yaw + a)
            horizon = min(1.5, clearance - 0.22)
            x, y = self.pos
            projected = [
                self.visits[cell(x + d * math.cos(heading), y + d * math.sin(heading))]
                for d in (0.45, 0.8, 1.2) if d <= horizon
            ]
            # 예상 경로의 각 칸을 n번 방문했다면 1/(1+n)점을 준다. 탈출할 때는 미방문 공간에 더 큰 가중치를 준다.
            novelty = sum(1 / (1 + n) for n in projected) / len(projected) if projected else 0.0
            score = min(clearance, 2.5) + (2.3 if escape else 0.7) * novelty
            score -= (0.12 if escape else 0.45) * abs(a) / math.pi
            # Break symmetric ties differently on successive escape attempts.
            if a * self.turn_dir > 0:
                score += 0.025
            if best is None or score > best[0]:
                best = (score, heading)
        return None if best is None else best[1]

    def begin_escape(self, reason):
        self.last_escape = self.now()
        self.escape_origin = self.pos
        self.escape_attempts += 1
        self.escape_count += 1
        self.turn_dir *= -1
        self.loop_pending = False
        self.recent.clear()
        self.progress.clear()
        self.turn_count = 0
        self.turn_anchor = None
        self.transition('ESCAPE_BACK', reason)
        self.send()

    def tick(self):
        if self.competing_publisher():
            if self.driving:
                self.get_logger().error('Drive disabled: multiple /cmd_vel publishers')
                self.driving = False
            return
        if not self.driving:
            self.send()
            return
        now = self.now()
        if (self.scan is None or self.pos is None
                or not 0 <= now - self.scan_at <= 0.8
                or not 0 <= now - self.odom_at <= 0.8):
            self.send()
            return
        # Gazebo를 재시작하면 /clock이 과거로 돌아갈 수 있다. 이전 후진 타이머를 재사용하지 않는다.
        if now < self.state_at:
            self.reset_motion()
            self.send()
            return
        front = self.sector(0.0, math.radians(30))
        rear = self.sector(math.pi, math.radians(30))
        elapsed = now - self.state_at
        if self.state == 'ESCAPE_BACK':
            if (elapsed < 1.4 and rear > self.rear_stop
                    and math.dist(self.pos, self.escape_origin) < 0.16):
                self.send(-0.10)
                return
            target = self.choose_heading(True)
            if target is None:
                # Rotate to acquire another view; stop if no exit is found repeatedly.
                if self.escape_attempts >= 4:
                    self.transition('STOP', 'no safe escape heading after four attempts')
                    self.send()
                    return
                target = wrap(self.yaw + self.turn_dir * math.radians(120))
                reason = 'no candidate heading; turning 120 degrees to rescan'
            else:
                reason = 'selected escape heading'
            self.target = target
            self.transition('ESCAPE_TURN', reason)
            self.send()
            return
        if self.state in ('TURN', 'ESCAPE_TURN'):
            error = wrap(self.target - self.yaw)
            if abs(error) <= 0.07:
                if self.state == 'ESCAPE_TURN':
                    self.commit_origin = self.pos
                    self.transition('ESCAPE_FORWARD', 'heading reached')
                else:
                    self.transition('MOVE', 'heading reached')
                self.send()
                return
            if elapsed > 15.0:
                self.transition('STOP', 'rotation timeout; inspect robot and odometry')
                self.send()
                return
            turn_speed = min(0.60, max(0.12, 1.4 * abs(error)))
            self.send(0.0, math.copysign(turn_speed, error))
            return
        if self.state == 'ESCAPE_FORWARD':
            if front <= self.front_stop:
                if self.escape_attempts >= 4:
                    self.transition('STOP', 'escape repeatedly blocked')
                    self.send()
                    return
                self.begin_escape('escape path blocked')
                return
            # 목표 각도에 도달해도 다시 같은 장애물을 만날 수 있다. 회전 후 실제로 75 cm 벗어났을 때 탈출로 기록한다.
            if math.dist(self.pos, self.commit_origin) >= 0.75:
                self.escape_attempts = 0
                self.last_escape = now
                self.loop_pending = False
                self.recent.clear()
                self.progress.clear()
                self.transition('MOVE', 'escaped: displaced at least 0.75 m')
                self.send()
                return
            if elapsed > 12.0:
                if self.escape_attempts >= 4:
                    self.transition('STOP', 'escape made no progress')
                    self.send()
                    return
                self.begin_escape('escape forward timeout')
                return
            self.send(0.14)
            return
        if self.state == 'STOP':
            self.send()
            return
        # MOVE: keep a progress window independent of the short-range turn counter.
        self.progress.append((now, self.pos))
        while len(self.progress) > 1 and now - self.progress[0][0] > 8.2:
            self.progress.popleft()
        stuck = (now - self.progress[0][0] >= 8.0
                 and max(math.dist(p, self.pos) for _, p in self.progress) < 0.18)
        if stuck or (self.loop_pending and now - self.last_escape >= 7.0):
            self.begin_escape('no progress' if stuck else 'repeated odometry cells')
            return
        if front > self.front_stop:
            self.send(0.17 if front > 0.55 else 0.09)
            return
        if self.turn_anchor is None or math.dist(self.pos, self.turn_anchor) >= 0.18:
            self.turn_anchor = self.pos
            self.turn_count = 0
        if self.turn_count >= 2:
            self.begin_escape('two turns near the same point')
            return
        self.turn_count += 1
        heading = self.choose_heading(False)
        if heading is None:
            self.begin_escape('no normal turn heading')
            return
        self.target = heading
        self.transition('TURN', 'front obstacle')
        self.send()


def main(args=None):
    rclpy.init(args=args)
    node = SimpleYawObstacleAvoider()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.send()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
