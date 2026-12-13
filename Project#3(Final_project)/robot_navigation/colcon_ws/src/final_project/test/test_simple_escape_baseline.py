"""Exercise the controller with simulated sensor callbacks and no motor output."""

import math
from unittest.mock import Mock

from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan

from final_project.simple_escape_baseline import SimpleYawObstacleAvoider, normalize_angle


@pytest.fixture
def robot():
    rclpy.init(args=[])
    node = SimpleYawObstacleAvoider()
    try:
        node.publish_velocity = Mock()
        node.get_clock = Mock()
        node.get_clock().now.return_value = Time(seconds=1)
        pose = Odometry()
        pose.pose.pose.orientation.w = 1.0
        node.odom_callback(pose)
        yield node
    finally:
        node.destroy_node()
        rclpy.shutdown()


def scan(front=1.0, rear=1.0):
    msg = LaserScan(angle_min=0.0, angle_max=math.tau, ranges=[1.0] * 360)
    msg.ranges[0] = front
    msg.ranges[180] = rear
    return msg


# 같은 위치에서 목표 yaw만 바꿔 두 번의 회전을 재현한다. 모터로 나갈 속도는 Mock에서 확인한다.
def two_turns(robot):
    for count in (1, 2):
        robot.scan_callback(scan(0.25))
        assert robot.state == 'TURN' and robot.turn_count == count
        robot.current_yaw = robot.target_yaw
        robot.scan_callback(scan(0.25))
        assert robot.state == 'MOVE'


def test_escape_after_two_turns_and_short_advance(robot):
    two_turns(robot)
    robot.scan_callback(scan())
    robot.publish_velocity.assert_called_with(linear=0.2)
    robot.current_position = (0.09, 0.0)
    robot.scan_callback(scan(0.2))
    assert robot.state == 'ESCAPE' and robot.escape_count == 1
    robot.scan_callback(scan(0.2))
    robot.publish_velocity.assert_called_with(linear=-0.1)
    robot.get_clock().now.return_value = Time(seconds=2)
    robot.scan_callback(scan(0.2))
    assert robot.state == 'TURN'
    delta = normalize_angle(robot.target_yaw - robot.current_yaw)
    assert abs(delta) == pytest.approx(math.radians(150))


def test_new_location_resets_turn_counter(robot):
    two_turns(robot)
    robot.current_position = (0.10, 0.0)
    robot.scan_callback(scan(0.2))
    assert robot.state == 'TURN' and robot.turn_count == 1
    assert robot.escape_count == 0


@pytest.mark.parametrize('rear', [0.25, float('nan')])
def test_blocked_or_unknown_rear_skips_reverse(robot, rear):
    two_turns(robot)
    robot.scan_callback(scan(0.2))
    robot.scan_callback(scan(0.2, rear))
    assert robot.state == 'TURN'
    robot.publish_velocity.assert_called_with()


def test_no_motion_with_stale_odom_or_incomplete_scan(robot):
    robot.get_clock().now.return_value = Time(seconds=3)
    robot.scan_callback(scan())
    robot.publish_velocity.assert_called_with()
    pose = Odometry()
    pose.pose.pose.orientation.w = 1.0
    robot.odom_callback(pose)
    robot.publish_velocity.reset_mock()
    robot.scan_callback(LaserScan())
    robot.publish_velocity.assert_called_once_with()


def test_turn_takes_short_path_across_pi(robot):
    robot.state = 'TURN'
    robot.target_yaw = math.radians(-175)
    robot.current_yaw = math.radians(175)
    robot.scan_callback(scan())
    assert 0 < robot.publish_velocity.call_args.kwargs['angular'] < 0.5
