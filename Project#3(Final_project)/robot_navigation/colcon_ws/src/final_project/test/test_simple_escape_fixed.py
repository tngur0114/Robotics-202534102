"""센서 콜백에 모의 입력을 넣고 모터 출력 대신 속도 명령을 검사한다."""

import math
from unittest.mock import Mock

from nav_msgs.msg import Odometry
import pytest
import rclpy
from sensor_msgs.msg import LaserScan

from final_project.simple_escape_fixed import SimpleYawObstacleAvoider


@pytest.fixture
def robot():
    rclpy.init(args=[])
    node = SimpleYawObstacleAvoider()
    try:
        node.now = Mock(return_value=10.0)
        node.competing_publisher = Mock(return_value=False)
        node.send = Mock()
        node.reset_motion()
        pose = Odometry()
        pose.pose.pose.orientation.w = 1.0
        node.odom_cb(pose)
        yield node
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def scan(count=360):
    return LaserScan(angle_min=0.0, angle_increment=math.tau / count,
                     range_min=0.05, range_max=6.0, ranges=[1.0] * count)


@pytest.mark.parametrize('count', [360, 720])
def test_clear_then_too_close(robot, count):
    msg = scan(count)
    robot.scan_cb(msg)
    robot.tick()
    robot.send.assert_called_with(0.17)
    # 하나의 너무 가까운 반사도 나머지 먼 표본의 평균에 묻히지 않아야 한다.
    msg.ranges[0] = -math.inf
    assert robot.sector(0.0, math.pi / 6) == 0.0


def test_incomplete_rear_does_not_permit_reverse(robot):
    msg = scan()
    msg.ranges = msg.ranges[:155]
    robot.scan_cb(msg)
    robot.begin_escape('test')
    robot.tick()
    robot.send.assert_called_with()
    assert robot.state == 'ESCAPE_TURN'


def test_invalid_odom_cancels_recent_pose(robot):
    robot.scan_cb(scan())
    invalid = Odometry()
    invalid.pose.pose.orientation.w = 0.0
    robot.odom_cb(invalid)
    robot.tick()
    robot.send.assert_called_once_with()


def test_simulation_restart_clears_reverse(robot):
    robot.begin_escape('test')
    robot.now.return_value = 0.1
    robot.scan_cb(scan())
    robot.odom_at = 0.1
    robot.tick()
    robot.send.assert_called_with()
    assert robot.state == 'MOVE'


def test_displacement_required_after_turn(robot):
    robot.scan_cb(scan())
    robot.state = 'ESCAPE_TURN'
    robot.target = robot.yaw
    robot.tick()
    assert robot.state == 'ESCAPE_FORWARD'
    robot.pos = (0.74, 0.0)
    robot.tick()
    robot.send.assert_called_with(0.14)
    robot.pos = (0.75, 0.0)
    robot.tick()
    assert robot.state == 'MOVE'
    robot.send.assert_called_with()
