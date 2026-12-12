#!/usr/bin/env python3

import math
import time

from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node


# Room names match the instructor's SDF wall_n/s/w/e models.
# The map frame uses +x for north and -y for east in this world.
ROOM_GOALS = {
    'center': (0.0, 0.0, 0.0),
    'east': (0.0, -6.7, -math.pi / 2.0),
    'north': (6.7, 0.0, 0.0),
    'west': (0.0, 6.7, math.pi / 2.0),
    'south': (-6.7, 0.0, math.pi),
}


class NarrowRoomTour(Node):
    """Visit every narrow_world room through the center using Nav2."""

    def __init__(self):
        super().__init__('narrow_room_tour')
        self.declare_parameter(
            'route', 'east,center,north,center,west,center,south'
        )
        self.declare_parameter('pause_seconds', 2.0)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def run(self) -> bool:
        route_text = str(self.get_parameter('route').value)
        route = [name.strip().lower() for name in route_text.split(',')]
        unknown = [name for name in route if name not in ROOM_GOALS]
        if unknown:
            self.get_logger().error(f'Unknown route names: {unknown}')
            return False

        self.get_logger().info('Waiting for the Nav2 navigate_to_pose server...')
        if not self.client.wait_for_server(timeout_sec=120.0):
            self.get_logger().error('Nav2 action server was not ready within 120 s.')
            return False

        for index, name in enumerate(route, start=1):
            x, y, yaw = ROOM_GOALS[name]
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position.x = x
            goal.pose.pose.position.y = y
            goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
            goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

            self.get_logger().info(
                f'[{index}/{len(route)}] Sending {name}: '
                f'x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}'
            )
            send_future = self.client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, send_future)
            goal_handle = send_future.result()
            if goal_handle is None or not goal_handle.accepted:
                self.get_logger().error(f'Goal {name} was rejected.')
                return False

            result_future = goal_handle.get_result_async()
            rclpy.spin_until_future_complete(self, result_future)
            wrapped_result = result_future.result()
            if (
                wrapped_result is None
                or wrapped_result.status != GoalStatus.STATUS_SUCCEEDED
            ):
                status = None if wrapped_result is None else wrapped_result.status
                self.get_logger().error(f'Goal {name} failed with status {status}.')
                return False

            self.get_logger().info(f'Reached {name}.')
            time.sleep(float(self.get_parameter('pause_seconds').value))

        self.get_logger().info('PASS: all east/north/west/south room goals reached.')
        return True


def main(args=None):
    rclpy.init(args=args)
    node = NarrowRoomTour()
    try:
        success = node.run()
    except KeyboardInterrupt:
        success = False
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if not success:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
