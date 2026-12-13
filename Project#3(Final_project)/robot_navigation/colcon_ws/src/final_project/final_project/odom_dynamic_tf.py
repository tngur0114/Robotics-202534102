"""Broadcast the time-stamped MCU pose without integrating or publishing it twice."""

import math

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import TransformBroadcaster


class OdomDynamicTF(Node):
    """Relay odom to base_footprint using the original measurement time."""

    def __init__(self):
        super().__init__('odom_dynamic_tf')
        self.tf_pub = TransformBroadcaster(self)
        self.create_subscription(Odometry, '/odom', self.odom_cb, qos_profile_sensor_data)

    def odom_cb(self, msg):
        pose = msg.pose.pose
        p, q = pose.position, pose.orientation
        norm = math.hypot(q.x, q.y, q.z, q.w)
        if (msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_footprint'
                or msg.header.stamp.sec <= 0 or not all(map(math.isfinite, (p.x, p.y, p.z, norm)))
                or abs(norm - 1.0) > 1e-3):
            self.get_logger().warning('Invalid MCU odometry sample', throttle_duration_sec=5.0)
            return
        transform = TransformStamped()
        transform.header = msg.header
        transform.child_frame_id = msg.child_frame_id
        t = transform.transform.translation
        t.x, t.y, t.z = p.x, p.y, p.z
        transform.transform.rotation = q
        self.tf_pub.sendTransform(transform)


def main(args=None):
    rclpy.init(args=args)
    node = OdomDynamicTF()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
