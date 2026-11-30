import rclpy
from sensor_msgs.msg import LaserScan
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_geometry_msgs import PointStamped
import tf2_ros
import math


class LaserTFListener(Node):
    def __init__(self):
        super().__init__('fake_laser')

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data
        )

    def scan_callback(self, msg: LaserScan):

        for i, distance in enumerate(msg.ranges):

            angle = msg.angle_min + i * msg.angle_increment

            if not math.isfinite(distance):
                continue

            if distance < msg.range_min or distance > msg.range_max:
                continue

            point = PointStamped()
            point.header = msg.header

            point.point.x = distance * math.cos(angle)
            point.point.y = distance * math.sin(angle)
            point.point.z = 0.0

            try:
                transformed = self.tf_buffer.transform(point, 'hello_base_link')
                # transformed = self.tf_buffer.transform(point, 'hello_odom')

                self.get_logger().info(
                    f"[{i}] TF point: x={transformed.point.x:.2f}, "
                    f"y={transformed.point.y:.2f}, z={transformed.point.z:.2f}"
                )

            except Exception as e:
                self.get_logger().warn(f"TF not ready: {e}")
                return


def main():
    rclpy.init()
    node = LaserTFListener()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
