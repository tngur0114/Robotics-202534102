import rclpy
from sensor_msgs.msg import LaserScan
from rclpy.node import Node
from tf2_geometry_msgs import PointStamped
from geometry_msgs.msg import TwistStamped
import tf2_ros
import math


class LaserTFListener(Node):
    def __init__(self):
        super().__init__('fake_laser')

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
    
        self.timer = self.create_timer(0.5, self.lookup_tf)

    def lookup_tf(self):
        point = PointStamped()
        # point.header.frame_id = 'hello_base_link'
        point.header.frame_id = 'hello_laser'
        # point.header.frame_id = 'hello_base_link'
        angle = msg.angle
        
        point.header = msg.header
        point.point.x = 0.0
        point.point.y = 0.0
        point.point.z = 0.0

        try:
            transformed = self.tf_buffer.transform(point, 'hello_laser')
            # transformed = self.tf_buffer.transform(point, 'hello_base_link')
            # transformed = self.tf_buffer.transform(point, 'hello_odom')

            self.get_logger().info(f"TF point: x={transformed.point.x:.2f}, y={transformed.point.y:.2f}, z={transformed.point.z:.2f}")

        except Exception as e:
            self.get_logger().warn(f"TF not ready: {e}")


    def scan_callback(self, scan: LaserScan):
        x = math.cos(self.angle)
        y = math.sin(self.angle)


        
def main():
    rclpy.init()
    node = LaserTFListener()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
