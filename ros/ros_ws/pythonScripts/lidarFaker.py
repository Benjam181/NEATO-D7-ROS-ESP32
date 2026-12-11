import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import math

class FakeScanPublisher(Node):
    def __init__(self):
        super().__init__('fake_scan_publisher')
        self.publisher_ = self.create_publisher(LaserScan, '/scan', 10)
        self.timer = self.create_timer(0.1, self.timer_callback)

    def timer_callback(self):
        msg = LaserScan()
        msg.header.frame_id = 'laser_frame'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.angle_min = -math.pi
        msg.angle_max = math.pi
        msg.angle_increment = math.pi / 180.0
        msg.range_min = 0.1
        msg.range_max = 10.0
        msg.ranges = [2.0 + 0.5 * math.sin(i * 0.1) for i in range(360)]
        self.publisher_.publish(msg)

def main():
    rclpy.init()
    node = FakeScanPublisher()
    rclpy.spin(node)

if __name__ == '__main__':
    main()
