import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
import math


class TFListener(Node):
    def __init__(self):
        super().__init__('tf_listener_laser')

        self.sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data
        )

        self.points = []
        self.timer = self.create_timer(1.0, self.print_points)

    def scan_callback(self, msg):
        self.points = []

        for i, distance in enumerate(msg.ranges):

            if not math.isfinite(distance):
                continue

            if distance < msg.range_min or distance > msg.range_max:
                continue

            angle = msg.angle_min + i * msg.angle_increment

            x = distance * math.cos(angle)
            y = distance * math.sin(angle)

            self.points.append((x, y))

    def print_points(self):
        if not self.points:
            return

        print("\n===== LiDAR Points =====")

        for x, y in self.points:
            print(f"x={x:.2f}, y={y:.2f}")


def main():
    rclpy.init()
    node = TFListener()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
