
import math
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from tf_transformations import euler_from_quaternion


class SimpleYawObstacleAvoider(Node):
    def __init__(self):
        super().__init__('simple_yaw_obstacle_avoider')

        self.cmd_pub = self.create_publisher(
            TwistStamped, '/cmd_vel', 10)
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)

        self.state = "MOVE"

        self.front_threshold = 0.25
        self.linear_speed = 0.2
        self.angular_speed = 0.5

        # NEW: 탈출 관련 변수
        self.escape_threshold = 0.3
        self.escape_speed = 0.1

        self.current_yaw = 0.0
        self.target_yaw = 0.0
        self.yaw_tolerance = 0.05
        self.rotation_angle = math.pi / 6

    def odom_callback(self, msg: Odometry):
        q = msg.pose.pose.orientation
        quat = [q.x, q.y, q.z, q.w]
        _, _, self.current_yaw = euler_from_quaternion(quat)

    def scan_callback(self, scan: LaserScan):
        left_vals = [
            distance for distance in scan.ranges[:31]
            if math.isfinite(distance)
        ]
        left_avg = sum(left_vals) / len(left_vals) if left_vals else 0.0

        right_vals = [
            distance for distance in scan.ranges[-30:]
            if math.isfinite(distance)
        ]
        right_avg = sum(right_vals) / len(right_vals) if right_vals else 0.0

        front_vals = left_vals + right_vals
        front_min = min(front_vals) if front_vals else float('inf')

        # NEW: 후방 장애물 확인
        rear_vals = [
            distance for i, distance in enumerate(scan.ranges)
            if abs(self.normalize_angle(
                scan.angle_min + i * scan.angle_increment
            )) >= math.radians(150)
            and math.isfinite(distance)
            and scan.range_min <= distance <= scan.range_max
        ]
        rear_min = min(rear_vals) if rear_vals else 0.0

        ts = TwistStamped()
        ts.header.stamp = self.get_clock().now().to_msg()

        # NEW: 센서 데이터가 없으면 정지
        #if not left_vals or not right_vals:
        #    self.cmd_pub.publish(ts)
        #    return

        # NEW: ESCAPE 상태
        if self.state == "ESCAPE":

            if left_avg > self.escape_threshold or \
               right_avg > self.escape_threshold:

                self.state = "TURN"

                turn_dir = 1 if left_avg > right_avg else -1

                self.target_yaw = self.normalize_angle(
                    self.current_yaw
                    + turn_dir * self.rotation_angle
                )

            elif rear_min > self.front_threshold:
                ts.twist.linear.x = -self.escape_speed
                ts.twist.angular.z = 0.0

            else:
                ts.twist.linear.x = 0.0
                ts.twist.angular.z = 0.0

        elif self.state == "TURN":

            angle_diff = self.normalize_angle(
                self.target_yaw - self.current_yaw
            )

            if abs(angle_diff) > self.yaw_tolerance:
                ts.twist.linear.x = 0.0
                ts.twist.angular.z = self.angular_speed * (
                    1 if angle_diff > 0 else -1
                )
            else:
                self.state = "MOVE"

        else:
            if front_min > self.front_threshold:
                ts.twist.linear.x = self.linear_speed
                ts.twist.angular.z = 0.0

            # NEW: 좌우가 모두 막혀 있으면 탈출
            elif left_avg < self.escape_threshold and \
                 right_avg < self.escape_threshold:

                self.state = "ESCAPE"

                if rear_min > self.front_threshold:
                    ts.twist.linear.x = -self.escape_speed

            else:
                self.state = "TURN"

                turn_dir = 1 if left_avg > right_avg else -1

                self.target_yaw = self.normalize_angle(
                    self.current_yaw
                    + turn_dir * self.rotation_angle
                )

                ts.twist.linear.x = 0.0
                ts.twist.angular.z = self.angular_speed * turn_dir

        self.cmd_pub.publish(ts)

    def normalize_angle(self, angle):
        return math.atan2(math.sin(angle), math.cos(angle))


def main():
    rclpy.init()
    node = SimpleYawObstacleAvoider()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
