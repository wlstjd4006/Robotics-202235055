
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

        # 주행 파라미터
        self.front_threshold = 0.30
        self.escape_threshold = 0.40

        self.linear_speed = 0.15
        self.angular_speed = 0.5

        # 회전 각도
        self.rotation_angle = math.radians(30)
        self.escape_angle = math.radians(120)

        # 회전 허용 오차
        self.yaw_tolerance = 0.08

        # 회전 공간 확인
        self.rotation_clearance = 0.13

        # 현재 위치 및 방향
        self.current_yaw = 0.0
        self.target_yaw = 0.0
        self.current_x = 0.0
        self.current_y = 0.0
        self.odom_ready = False

        # 반복 회피 방지
        self.turn_count = 0
        self.max_turn_count = 2
        self.escape_dir = 1
        self.escape_count = 0

        self.move_start = None


    def odom_callback(self, msg: Odometry):

        q = msg.pose.pose.orientation

        quat = [q.x, q.y, q.z, q.w]

        _, _, self.current_yaw = (
            euler_from_quaternion(quat)
        )

        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        self.odom_ready = True


    def scan_callback(self, scan: LaserScan):

        left_vals = []
        right_vals = []
        all_vals = []

        for i, distance in enumerate(scan.ranges):

            angle = self.normalize_angle(
                scan.angle_min
                + i * scan.angle_increment
            )

            if distance == float('inf'):
                distance = scan.range_max

            if not math.isfinite(distance):
                continue

            if not scan.range_min <= distance <= scan.range_max:
                continue

            all_vals.append(distance)

            if 0 <= angle <= math.radians(30):
                left_vals.append(distance)

            elif -math.radians(30) <= angle < 0:
                right_vals.append(distance)

        ts = TwistStamped()
        ts.header.stamp = self.get_clock().now().to_msg()

        if not self.odom_ready or not left_vals or not right_vals:
            self.cmd_pub.publish(ts)
            return

        left_avg = sum(left_vals) / len(left_vals)
        right_avg = sum(right_vals) / len(right_vals)

        front_min = min(left_vals + right_vals)

        rotation_safe = (
            min(all_vals) > self.rotation_clearance
        )

        # ==============================
        # MOVE : 정상 전진
        # ==============================

        if self.state == "MOVE":

            if front_min > self.front_threshold:

                ts.twist.linear.x = self.linear_speed

                if self.move_start is None:
                    self.move_start = (
                        self.current_x,
                        self.current_y
                    )

                moved = math.hypot(
                    self.current_x - self.move_start[0],
                    self.current_y - self.move_start[1]
                )

                # 30cm 이상 전진하면 회피 기록 초기화
                if moved >= 0.30:
                    self.turn_count = 0

            else:

                self.move_start = None

                turn_dir = (
                    1 if left_avg > right_avg else -1
                )

                # 코너 또는 반복 회피 상황
                if (
                    (
                        left_avg < self.escape_threshold
                        and right_avg < self.escape_threshold
                    )
                    or self.turn_count >= self.max_turn_count
                ):

                    self.state = "ESCAPE"
                    self.escape_dir = turn_dir
                    self.escape_count = 1

                    self.target_yaw = self.normalize_angle(
                        self.current_yaw
                        + self.escape_dir * self.escape_angle
                    )

                    self.get_logger().info(
                        "ESCAPE: 120 degree turn"
                    )

                # 일반 장애물 회피
                else:

                    self.state = "TURN"
                    self.turn_count += 1

                    self.target_yaw = self.normalize_angle(
                        self.current_yaw
                        + turn_dir * self.rotation_angle
                    )

        # ==============================
        # TURN : 일반 30도 회전
        # ==============================

        elif self.state == "TURN":

            angle_diff = self.normalize_angle(
                self.target_yaw - self.current_yaw
            )

            if abs(angle_diff) > self.yaw_tolerance:

                if rotation_safe:
                    ts.twist.angular.z = (
                        self.angular_speed
                        * (1 if angle_diff > 0 else -1)
                    )
                else:
                    self.state = "STOP"

            else:
                self.state = "MOVE"

        # ==============================
        # ESCAPE : 반복 120도 회전
        # ==============================

        elif self.state == "ESCAPE":

            angle_diff = self.normalize_angle(
                self.target_yaw - self.current_yaw
            )

            # 120도 회전 수행
            if abs(angle_diff) > self.yaw_tolerance:

                if rotation_safe:
                    ts.twist.angular.z = (
                        self.angular_speed
                        * (1 if angle_diff > 0 else -1)
                    )
                else:
                    self.state = "STOP"

            # 120도 회전 완료
            else:

                # 전방이 열려 있으면 전진
                if front_min > self.escape_threshold:

                    self.state = "MOVE"
                    self.move_start = None

                    self.get_logger().info(
                        "ESCAPE SUCCESS"
                    )

                # 세 방향 모두 막혀 있으면 정지
                elif self.escape_count >= 3:

                    self.state = "STOP"

                    self.get_logger().warn(
                        "No clear escape direction"
                    )

                # 막혀 있으면 같은 방향으로 120도 추가 회전
                else:

                    self.escape_count += 1

                    self.target_yaw = self.normalize_angle(
                        self.current_yaw
                        + self.escape_dir * self.escape_angle
                    )

                    self.get_logger().info(
                        "ESCAPE: Additional 120 degree turn"
                    )

        # ==============================
        # STOP : 안전 정지
        # ==============================

        elif self.state == "STOP":

            ts.twist.linear.x = 0.0
            ts.twist.angular.z = 0.0

        self.cmd_pub.publish(ts)


    def normalize_angle(self, angle):

        return math.atan2(
            math.sin(angle),
            math.cos(angle)
        )


def main():

    rclpy.init()

    node = SimpleYawObstacleAvoider()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()
