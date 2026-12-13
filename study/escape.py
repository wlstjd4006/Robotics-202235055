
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

        # 기본 장애물 회피 설정
        self.front_threshold = 0.25
        self.linear_speed = 0.2
        self.angular_speed = 0.5

        # 탈출 관련 설정
        self.escape_threshold = 0.35
        self.escape_speed = 0.1
        self.escape_distance = 0.2
        self.escape_rotation_angle = math.radians(120)
        self.escape_start_pos = None
        self.escape_start_time = None
        self.escape_timeout = 4.0

        # 회전 방향 고정 및 반복 회피 방지
        self.escape_turn_dir = None
        self.turn_count = 0
        self.max_turn_count = 3

        # 추가 탈출 회전 횟수
        self.extra_turn_count = 0
        self.max_extra_turn_count = 8

        # 정상 주행 확인
        self.move_start_pos = None
        self.clear_distance = 0.35

        # Odometry
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.odom_ready = False

        # 회전 관련 설정
        self.target_yaw = 0.0
        self.yaw_tolerance = 0.05
        self.rotation_angle = math.radians(30)

        # 제자리 회전 시 최소 장애물 거리
        self.rotation_clearance = 0.13

    def odom_callback(self, msg: Odometry):

        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation
        quat = [q.x, q.y, q.z, q.w]

        _, _, self.current_yaw = euler_from_quaternion(quat)

        self.odom_ready = True

    def scan_callback(self, scan: LaserScan):

        left_vals = []
        right_vals = []
        rear_vals = []
        all_vals = []

        # LiDAR 데이터 분류
        for i, distance in enumerate(scan.ranges):

            angle = self.normalize_angle(
                scan.angle_min + i * scan.angle_increment
            )

            # 장애물이 감지 범위 안에 없는 경우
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

            if abs(angle) >= math.radians(150):
                rear_vals.append(distance)

        ts = TwistStamped()
        ts.header.stamp = self.get_clock().now().to_msg()

        # 센서 데이터가 준비되지 않았다면 정지
        if not self.odom_ready or not left_vals or not right_vals:
            self.cmd_pub.publish(ts)
            return

        left_avg = sum(left_vals) / len(left_vals)
        right_avg = sum(right_vals) / len(right_vals)

        front_min = min(left_vals + right_vals)
        rear_min = min(rear_vals) if rear_vals else 0.0
        all_min = min(all_vals)

        # ======================================
        # STATE 1 : ESCAPE (후진)
        # ======================================

        if self.state == "ESCAPE":

            moved_distance = math.hypot(
                self.current_x - self.escape_start_pos[0],
                self.current_y - self.escape_start_pos[1]
            )

            elapsed = (
                self.get_clock().now() - self.escape_start_time
            ).nanoseconds / 1e9

            # 후진 거리 확보 또는 후방 장애물 감지
            if (
                moved_distance >= self.escape_distance
                or rear_min <= self.front_threshold
                or elapsed >= self.escape_timeout
            ):

                self.state = "ESCAPE_TURN"

                self.target_yaw = self.normalize_angle(
                    self.current_yaw
                    + self.escape_turn_dir
                    * self.escape_rotation_angle
                )

            else:
                ts.twist.linear.x = -self.escape_speed
                ts.twist.angular.z = 0.0

        # ======================================
        # STATE 2 : ESCAPE_TURN (탈출 회전)
        # ======================================

        elif self.state == "ESCAPE_TURN":

            angle_diff = self.normalize_angle(
                self.target_yaw - self.current_yaw
            )

            if abs(angle_diff) > self.yaw_tolerance:

                if all_min > self.rotation_clearance:

                    ts.twist.linear.x = 0.0
                    ts.twist.angular.z = self.get_turn_speed(
                        angle_diff
                    )

                else:
                    self.stop_robot("탈출 회전 공간 부족")

            else:

                # 충분한 전방 공간이 확보된 경우
                if front_min > self.escape_threshold:

                    self.state = "MOVE"
                    self.move_start_pos = None

                # 아직 막혀 있다면 같은 방향으로 추가 회전
                elif self.extra_turn_count < self.max_extra_turn_count:

                    self.extra_turn_count += 1

                    self.target_yaw = self.normalize_angle(
                        self.current_yaw
                        + self.escape_turn_dir
                        * self.rotation_angle
                    )

                else:
                    self.stop_robot("탈출 가능한 방향을 찾지 못함")

        # ======================================
        # STATE 3 : TURN (일반 장애물 회피)
        # ======================================

        elif self.state == "TURN":

            angle_diff = self.normalize_angle(
                self.target_yaw - self.current_yaw
            )

            if abs(angle_diff) > self.yaw_tolerance:

                if all_min > self.rotation_clearance:

                    ts.twist.linear.x = 0.0
                    ts.twist.angular.z = self.get_turn_speed(
                        angle_diff
                    )

                else:
                    self.start_escape(left_avg, right_avg)

            else:
                self.state = "MOVE"

        # ======================================
        # STATE 4 : MOVE (정상 주행)
        # ======================================

        elif self.state == "MOVE":

            if front_min > self.front_threshold:

                ts.twist.linear.x = self.linear_speed
                ts.twist.angular.z = 0.0

                # 정상 주행 시작 위치 저장
                if self.move_start_pos is None:

                    self.move_start_pos = (
                        self.current_x,
                        self.current_y
                    )

                moved_distance = math.hypot(
                    self.current_x - self.move_start_pos[0],
                    self.current_y - self.move_start_pos[1]
                )

                # 충분히 전진했다면 탈출 완료로 판단
                if moved_distance >= self.clear_distance:

                    self.turn_count = 0
                    self.escape_turn_dir = None
                    self.extra_turn_count = 0

            else:

                self.move_start_pos = None

                # 좌우 모두 막혀 있거나 회피를 반복한 경우
                if (
                    (
                        left_avg < self.escape_threshold
                        and right_avg < self.escape_threshold
                    )
                    or self.turn_count >= self.max_turn_count
                ):

                    self.start_escape(left_avg, right_avg)

                # 일반 장애물 회피
                else:

                    self.state = "TURN"
                    self.turn_count += 1

                    # 기존 회전 방향 유지
                    if self.escape_turn_dir is None:

                        self.escape_turn_dir = (
                            1 if left_avg > right_avg else -1
                        )

                    self.target_yaw = self.normalize_angle(
                        self.current_yaw
                        + self.escape_turn_dir
                        * self.rotation_angle
                    )

        # ======================================
        # STATE 5 : STOP (안전 정지)
        # ======================================

        elif self.state == "STOP":

            ts.twist.linear.x = 0.0
            ts.twist.angular.z = 0.0

        self.cmd_pub.publish(ts)

    # 탈출 상태 진입
    def start_escape(self, left_avg, right_avg):

        self.state = "ESCAPE"

        self.escape_start_pos = (
            self.current_x,
            self.current_y
        )

        self.escape_start_time = self.get_clock().now()

        self.move_start_pos = None
        self.extra_turn_count = 0

        # 회전 방향이 결정되지 않았을 때만 방향 선택
        if self.escape_turn_dir is None:

            self.escape_turn_dir = (
                1 if left_avg > right_avg else -1
            )

        self.get_logger().info("ESCAPE START")

    # 목표 각도에 가까워질수록 회전 속도 감소
    def get_turn_speed(self, angle_diff):

        speed = min(
            self.angular_speed,
            max(0.1, abs(angle_diff) * 1.5)
        )

        return speed if angle_diff > 0 else -speed

    # 안전 정지
    def stop_robot(self, reason):

        self.state = "STOP"
        self.get_logger().warn(reason)

    # 각도를 -pi ~ pi 범위로 정규화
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
