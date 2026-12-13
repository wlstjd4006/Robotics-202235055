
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

        # 기본 주행 파라미터
        self.front_threshold = 0.30
        self.linear_speed = 0.15
        self.angular_speed = 0.5

        # 탈출 파라미터
        self.escape_threshold = 0.40
        self.escape_speed = 0.1
        self.escape_distance = 0.35
        self.escape_timeout = 6.0
        self.rear_threshold = 0.25

        # 회전 파라미터
        self.rotation_angle = math.radians(30)
        self.rotation_clearance = 0.13
        self.yaw_tolerance = 0.08
        self.turn_timeout = 12.0

        # 탈출 방향 탐색 파라미터
        self.search_angle = 15
        self.search_width = 30
        self.max_search_distance = 2.0

        # 반복 회피 방지
        self.turn_count = 0
        self.max_turn_count = 3

        self.escape_count = 0
        self.max_escape_count = 5

        # 정상 주행 복귀 판단
        self.clear_distance = 0.35
        self.move_start_pos = None

        # 탈출 관련 변수
        self.escape_start_pos = None
        self.escape_start_time = None

        self.escape_heading = None
        self.failed_escape_yaw = None

        # Odometry
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.target_yaw = 0.0
        self.odom_ready = False

        self.turn_start_time = None

    # ======================================
    # Odometry
    # ======================================

    def odom_callback(self, msg: Odometry):

        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation
        quat = [q.x, q.y, q.z, q.w]

        _, _, self.current_yaw = euler_from_quaternion(quat)

        self.odom_ready = True

    # ======================================
    # LiDAR
    # ======================================

    def scan_callback(self, scan: LaserScan):

        ts = TwistStamped()
        ts.header.stamp = self.get_clock().now().to_msg()

        if not self.odom_ready:
            self.cmd_pub.publish(ts)
            return

        points = self.read_scan(scan)

        front_vals = self.get_sector(
            points, 0, 30, scan)

        rear_vals = self.get_sector(
            points, 180, 30, scan)

        left_vals = self.get_sector(
            points, 15, 15, scan)

        right_vals = self.get_sector(
            points, -15, 15, scan)

        # 유효한 전방 데이터가 없으면 정지
        if not front_vals or not left_vals or not right_vals:
            self.cmd_pub.publish(ts)
            return

        front_min = min(front_vals)

        rear_min = (
            min(rear_vals) if rear_vals else 0.0
        )

        left_avg = sum(left_vals) / len(left_vals)
        right_avg = sum(right_vals) / len(right_vals)

        all_min = min(distance for _, distance in points)

        # 360도 데이터 확보 여부
        expected_count = (
            2 * math.pi / abs(scan.angle_increment)
            if scan.angle_increment != 0 else float('inf')
        )

        rotation_safe = (
            len(points) >= expected_count * 0.8
            and all_min > self.rotation_clearance
        )

        # 디버깅 로그
        self.get_logger().info(
            f"State: {self.state} | "
            f"Front: {front_min:.2f} | "
            f"Rear: {rear_min:.2f} | "
            f"Min: {all_min:.2f} | "
            f"Escape: {self.escape_count}",
            throttle_duration_sec=1.0
        )

        # ======================================
        # STATE 1 : MOVE
        # ======================================

        if self.state == "MOVE":

            if front_min > self.front_threshold:

                ts.twist.linear.x = self.linear_speed
                ts.twist.angular.z = 0.0

                if self.move_start_pos is None:

                    self.move_start_pos = (
                        self.current_x,
                        self.current_y
                    )

                moved_distance = self.get_distance(
                    self.move_start_pos
                )

                # 충분히 전진하면 회피 기록 초기화
                if moved_distance >= self.clear_distance:

                    self.turn_count = 0
                    self.escape_count = 0

                    self.escape_heading = None
                    self.failed_escape_yaw = None

            else:

                self.move_start_pos = None

                # 탈출 직후 다시 장애물을 만난 경우
                if self.escape_heading is not None:

                    self.failed_escape_yaw = (
                        self.escape_heading
                    )

                    self.escape_heading = None

                    self.start_escape()

                # 좌우가 모두 막혔거나 회피를 반복한 경우
                elif (
                    (
                        left_avg < self.escape_threshold
                        and right_avg < self.escape_threshold
                    )
                    or self.turn_count >= self.max_turn_count
                    or not rotation_safe
                ):

                    self.start_escape()

                # 일반 장애물 회피
                else:

                    self.turn_count += 1

                    turn_dir = (
                        1 if left_avg > right_avg else -1
                    )

                    self.start_turn(
                        turn_dir * self.rotation_angle,
                        "TURN"
                    )

        # ======================================
        # STATE 2 : TURN
        # ======================================

        elif self.state == "TURN":

            angle_diff = self.normalize_angle(
                self.target_yaw - self.current_yaw
            )

            if abs(angle_diff) <= self.yaw_tolerance:

                self.state = "MOVE"

            elif (
                self.elapsed(self.turn_start_time)
                >= self.turn_timeout
                or not rotation_safe
            ):

                self.start_escape()

            else:

                ts.twist.linear.x = 0.0

                ts.twist.angular.z = self.get_turn_speed(
                    angle_diff
                )

        # ======================================
        # STATE 3 : ESCAPE (후진)
        # ======================================

        elif self.state == "ESCAPE":

            moved_distance = self.get_distance(
                self.escape_start_pos
            )

            elapsed = self.elapsed(
                self.escape_start_time
            )

            # 후진 완료 조건
            if (
                moved_distance >= self.escape_distance
                or rear_min <= self.rear_threshold
                or elapsed >= self.escape_timeout
            ):

                # 주변 360도에서 탈출 방향 탐색
                escape_angle = self.find_escape_direction(
                    points, scan
                )

                if escape_angle is not None:

                    self.escape_heading = (
                        self.normalize_angle(
                            self.current_yaw + escape_angle
                        )
                    )

                    self.start_turn(
                        escape_angle,
                        "ESCAPE_TURN"
                    )

                    self.get_logger().info(
                        f"Escape angle: "
                        f"{math.degrees(escape_angle):.1f} deg"
                    )

                # 탈출 방향이 없지만 후진은 가능한 경우
                elif rear_min > self.rear_threshold:

                    self.start_escape()

                else:

                    self.stop_robot(
                        "No safe escape direction"
                    )

            else:

                ts.twist.linear.x = -self.escape_speed
                ts.twist.angular.z = 0.0

        # ======================================
        # STATE 4 : ESCAPE_TURN
        # ======================================

        elif self.state == "ESCAPE_TURN":

            angle_diff = self.normalize_angle(
                self.target_yaw - self.current_yaw
            )

            # 목표 각도 도달
            if abs(angle_diff) <= self.yaw_tolerance:

                # 전방에 충분한 공간이 확보되면 전진
                if front_min > self.escape_threshold:

                    self.state = "MOVE"
                    self.move_start_pos = None

                    self.get_logger().info(
                        "Escape direction found"
                    )

                # 여전히 막혀 있다면 다시 탈출 시도
                else:

                    self.failed_escape_yaw = (
                        self.escape_heading
                    )

                    self.escape_heading = None

                    self.start_escape()

            # 회전 공간이 부족하거나 회전 시간 초과
            elif (
                not rotation_safe
                or self.elapsed(self.turn_start_time)
                >= self.turn_timeout
            ):

                if rear_min > self.rear_threshold:

                    self.start_escape()

                else:

                    self.stop_robot(
                        "Not enough rotation space"
                    )

            else:

                ts.twist.linear.x = 0.0

                ts.twist.angular.z = self.get_turn_speed(
                    angle_diff
                )

        # ======================================
        # STATE 5 : STOP
        # ======================================

        elif self.state == "STOP":

            ts.twist.linear.x = 0.0
            ts.twist.angular.z = 0.0

        self.cmd_pub.publish(ts)

    # ======================================
    # LiDAR 데이터 전처리
    # ======================================

    def read_scan(self, scan):

        points = []

        for i, distance in enumerate(scan.ranges):

            angle = self.normalize_angle(
                scan.angle_min
                + i * scan.angle_increment
            )

            # 시뮬레이션에서 감지 범위 내 장애물이 없는 경우
            if distance == float('inf'):
                distance = scan.range_max

            if not math.isfinite(distance):
                continue

            if not scan.range_min <= distance <= scan.range_max:
                continue

            points.append((angle, distance))

        return points

    # ======================================
    # 특정 방향의 LiDAR 거리 추출
    # ======================================

    def get_sector(
        self, points, center_deg, width_deg, scan
    ):

        center = math.radians(center_deg)
        width = math.radians(width_deg)

        distances = []

        for angle, distance in points:

            diff = self.normalize_angle(angle - center)

            if abs(diff) <= width:
                distances.append(distance)

        # 유효한 센서 데이터가 너무 적은 방향은 제외
        if scan.angle_increment == 0:
            return []

        expected = (
            2 * width / abs(scan.angle_increment)
        )

        if len(distances) < expected * 0.7:
            return []

        return distances

    # ======================================
    # 360도 탈출 방향 탐색
    # ======================================

    def find_escape_direction(self, points, scan):

        best_angle = None
        best_score = -float('inf')

        # 15도 간격으로 24개 방향 탐색
        for degree in range(
            -180, 180, self.search_angle
        ):

            angle = math.radians(degree)

            distances = self.get_sector(
                points,
                degree,
                self.search_width,
                scan
            )

            if not distances:
                continue

            min_dist = min(distances)

            # 장애물이 가까운 방향은 제외
            if min_dist <= self.escape_threshold:
                continue

            avg_dist = sum(
                min(d, self.max_search_distance)
                for d in distances
            ) / len(distances)

            # 최소 거리와 평균 거리를 함께 평가
            score = (
                min(min_dist, self.max_search_distance)
                + avg_dist
            )

            candidate_yaw = self.normalize_angle(
                self.current_yaw + angle
            )

            # 이전에 탈출에 실패한 방향에는 패널티 부여
            if self.failed_escape_yaw is not None:

                diff = abs(self.normalize_angle(
                    candidate_yaw
                    - self.failed_escape_yaw
                ))

                if diff < math.radians(45):
                    score -= 1.5

            # 비용이 비슷하면 불필요한 회전을 줄임
            score -= 0.05 * abs(angle)

            if score > best_score:

                best_score = score
                best_angle = angle

        return best_angle

    # ======================================
    # ESCAPE 상태 진입
    # ======================================

    def start_escape(self):

        if self.escape_count >= self.max_escape_count:

            self.stop_robot(
                "Maximum escape attempts reached"
            )

            return

        self.escape_count += 1

        self.state = "ESCAPE"

        self.escape_start_pos = (
            self.current_x,
            self.current_y
        )

        self.escape_start_time = self.get_clock().now()

        self.move_start_pos = None
        self.escape_heading = None

        self.get_logger().info(
            f"ESCAPE START: {self.escape_count}"
        )

    # ======================================
    # 회전 상태 진입
    # ======================================

    def start_turn(self, angle, state):

        self.target_yaw = self.normalize_angle(
            self.current_yaw + angle
        )

        self.turn_start_time = self.get_clock().now()

        self.state = state

    # ======================================
    # 이동 거리 계산
    # ======================================

    def get_distance(self, start_pos):

        return math.hypot(
            self.current_x - start_pos[0],
            self.current_y - start_pos[1]
        )

    # ======================================
    # 경과 시간 계산
    # ======================================

    def elapsed(self, start_time):

        return (
            self.get_clock().now() - start_time
        ).nanoseconds / 1e9

    # ======================================
    # 목표 각도에 따른 회전 속도
    # ======================================

    def get_turn_speed(self, angle_diff):

        speed = min(
            self.angular_speed,
            max(0.1, abs(angle_diff) * 1.5)
        )

        return speed if angle_diff > 0 else -speed

    # ======================================
    # 안전 정지
    # ======================================

    def stop_robot(self, reason):

        self.state = "STOP"
        self.get_logger().warn(reason)

    # ======================================
    # 각도 정규화
    # ======================================

    def normalize_angle(self, angle):

        return math.atan2(
            math.sin(angle),
            math.cos(angle)
        )


def main():

    rclpy.init()

    node = SimpleYawObstacleAvoider()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
