import rclpy
from rclpy.node import Node
from custom_interfaces.srv import MoveRobot
import math

class MoveRobotServer(Node):
    def __init__(self):
        super().__init__('srv_server')

        self.srv = self.create_service(MoveRobot, '/move_robot', self.srv_callback)
        self.get_logger().info('Srv Server Ready.')

    def srv_callback(self, request, response):
        rad = math.radians()
        request.distance.distance * math.cos(math.radians(request.current_pose.theta))
        response.result_pose.x = request.distance.distance * math.cos(math.radians(request.current_pose.theta))
        response.result_pose.y = request.distance.distance * math.sin(math.radians(request.current_pose.theta))
        response.success = request.current_pose.x
        
        self.get_logger().info(f'Sending back response: [x : {response.result_pose.x}, y : {response.result_pose.y}, success]')
        
        return response


def main():
    rclpy.init()
    node = MoveRobotServer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
