import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import time



class processor(Node):
    def __init__(self):
        super().__init__('processor')
        self.subscription_ = self.create_subscription(String, '/demo_topic', self.callback, 10)
        self.subscription_

    def callback(self, msg):
            self.get_logger().info(f'Received: "{msg.data}"')

    def publish_message(self):
            elapsed = int(time.time() - self.start_time)
            
            msg.data = f"location is : {location[0], location[1]}{elapsed}"
    
            self.publisher_.publish(msg)
            self.get_logger().info(f'Publishing: "{msg.data}"')

def main():
    rclpy.init()
    node = processor()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()