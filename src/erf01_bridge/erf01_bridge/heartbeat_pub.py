import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class HeartbeatPublisher(Node):

    def __init__(self):
        super().__init__('heartbeat_publisher')
        self.pub = self.create_publisher(String, 'heartbeat', 10)
        self.timer = self.create_timer(1.0, self.timer_cb)
        self.count = 0

    def timer_cb(self):
        msg = String()
        msg.data = f'heartbeat {self.count}'
        self.pub.publish(msg)
        self.get_logger().info(msg.data)
        self.count += 1


def main():
    rclpy.init()
    node = HeartbeatPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
