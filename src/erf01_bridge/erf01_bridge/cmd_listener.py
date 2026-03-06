import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class CmdListener(Node):

    def __init__(self):
        super().__init__('cmd_listener')
        self.sub = self.create_subscription(
            Twist,
            'cmd_vel',
            self.cb,
            10
        )

    def cb(self, msg):
        self.get_logger().info(
            f'cmd_vel vx={msg.linear.x:.2f} wz={msg.angular.z:.2f}'
        )


def main():
    rclpy.init()
    node = CmdListener()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
