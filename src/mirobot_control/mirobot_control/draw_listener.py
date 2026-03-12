import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState


class DrawListner(Node):
    def __init__(self):
        super().__init__("draw_listner")

        # 1. ROS Setup
        self.draw_msg = self.create_subscription(Float64MultiArray, "/mirobot/target_path", self.draw_msg_callback, 10)
        
    def draw_msg_callback(self, msg):
            # This callback is called whenever a new path message is received.
            # The message contains a list of waypoints (x1, y1, x2, y2, ...).
            # You can use this data to visualize the path in RViz or for debugging.
            waypoints = msg.data
            self.get_logger().info(f"Received Path with {len(waypoints)//2} waypoints: {waypoints}")
            formatted_waypoints = ", ".join([f"{wp:.4f}" for wp in waypoints])
            self.get_logger().info(f"Received Path with {len(waypoints)//2} waypoints: {formatted_waypoints}")

def main(args=None):
    rclpy.init(args=args)
    node = DrawListner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
