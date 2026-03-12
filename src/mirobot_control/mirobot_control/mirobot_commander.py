#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


class MirobotSender(Node):
    def __init__(self):
        super().__init__("mirobot_commander")

        # WRITE YOUR PUBLISHER HERE TO PUBLISH JOINTS
        self.angle_publisher = self.create_publisher(
            Float64MultiArray, "/mirobot/command_joints", 10
        )

        self.sequence = [
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.5, -0.2, 0.2, 0.0, 0.0, 0.0],
            [-0.5, 0.3, 0.5, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        ]
        self.index = 0
        self.move_interval_sec = 5.0
        self.timer = self.create_timer(1.0, self._execute_sequence)

        self.get_logger().info("Sender Node Ready.")

    def send_joints(self, joints):
        """
        joints: list of 6 floats (radians)
        """
        # WRITE YOUR PUBLISHING CODE HERE TO PUBLISH JOINTS
        msg = Float64MultiArray()
        msg.data = joints
        self.angle_publisher.publish(msg)
        self.get_logger().info(f"Sent joints: {joints}")

        return

    def _execute_sequence(self):
        self.timer.cancel()

        if self.index >= len(self.sequence):
            self.get_logger().info("Joint sequence complete.")
            self.destroy_node()
            rclpy.shutdown()
            return

        self.send_joints(self.sequence[self.index])
        self.index += 1
        self.timer = self.create_timer(self.move_interval_sec, self._execute_sequence)


def main(args=None):
    rclpy.init(args=args)
    sender = MirobotSender()

    try:
        rclpy.spin(sender)
    except KeyboardInterrupt:
        if rclpy.ok():
            sender.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
