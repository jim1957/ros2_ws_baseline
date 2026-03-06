#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import math


class GuiBridge(Node):
    def __init__(self):
        super().__init__("gui_bridge")

        # TASK 1: LOAD ROBOT MODEL (URDF)
        # Use get_package_share_directory to find "mirobot_description"
        # Load the chain using ikpy.chain.Chain.from_urdf_file()
        # self.chain = ...

        # TASK 2: SETUP COMMUNICATION
        # Create a Subscriber to Joint States from GUI (NOTE: You should subscribe to a different topic than the real robot to avoid conflicts, you can remap the topic when running joint state publisher gui)
        # Create a Publisher to Robot Driver

        self.get_logger().info("GUI Bridge with FK Feedback Started.")

    def rotation_matrix_to_euler(self, R):
        """
        Helper: Converts a 3x3 Rotation Matrix to Euler Angles (Roll, Pitch, Yaw).
        """
        sy = math.sqrt(R[0, 0] * R[0, 0] + R[1, 0] * R[1, 0])
        singular = sy < 1e-6

        if not singular:
            x = math.atan2(R[2, 1], R[2, 2])
            y = math.atan2(-R[2, 0], sy)
            z = math.atan2(R[1, 0], R[0, 0])
        else:
            x = math.atan2(-R[1, 2], R[1, 1])
            y = math.atan2(-R[2, 0], sy)
            z = 0

        return [math.degrees(x), math.degrees(y), math.degrees(z)]

    def listener_callback(self, msg):
        # TASK 3: BRIDGE THE MESSAGE
        # The GUI sends a JointState message (msg.position).
        # Create the new message, populate .data, and publish it.
        pass

        # TASK 4: CALCULATE FORWARD KINEMATICS
        # Use self.chain.forward_kinematics() to get the 4x4 transformation matrix.
        # Note: You might need to prepend 0.0 to the joints list to account for the base link.

        # TASK 5: EXTRACT & PRINT
        # Extract X, Y, Z from the matrix (Index [0,3], [1,3], [2,3])
        # Use the helper function above to get rotation.
        # Log the result to the console.


def main(args=None):
    rclpy.init(args=args)
    node = GuiBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
