#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import math
from ament_index_python.packages import get_package_share_directory
import os
import sys
import ikpy.chain
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

# Add current package directory to path
sys.path.insert(0, os.path.dirname(__file__))
import ourFK

class GuiBridge(Node):
    def __init__(self):
        super().__init__("gui_bridge")

        # TASK 1: LOAD ROBOT MODEL (URDF)
        # Use get_package_share_directory to find "mirobot_description"
        # Load the chain using ikpy.chain.Chain.from_urdf_file()
        pkg_share = get_package_share_directory("mirobot_description")
        urdf_path = os.path.join(pkg_share, 'urdf', 'mirobot_description.urdf')
        self.chain = ikpy.chain.Chain.from_urdf_file(urdf_path)

        # TASK 2: SETUP COMMUNICATION
        # Create a Subscriber to Joint States from GUI (NOTE: You should subscribe to a different topic than the real robot to avoid conflicts, you can remap the topic when running joint state publisher gui)
        # when JSP is run the topic /joint_states must be remapped to /joint_states_gui
        self.create_subscription(JointState, "/joint_states_gui", self.listener_callback, 10)
        # Create a Publisher to Robot Driver
        self.joint_command_publisher = self.create_publisher(Float64MultiArray, "/mirobot/command_joints", 10)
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
        #choose forward kinematics source: ikpy or ourFK or both for comparison
        fkSource = "both"
        # TASK 3: BRIDGE THE MESSAGE
        # The GUI sends a JointState message (msg.position).
        # Create the new message, populate .data, and publish it.
        joint_command_msg = Float64MultiArray()
        joint_command_msg.data = msg.position
        self.joint_command_publisher.publish(joint_command_msg)
        # TASK 4: CALCULATE FORWARD KINEMATICS
        # Use self.chain.forward_kinematics() to get the 4x4 transformation matrix.
        # Note: You might need to prepend 0.0 to the joints list to account for the base link.
        if fkSource == "ikpy" or fkSource == "both":
            T = self.chain.forward_kinematics([0.0] +list(msg.position))
        # TASK 5: EXTRACT & PRINT
        # Extract X, Y, Z from the matrix (Index [0,3], [1,3], [2,3])
            x, y, z = T[0, 3], T[1, 3], T[2, 3]
        # Use the helper function above to get rotation.
            roll, pitch, yaw = self.rotation_matrix_to_euler(T[0:3, 0:3])
            self.get_logger().info(f"End Effector Pose (ikpy): X={x:.4f}, Y={y:.4f}, Z={z:.4f}, "
                               f"Roll={roll:.2f}, Pitch={pitch:.2f}, Yaw={yaw:.2f}")
        # Log the result to the console.
        if fkSource == "ourFK" or fkSource == "both":
            T_ourFK = ourFK.Transform(0,6,list(msg.position))
        # TASK 5: EXTRACT & PRINT
        # Extract X, Y, Z from the matrix (Index [0,3], [1,3], [2,3])
            x, y, z = T_ourFK[0, 3], T_ourFK[1, 3], T_ourFK[2, 3]
        # Use the helper function above to get rotation.
            roll, pitch, yaw = self.rotation_matrix_to_euler(T_ourFK[0:3, 0:3])
            self.get_logger().info(f"End Effector Pose (ourFK): X={x:.4f}, Y={y:.4f}, Z={z:.4f}, "
                               f"Roll={roll:.2f}, Pitch={pitch:.2f}, Yaw={yaw:.2f}")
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
