#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
import math
import sys
import os
from std_msgs.msg import Float64MultiArray
# Add current package directory to path
sys.path.insert(0, os.path.dirname(__file__))
import ourFK


class MirobotIKSolver(Node):
    def __init__(self):
        super().__init__("mirobot_ik_solver")

        # 1. SUBSCRIBE TO CARTESIAN TARGETS (POSITION + ORIENTATION) [ YOU DON't NEED TO WRITE IT YET, COMPLETE IT AFTER YOU COMPLETE THE CARTESIAN SENDER FILE]
        self.target = self.create_subscription(Float64MultiArray, "/mirobot/command_cartesian", self.cartesian_callback, 10) 

        # 2. PUBLISH TO ROBOT DRIVER
        self.joint_command_publisher = self.create_publisher(Float64MultiArray, "/mirobot/command_joints", 10)

        # 3. LOAD ROBOT MODEL
        self.FK = ourFK.get_transform
        # 4. DEFINE MOTOR INDICES (Joints 1-6)
        self.motor_indices = [1, 2, 3, 4, 5, 6]

        # 5. EXTRACT JOINT LIMITS (BOUNDS) could be done directly see testcode
        self.joint_limits = ourFK.joint_limits 

        # Adjustable parameters for the optimization process
        self.position_weight = 1.0  # Weight for position error
        self.rotation_weight = 0.8  # Weight for rotation error
        self.lambda_regularize = 0.001  # Regularization term to prevent large jumps in joint angles
        self.max_steps = 200  # Maximum number of optimization steps
        self.learning_rate = 0.1  # Step size for gradient descent

        
        # Seed: Where the robot starts looking for a solution (Start at "all zeros")
        # ???? where it currently is.????
        #self.current_full_joints = [0.0] * len(self.motor_indices)  # Placeholder for full joint list
        self.timer.sleep(3.0)  # Sleep for 3 seconds then home to zero position
        msg = Float64MultiArray()
        msg.data = [0,0,0,0,0,0]
        self.angle_publisher.publish(msg)
        self.get_logger().info(f"Homing robot to zero position.")
        self.timer.sleep(5.0)  # Sleep for 5 seconds then start IK")
        self.get_logger().info("Gradient IK Solver Ready.")
        T06 = ourFK.Transform(0,6,msg.data)
        self.current_position = T06[0:3, 3]  # Extract XYZ from the transformation matrix
        self.current_q = msg.data

    def get_rotation_matrix(self, r, p, y):
        """Helper to convert Euler angles to a Rotation Matrix."""
        cx, sx = math.cos(r), math.sin(r)
        cy, sy = math.cos(p), math.sin(p)
        cz, sz = math.cos(y), math.sin(y)
        Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
        Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
        Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
        return Rz @ Ry @ Rx

    def objective_function(self, active_joints):
        """
        The 'Cost Function' for the optimizer.
        Goal: Return a low number if the robot is close to target, high if far away.
        """
        # TASK 1: MAP OPTIMIZER INPUT TO FULL ROBOT CHAIN
        # 'active_joints' only contains the 6 motor angles.
        # Create a list 'full_joints' that matches len(self.chain.links).
        # Fill the indices specified in self.motor_indices with values from active_joints.
        
        # TASK 2: CALCULATE FORWARD KINEMATICS
        # Use the chain object to find where the robot IS based on these angles.
        # Extract the current Position (XYZ) and Rotation (Matrix).
        
        # TASK 3: CALCULATE ERROR
        # Calculate the distance between the 'current' position and the 'target' position.
        # Calculate the difference between the 'current' rotation and 'target' rotation.
        
        # TASK 4: RETURN WEIGHTED COST
        # Return the total error. (Hint: Position error is usually weighted higher than rotation).
        return 0.0 

    def cartesian_callback(self, msg):
        if len(msg.data) != 6:
            return

        # 1. PARSE INPUT (Convert mm/deg to m/rad)
        target_x = msg.data[0]
        target_y = msg.data[1]
        target_z = msg.data[2]
        #pure pursuit always returns a [0,0,0] orientation since no way to set it 
        #    unless hard coded in the pure pursuit node.
        target_roll = math.radians(msg.data[3])
        target_pitch = math.radians(msg.data[4])
        target_yaw = math.radians(msg.data[5])
        target_rotation = self.get_rotation_matrix(target_roll, target_pitch, target_yaw)

        # 2. SET TARGETS
        Rdes = target_rotation
        pdes = np.array([target_x, target_y, target_z])

        # 3. PREPARE SEED (Start from last known position)
        #   is self.current_position with self.current_q will update after optimization is done.


        # TASK 5: RUN OPTIMIZATION
        # Use scipy.optimize.minimize().
        # You need to pass the objective function, the seed (x0), the method ('L-BFGS-B'), and the bounds.
        

        
        # TASK 6: PROCESS RESULT
        # If the optimization was successful (result.success):
        #   1. Update self.current_full_joints with the new solution.
        #   2. Publish the result to "/mirobot/command_joints".
        # Else:
        #   Log an error.
        pass


def main(args=None):
    rclpy.init(args=args)
    node = MirobotIKSolver()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()