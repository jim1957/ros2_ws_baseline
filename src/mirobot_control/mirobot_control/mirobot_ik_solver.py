#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
import math


class MirobotIKSolver(Node):
    def __init__(self):
        super().__init__("mirobot_ik_solver")

        # 1. SUBSCRIBE TO CARTESIAN TARGETS (POSITION + ORIENTATION) [ YOU DON't NEED TO WRITE IT YET, COMPLETE IT AFTER YOU COMPLETE THE CARTESIAN SENDER FILE]


        # 2. PUBLISH TO ROBOT DRIVER
        

        # 3. LOAD ROBOT MODEL


        # 4. DEFINE MOTOR INDICES (Joints 1-6)
        self.motor_indices = [1, 2, 3, 4, 5, 6]

        # 5. EXTRACT JOINT LIMITS (BOUNDS)


        # Seed: Where the robot starts looking for a solution (Start at "all zeros")


        self.get_logger().info("Gradient IK Solver Ready.")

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


        # 2. SET TARGETS


        # 3. PREPARE SEED (Start from last known position)
        x0 = [self.current_full_joints[i] for i in self.motor_indices]
        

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