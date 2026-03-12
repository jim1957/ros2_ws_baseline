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
        #self.FK = ourFK.get_transform
        
        self.Transform = ourFK.Transform
        
        # 4. DEFINE MOTOR INDICES (Joints 1-6)
        self.motor_indices = [1, 2, 3, 4, 5, 6]

        # 5. EXTRACT JOINT LIMITS (BOUNDS) could be done directly see testcode
        self.joint_limits = ourFK.joint_limits 

        # Seed: Where the robot starts looking for a solution (Start at "all zeros")

        self.current_full_joints = [0.0] * len(self.motor_indices)  # Placeholder for full joint list
        self.max_joint_step = 0.03  # rad per callback
         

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

    # ------------------------------------------------------------
    # Orientation‑error function
    # ------------------------------------------------------------
    
    def rotation_error(self,R_ref, R_current):
        '''
        Computes the orientation error vector between two rotation matrices
        using the skew‑symmetric cross‑product formulation.
    
        The error is:
            e_o = 0.5 * ( R_current[:,0] × R_ref[:,0]
                        + R_current[:,1] × R_ref[:,1]
                        + R_current[:,2] × R_ref[:,2] )
    
        This produces a 3‑vector whose direction is the axis of rotation
        needed to align R_current with R_ref, and whose magnitude is small
        for small orientation errors.
    
        Parameters
        ----------
        R_ref : ndarray (3×3)
            Desired/target rotation matrix.
        R_current : ndarray (3×3)
            Current rotation matrix.
    
        Returns
        -------
        e_o : ndarray (3,)
            Orientation error vector.
        '''
    
        # Extract basis vectors (columns)
        x, y, z = R_current[:, 0], R_current[:, 1], R_current[:, 2]
        xd, yd, zd = R_ref[:, 0], R_ref[:, 1], R_ref[:, 2]
    
        # Skew‑symmetric orientation error
        e_o = 0.5 * (np.cross(x, xd) +
                     np.cross(y, yd) +
                     np.cross(z, zd))
    
        return e_o

    
        #%%
        # ------------------------------------------------------------
        # Jacobian
        # ------------------------------------------------------------
     
    def get_jacobian(self,q):
        '''
        Computes the 6×6 geometric Jacobian for a 6‑DOF serial manipulator
        using standard Denavit–Hartenberg (DH) parameters.
 
        The Jacobian maps joint velocities q̇ to end‑effector spatial velocity:
            [v; ω] = J(q) q̇
 
        Parameters
        ----------
        q : array-like, shape [6 x 1]
            Joint angles (radians) for each revolute joint.
 
        Returns
        -------
        J : ndarray, shape [6 x6]
            Geometric Jacobian. Top 3 rows = linear velocity terms,
            bottom 3 rows = angular velocity terms.
        '''
     # To call   T06 = Transform(0,6,q) 
     # T03 = Transform(0,3,q)
     # T24 = Transform(2,4,q)
     #T_curr = Transform(0,6,q) 
         # Base frame: identity transform
        T = np.eye(4)
 
        # z₀ and p₀ (axis and origin of base frame)
        z = [np.array([0, 0, 1])]
        p = [np.array([0, 0, 0])]
 
        for i in range(len(q)):
            
            # Accumulate transform
            T = T @ self.Transform(i,i+1,q)
            # Extract z_{i} axis and p_{i} origin of the new frame
            z.append(T[:3, 2])
            p.append(T[:3, 3])
 
         # End‑effector position
        pe = p[-1]
 
        # Allocate Jacobian
        J = np.zeros((6, 6))
 
        # Build each column J_i
        for i in range(6):
            # Linear velocity term for revolute joint:
            #   v_i = z_{i} × (p_e − p_{i})
            J[:3, i] = np.cross(z[i], pe - p[i])
 
            # Angular velocity term:
            #   ω_i = z_{i}
            J[3:, i] = z[i]
 
        return J
     
      
    
    # TODO
    # def objective_function(self, active_joints):
    #     """
    #     The 'Cost Function' for the optimizer.
    #     Goal: Return a low number if the robot is close to target, high if far away.
    #     """
    #     # TASK 1: MAP OPTIMIZER INPUT TO FULL ROBOT CHAIN
    #     # 'active_joints' only contains the 6 motor angles.
    #     # Create a list 'full_joints' that matches len(self.chain.links).
    #     # Fill the indices specified in self.motor_indices with values from active_joints.
        
    #     # TASK 2: CALCULATE FORWARD KINEMATICS
    #     # Use the chain object to find where the robot IS based on these angles.
    #     # Extract the current Position (XYZ) and Rotation (Matrix).
        
    #     # TASK 3: CALCULATE ERROR
    #     # Calculate the distance between the 'current' position and the 'target' position.
    #     # Calculate the difference between the 'current' rotation and 'target' rotation.
        
    #     # TASK 4: RETURN WEIGHTED COST
    #     # Return the total error. (Hint: Position error is usually weighted higher than rotation).
    #     return 0.0 

     # ------------------------------------------------------------
     # Numerical Inverse Kinematics
     # ------------------------------------------------------------   


    def solve_ik(self,target_pos, target_R, q_initial, tol=1e-3, max_iter=500):
        '''
        The problem can be decomposed because of the spherical wrist joint into 
        optimizing the position error and separately solving the orientation error 
        which is decoupled .  
        
        Parameters
        ----------
        target_pos : TYPE
            DESCRIPTION.
        target_R : TYPE
            DESCRIPTION.
        q_initial : TYPE
            DESCRIPTION.
        tol : TYPE, optional
            DESCRIPTION. The default is 1e-3.
        max_iter : TYPE, optional
            DESCRIPTION. The default is 500.
    
        Returns
        -------
        q : TYPE 6x1 vector
            DESCRIPTION. Theta's necessary to reach the specified postion and orientation
    
       '''
        
        
        q = q_initial.copy() # creates a brand-new, identical array in a different memory location.
        #print(f" theta {q}")
        lambda_damp = 0.05  # Damping factor for stability
        alpha = 0.6        # Step size (learning rate)
        
        for i in range(max_iter):
            #print(f"iteration = {i}")
            # 1. Get current Pose via Forward Kinematics
            
            # Full transform End Effector in world view
            
            T_curr = self.Transform(0,6,q) 
            #print(f" Current Position{T_curr}")

            p_curr = T_curr[:3, 3]
            R_curr = T_curr[:3, :3]
            
            # 2. Compute Position Error
            e_p = target_pos - p_curr
            
            # 3. Compute Orientation Error (Skew-Symmetric)
            # Extract columns (n, s, a)
            
            e_o = self.rotation_error (target_R, R_curr)
           
            # 4. Combine into 6x1 Error Vector
            error = np.concatenate([e_p, 0.2*e_o])  #equalize the units
            
            # Check convergence
            # seperate convergence criteria: position meters orientation in radians
            #if np.linalg.norm(e_p) < tol and np.linalg.norm(e_o) < tol:  
            if np.linalg.norm(e_p) < tol:
                #TODO eleiminate after testing
            #if np.linalg.norm(error) < tol:
                print(f"Converged in {i} iterations")
                self.get_logger().info(
                    f" FK Position {p_curr}. " )
                return q
            
            # 5. Calculate Jacobian and solve for dq
            J = self.get_jacobian(q)
            # Regurlarization/Damped Least Squares
            # HW04: dq = (J.T @ J + lambda^2 * I)^-1 @ J.T @ error
            # JJT_damp = J.T @ J + (lambda_damp**2) * np.eye(6)
            # dq = np.linalg.solve(JJT_damp, J.T @ error)
            JJT = J @ J.T 
            dq = J.T @ np.linalg.solve(JJT + lambda_damp**2 * np.eye(6), error)
            
            
            # 6. Update Joint Angles
            q = q + alpha * dq
            
            # 7. Apply joint limits after each iteration
            for j in range(6):
                q[j] = np.clip(q[j], self.joint_limits[j,0], self.joint_limits[j,1])
        
        # If maximum iteration reached then solver did not converge
    
        print ("Solver did not converge q guess returned")
        return q   #q_initial     

    def cartesian_callback(self, msg):
        '''
        Decomposes the input cartesian coordinates into a x,yz position vector [1x3] in meters, and
        Converts the roll pitch and yaw values into a Rotation matrix [3x3]
        Invokes the numerical solver which performs the inverse kinematics mapping
        desired pose (position and orientation) into joint angles of the robotic arm.
        These joint angles are saved to be used for the next update.                                                                                                )
    
        Parameters
        ----------
        cart_coord : TYPE [1 x 7]
            DESCRIPTION. Cartesian Coordinates [x,y,y,roll pitch yaw,time]
    
        Returns
        -------
        TYPE [1x6 ] 
            DESCRIPTION. Robot joint angle commands
    
        '''
        
        if len(msg.data) != 6:
            return

        # 1. PARSE INPUT (Convert mm/deg to m/rad)
        mm2m = 1
        deg2rad = 1
    
        target_pos = np.array(msg.data[0:3])*mm2m
        target_rpy = np.array(msg.data[3:6])*deg2rad
        roll = target_rpy[0]
        pitch = target_rpy[1]
        yaw = target_rpy[2]
        target_R = self.get_rotation_matrix(roll,pitch,yaw)
        
        # 2. SET TARGETS


        # 3. PREPARE SEED (Start from last known position)
        #q_0 = [self.current_full_joints[i] for i in self.motor_indices]
        q_0 = self.current_full_joints

        # TASK 5: RUN OPTIMIZATION
        # Use scipy.optimize.minimize().
        # You need to pass the objective function, the seed (x0), the method ('L-BFGS-B'), and the bounds.
        q_1 = self.solve_ik(target_pos, target_R, q_0, tol=1e-3, max_iter=500) #TODO determine the value of max_iter 500
        
        # TASK 6: PROCESS RESULT
        # If the optimization was successful (result.success):
        #   1. Update self.current_full_joints with the new solution.
        
        #   2. Publish the result to "/mirobot/command_joints".

        # Create Float64MultiArray, assign coords to .data, and publish
        q_prev = np.array(self.current_full_joints, dtype=float)
        q_target = np.array(q_1, dtype=float)
        dq = np.clip(q_target - q_prev, -self.max_joint_step, self.max_joint_step)
        q_cmd = q_prev + dq

        msg = Float64MultiArray()
        msg.data = q_cmd.tolist()
        self.joint_command_publisher.publish(msg)
        self.get_logger().info(
            f" Motor Joint Angles Commands {q_cmd}. " )
        self.current_full_joints = q_cmd.tolist()
        # Else:
        #   TODO here vs solver Log an error.
        pass


def main(args=None):
    rclpy.init(args=args)
    node = MirobotIKSolver()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()