# -*- coding: utf-8 -*-
"""
Created on Tue Mar  3 05:59:46 2026

@author: 18023

Purpose:  Sandbox to 
1. Validate D_H parameters that were measured from our 6DOF robotic arm
2. ImplementForward Kinematics using D-H transforms appled toeach joint 
    a. Intrinsic so multiplication from right
    b. Standard rotation R(theta,alpha) = R_x(theta) @ R_x(alpha)
    c. Want end effector pose (position and orientation) based upon rotation angles 
        (about the z axis) at each joint.
    d. T = ^0T_6 = ^0T_1 @ ^1T_2 @ ^2T_3 @ ^3T_4 @ ^4T_5 ^5T_6   [4 x 4] 
    e. Resulting transformation matrix T has within it a [3 x 3] Rotation matrix 
        ( R = rows of T from 0 upto 3, columns 0 upto 3) representing 
        the end effortor orientation WRT world reference.  
            i. Each column of this matix represents the orientaion of the x-axis, y-axis z axis
                of the end effectors frame of reference WRT worlds frame
            ii. Often referenced as Normal Slide Approach n,s,a
                    n used for Yaw, s not used, a used for roll and pitch 
            iii. Orhtanormal basis vectors
            iv. Well formed R @ R.T = 1, and det(R) = 1
            v. Geometric intepretation, columns expressed in the world frame
                - Column 0 Joint x - axis in world coordinates
                - Column 1 Joint y-axis in world coordinates
                - Column 2 Joint z - axis in world coordinates
                
             vi, Euler angles also can be represented by a Rotation matrix.  For ZYX Euler Sequence 
                R = R_z((Yaw) @ R_y(pitch) @ R_x (roll) 
                        Pitch = -arcsin(R_2_0)  approaxh vector x component
                            Gibal lock occurs when -arcsin(1) = -90 degree roll and yaw no longer independent.
                        Roll = arctan2 (R_2_1,R_2_2) about the x axis,approach vectors y and z components 
                        Yaw = arctan2 ((R_1_0, R_0_0) about the z axis normal vectors x y components
                                       
    f. Position information of the end effoector relativeto the world frame of referenceis encoded
        in T. ( P = rows of T from 0 upto 3, column 3) representing world x, y and z position.
        i. Position information driven mostly by Joints 1 through and including 3
        ii. Remaining joints 4-6 form a "Spherical Wrist" (rotate bend tool end) axis all 
            intersect at wrist center.  Determines the end-effector orientation
        
            
 3. ImplementForward Kinematics using URDF transforms
     a. URDF uses Intrinsic rotations (rotate about the current joint axes)
           - roll about X
           - then pitch about Y
           - then yaw about Z

     b. Intrinsic RPY order is then done by post multiplying :
           R=R_z(yaw) @ R_y(pitch) @ R_x(roll)
           
     c. Noticed that all rotations of the URDF are about the z axis, all CCW with exception of 1 joint which is CW
        This simplifies transformation the generation of the transformation matirx, but requires along with joint data,
        a the sign for direction of z- axis rotation
        
     d. Extracted the parameters form URDF file into a Joint Class
        
 4. Jacobian
     a.
     
     
     
     
     Maps joint velocity vector theta_dot to end effector Twist x_dot = V = [theta_dot,x_dot].T = J(theta) @ theta_dot
     b Want this form of the Jacobian to be used in Inverse Kinematics 
     
     Column 0 — Joint 1 (Base yaw)
         Axis: 𝑧_0 = [0,0,1] (vertical)
         Origin: 𝑝_0 = [0,0,0]
         Linear part: 𝑣_1=𝑧0 × (𝑝𝑒−𝑝0) This is a horizontal vector perpendicular to the base axis, pointing tangentially around the base.
         Angular part:𝜔1=𝑧0 
         
         Joint 1 sweeps the entire arm around the vertical axis, so its linear effect grows with the horizontal 
         distance to the end effector.

"""
# HP desktop computer
#File name C:\Users\18023\OneDrive\Documents\EE5560\Homework\Robot_KInematics.py

#%%

import numpy as np

joint_limits = np.array([[-1.7453, 2.7925],
                         [-0.5235, 1.2217],
                         [-2.9671, 1.0472],
                         [-1.57, 1.57],
                         [-1.57,0.0],
                         [-1.57, 1.57]])

def get_transform(thetas):
    xyz=np.array([[0, 0, 0.065406],
              [0.029687, -0.022, 0.061593],
              [0.108, 0, -0.0094471],
              [0.020001, 0.10743, 0.031439],
              [0, -0.010414, 0.06155],
              [0, -0.01628, 0.010525]
              ])
    '''rpy=np.array([[0, 0, 0],
              [3.1402, -1.5708, 1.5722],
              [0, 0, 0],
              [-1.5708, 0, 0],
              [1.5708, -1.5708, -3.1416],
              [-1.5708, 0, 0]
              ])
    '''
    csrpy = np.array([[1, 1, 1, 0, 0, 0],
                     [-1, 0, 0, 0, -1, 1],
                     [1, 1, 1, 0, 0, 0],
                     [0, 1, 1, -1, 0, 0],
                     [0, 0, -1, 1, -1, 0],
                     [0, 1, 1, -1, 0, 0]])
    
    axis = np.array([1,1,1,1,-1,1])  # joint axis (z-axis)
    T = np.eye(4)
    for i in range(6):
        cr,cp,cy,sr,sp,sy = csrpy[i]
        #roll, pitch, yaw = rpy[i]
        angle = axis[i] * thetas[i]
        '''cr = np.cos(roll)
        sr = np.sin(roll)
        cp = np.cos(pitch)
        sp = np.sin(pitch)
        cy = np.cos(yaw)
        sy = np.sin(yaw)
        '''
        ca = np.cos(angle)
        sa = np.sin(angle)
        T_i = np.array([
            [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr, xyz[i][0]],
            [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr, xyz[i][1]],
            [-sp, cp*sr, cp*cr, xyz[i][2]],
            [0, 0, 0, 1]
        ]) @ np.array([
            [ca, -sa, 0, 0],
            [sa, ca, 0, 0],
            [0, 0, 1, 0],
            [0, 0, 0, 1]
        ])
        T = T @ T_i
    return T

print("\nFinal End-Effector Transform:")

thetas = [0, 0.3, 0, 0.4, 0, 0]  

T_final = get_transform(thetas)
for row in T_final:
    print([f"{element:.4f}" for element in row])

#%%
import numpy as np

# ------------------------------------------------------------
# Denavit–Hartenberg homogeneous transformation matrix
# ------------------------------------------------------------
def dh_transform(a, alpha, d, theta):
    """
    Compute the standard DH transformation matrix for one joint.

    Parameters:
        a     : Link length (distance along x_i)
        alpha : Link twist (rotation about x_i)
        d     : Link offset (distance along z_{i-1})
        theta : Joint angle (rotation about z_{i-1})

    Returns:
        4×4 homogeneous transformation matrix (numpy array)
    """
    ca, sa = np.cos(alpha), np.sin(alpha)
    ct, st = np.cos(theta), np.sin(theta)

    return np.array([
        [ ct, -st*ca,  st*sa, a*ct ],
        [ st,  ct*ca, -ct*sa, a*st ],
        [  0,     sa,     ca,    d ],
        [  0,      0,      0,    1 ]
    ])

# ------------------------------------------------------------
# URDF homogeneous transformation matrix (Intrinsic)
# ------------------------------------------------------------
def urdf_transform(xyz, rpy):

    '''
  URDF uses Intrinsic rotations (rotate about the current joint axes)
      - roll about X
      - then pitch about Y
      - then yaw about Z

  Intrinsic RPY order is then done by post multiplying :
      R=R_z(yaw) @ R_y(pitch) @ R_x(roll)

    Parameters
    ----------
    xyz : TYPE
        DESCRIPTION.
    rpy : TYPE
        DESCRIPTION. 

    Returns
    -------
    T : TYPE [4 x 4]
        DESCRIPTION. Homogeneious transformation matrix ( Rotation and translation)

    '''
    roll,pitch,yaw = rpy
    x,y,z = xyz
    
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)

    Rz = np.array([[cy, -sy, 0],
                   [sy,  cy, 0],
                   [ 0,   0, 1]])

    Ry = np.array([[ cp, 0, sp],
                   [  0, 1,  0],
                   [-sp, 0, cp]])

    Rx = np.array([[1,  0,   0],
                   [0, cr, -sr],
                   [0, sr,  cr]])

    rotation =  Rz @ Ry @ Rx
    
    
    T = np.eye(4)
    T[:3, :3] = rotation
    T[:3, 3] = np.array(xyz)
     
    return T

# ------------------------------------------------------------
# Conversion of the URDF file to a Joint Class
# ------------------------------------------------------------

class Joint:
    def __init__(self, name, parent, child, xyz, rpy, axis):
        '''
        
        Parameters
        ----------
        name : TYPE
            DESCRIPTION.  Joint name index i + 1
        parent : TYPE
            DESCRIPTION.
        child : TYPE
            DESCRIPTION.
        xyz : TYPE: joints[i].xyz, [3x1]
            DESCRIPTION. Position values in units of meters
        rpy : TYPE
            DESCRIPTION. Units radians
        axis : TYPE
            DESCRIPTION.  Axis of rotation (x,y,z)
        T_origin: Type joints[i].T_origin, [4 x 4]    
            DESCRIPTION:  Transformation matrix about joints origin (Intrinsic)  Homogeneous Rotation and Translation 
        -------
        None.

        '''
        self.name = name
        self.parent = parent
        self.child = child
        self.xyz = np.array(xyz)
        self.rpy = np.array(rpy)
        self.axis = np.array(axis)  
        self.T_origin = urdf_transform(xyz, rpy)
    def __repr__(self):
        return f"Joint(name={self.name}, rpy={self.rpy})"

        
        
joints = [

    Joint(
        name="joint1",
        parent="base_link",             
        child="Link1",
        xyz=[0, 0, 0.065406],
        rpy=[0, 0, 0],
        axis=[0, 0, 1]
    ),

    Joint(
        name="joint2",
        parent="Link1",
        child="Link2",
        xyz=[0.029687, -0.022, 0.061593],
        rpy=[3.1402, -1.5708, 1.5722],
        axis=[0, 0, 1]
    ),

    Joint(
        name="joint3",
        parent="Link2",
        child="Link3",
        xyz=[0.108, 0, -0.0094471],
        rpy=[0, 0, 0],
        axis=[0, 0, 1]
    ),

    Joint(
        name="joint4",
        parent="Link3",
        child="Link4",
        xyz=[0.020001, 0.10743, 0.031439],
        rpy=[-1.5708, 0, 0],
        axis=[0, 0, 1]
    ),

    Joint(
        name="joint5",
        parent="Link4",
        child="Link5",
        xyz=[0, -0.010414, 0.06155],
        rpy=[1.5708, -1.5708, -3.1416],
        axis=[0, 0, -1]                     #Note Rotation about neg z axis
    ),

    Joint(
        name="joint6",
        parent="Link5",
        child="Link6",
        xyz=[0, -0.01628, 0.010525],
        rpy=[-1.5708, 0, 0],
        axis=[0, 0, 1]
    )
] 
#%%
joints[5].rpy
print (f"{joints[5].T_origin}:2f")

#%%

# ------------------------------------------------------------
# Forward kinematics for the 6‑DOF arm using URDF
# ------------------------------------------------------------
def forward_kinematics_DH(q):
    """
    Compute the forward kinematics of the 6‑DOF arm using DH parameters.

    Parameters:
        q : list or array of 6 joint angles [q1, q2, q3, q4, q5, q6]

    Returns:
        4×4 homogeneous transformation matrix of the end effector.
    """

    # Start with identity transform
    T = np.eye(4)

    # DH table: (a_i, alpha_i, d_i, theta_i)
    # Units: a_i and d_i in inches, angles in radians.
    # Some joints include fixed offsets (e.g., +pi/2).
    # Position measuremetns in inches
    
    # DH = [
    #     (1,   np.pi/2, 5,   q[0] + 0),
    #     (4.2, 0,       0,   q[1] + np.pi/2),
    #     (0.9, np.pi/2, 0,   q[2] + 0),
    #     (0,  -np.pi/2, 6.6, q[3] + 0),
    #     (0,  -np.pi/2, 0,   q[4] - np.pi/2),
    #     (0,   0,       0.5, q[5] + 0),
    # ]

    # Measurements in meters 
    # DH @ np.array([0.0254,0,0,0])
    # TODO bad practice same info in two places 

    DH = [
        (0.0254,   np.pi/2,     0.127,      q[0] + 0),
        (0.1067,    0,          0,          q[1] + np.pi/2),
        (0.0229,   np.pi/2,     0,          q[2] + 0),
        (0,        -np.pi/2,    0.1676,     q[3] + 0),
        (0,        -np.pi/2,     0,         q[4] - np.pi/2),
        (0,         0,          0.0127,     q[5] + 0),
    ]


    # Multiply transforms sequentially
    i = 1
    for a, alpha, d, theta in DH:
        T = T @ dh_transform(a, alpha, d, theta)
        print(f"T({i}) ={T}")
        i = i +1
        
    return T
#%%
# ------------------------------------------------------------
# Forward kinematics for the 6‑DOF arm using URDF
# ------------------------------------------------------------
def forward_kinematics_URDF(q):

    '''
    Forward kinematics using URDF joint objects.
    
    Parameters
    ----------
    q : TYPE: array-like
        DESCRIPTION. Joint angles [q1..q6]
    joints : TYPE: list
        DESCRIPTION. Joint objects in kinematic order
    
    Returns
    -------
    T : TYPE: Array [4x4]
        DESCRIPTION. End-effector pose (orientation and position) 
        
        The joints class has a transform associated with it's joint'
        Our robot is an open frame 6 DOF arm with all rotations about the z axis, one of which is 
        CW negative direction.
        
        In the "For Loop" I am walking away from the origin updating each transform with it's associated theta angle
        then post multiplying by the results of the previous iterations.
    
    '''
    def rotation_z(theta,sign):
        '''
        Rotation about the z axis, justified by all joints roatating about this axis
        TODO rectify sign of one joint, fix by 

        Parameters
        ----------
        theta : TYPE
            DESCRIPTION.

        Returns
        -------
        T : TYPE: [4 x 4]
            DESCRIPTION.

        '''
        c, s = np.cos(theta*sign), np.sin(theta*sign)
        Rz = np.array([[c, -s, 0],
                  [s,  c, 0],
                  [0,  0, 1]])
        A= np.eye(4)
        A[:3, :3] = Rz
        return A
     
    T = np.eye(4)
    
    for i, joint in enumerate(joints):
        # Fixed transform from parent link to joint frame
        #print(f"i={i},joint = {joint}")
        # Rotation about joint axis, and translation
        T = T @ (joint.T_origin @ rotation_z(q[i],joint.axis[2]))
        #print(f"Joint {i+1} origin:",T[:3,3]*39.37)
        print(f"T({i+1}) ={T}")
        #print(f"Joint {i+1}: angle={q[i]*57.32:.3f} degrees, position ={T[:3,3]} meters")
    
    return T

print("\nFinal End-Effector Transform:")

thetas = [0, 0.3, 0, 0.4, 0, 0]  

T_final = forward_kinematics_URDF(thetas)
for row in T_final:
    print([f"{element:.4f}" for element in row])


   
    
'''
thetas = [0, 0.3, 0, 0.4, 0, 0]  

ourFK.py Results

['0.9553', '0.1151', '0.2722', '0.2245']
['0.0000', '0.9211', '-0.3894', '0.0062']
['-0.2955', '0.3720', '0.8799', '0.1850']
['0.0000', '0.0000', '0.0000', '1.0000']

forward_kinematics_URDF(q)

['0.9553', '0.1151', '0.2722', '0.2245']
['0.0000', '0.9211', '-0.3894', '0.0062']
['-0.2955', '0.3720', '0.8799', '0.1850']
['0.0000', '0.0000', '0.0000', '1.0000']

q_L_wrist_down = np.array([0.785, 0.785, -0.785, 0, 1.57, 0]) 

['0.0006', '-0.7068', '0.7074', '0.1831']
['0.0006', '0.7074', '0.7068', '0.1828']
['-1.0000', '0.0000', '0.0008', '0.2234']
['0.0000', '0.0000', '0.0000', '1.0000']

ourFK.py Results

T_final = forward_kinematics_URDF(q_L_wrist_down )
['0.0006', '-0.7068', '0.7074', '0.1831']
['0.0006', '0.7074', '0.7068', '0.1828']
['-1.0000', '-0.0000', '0.0008', '0.2234']
['0.0000', '0.0000', '0.0000', '1.0000']
'''
#%%


# ------------------------------------------------------------
# Orientation‑error function
# ------------------------------------------------------------

def rotation_error(R_ref, R_current):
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
.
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
import numpy as np

# parameters are from .URDF file and converted to 
#           DH parameters (Tested in testcode/DHfromURDF.py)

joint_limits = np.array([[-1.7453, 2.7925],
                         [-0.5235, 1.2217],
                         [-2.9671, 1.0472],
                         [-1.57, 1.57],
                         [-1.57,0.0],
                         [-1.57, 1.57]])

def Transform(li, ui, q):
    """
    Computes ForwardTransformation Matrix based on classic DH parameters and
    joint angles
    Parameters:
        li and ui such than result is T_li_ui 
                (li ranges from 0 to 5 and ui ranges from li+1 to 6)
        q: rotation about z-axis (radians) must be a list of all six angles
    
    Returns:
    4x4 transformation matrix
    """
    xyz=np.array([[0, 0, 0.065406],   # from URDF, in meters
              [0.029687, -0.022, 0.061593],
              [0.108, 0, -0.0094471],
              [0.020001, 0.10743, 0.031439],
              [0, -0.010414, 0.06155],
              [0, -0.01628, 0.010525]
              ])
    d1 = xyz[0,2]+xyz[1,2]
    d4 = xyz[3,1]+xyz[4,2]
    d6 = xyz[5,1]
    a1 = xyz[1,0]
    a2 = xyz[2,0]
    a3 = xyz[3,0]
    cDH = np.array([[ -np.pi/2, a1,  d1,        0],
                    [       0, a2,   0, -np.pi/2],
                    [-np.pi/2, a3,   0,        0],
                    [ np.pi/2,  0,  d4,        0],
                    [ np.pi/2,  0,   0,  np.pi/2],
                    [       0,  0, d6,        0]
                ])
    T = np.eye(4)
    for i in range(li,ui):
        theta = q[i] + cDH[i,3]
        alpha = cDH[i,0]
        a = cDH[i,1]
        d = cDH[i,2]
        T_i = np.array([
            [np.cos(theta), -np.sin(theta)*np.cos(alpha), np.sin(theta)*np.sin(alpha), a*np.cos(theta)],
            [np.sin(theta), np.cos(theta)*np.cos(alpha), -np.cos(theta)*np.sin(alpha), a*np.sin(theta)],
            [0, np.sin(alpha), np.cos(alpha), d],
            [0, 0, 0, 1]
        ])
        T = T @ T_i
    return T

#%%
# ------------------------------------------------------------
# Jacobian
# ------------------------------------------------------------

def get_jacobian(q):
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
        T = T @ Transform(i,i+1,q)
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

# Example: Jacobian at zero configuration
q_0 = np.array([0,0,0,0,0,0])
Jacobian_with_zero_input = get_jacobian(q_0)



#%%

import numpy as np


def solve_ik(target_pos, target_R, q_initial, tol=1e-3, max_iter=500):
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
     
    joint_limits = np.array([[-1.7453, 2.7925],
                             [-0.5235, 1.2217],
                             [-2.9671, 1.0472],
                             [-1.57, 1.57],
                             [-1.57,0.0],
                             [-1.57, 1.57]])
     
   
    
   
    
   
    
    q = q_initial.copy() # creates a brand-new, identical array in a different memory location.
    # Rather the return the q_initial when solver does not converge, return instead the q that gave the best results, lowest error
    q_with_lowest_error = q_initial.copy()
    lowest_error = np.linalg.norm([260,260,260])
    #print(f" theta {q}")
    lambda_damp = 0.05  # Damping factor for stability
    alpha = 0.6        # Step size (learning rate)
    
    for i in range(max_iter):
        #print(f"iteration = {i}")
        # 1. Get current Pose via Forward Kinematics
        #T_curr = forward_kinematics_DH(q) # q  T_curr [4x4]
        #T_curr = get_transform(q)
        
        # To call   T06 = Transform(0,6,q) 
        # T03 = Transform(0,3,q)
        # T24 = Transform(2,4,q)
        T_curr = Transform(0,6,q) 
        #print(f" Current Position{T_curr}")
        #T_curr = forward_kinematics_URDF(q)
        p_curr = T_curr[:3, 3]
        R_curr = T_curr[:3, :3]
        
        # 2. Compute Position Error
        e_p = target_pos - p_curr
        
        #2a.  Update the q with the best results
        error = np.linalg.norm(e_p)
        if error < lowest_error:
            lowest_error = error
            q_with_lowest_error = q.copy()
        
        
        # 3. Compute Orientation Error (Skew-Symmetric)
        # Extract columns (n, s, a)
        
        e_o = rotation_error (target_R, R_curr)
       
        # 4. Combine into 6x1 Error Vector
        error = np.concatenate([e_p, 0.2*e_o])  #equalize the units
        
        # Check convergence
        # seperate convergence criteria: position meters orientation in radians
        
        #if np.linalg.norm(e_p) < tol and np.linalg.norm(e_o) < tol:  
        if np.linalg.norm(e_p) < tol:  # 
            #TODO eleiminate after testing
        #if np.linalg.norm(error) < tol:
            print(f"Converged in {i} iterations")
            return q
        
        # 5. Calculate Jacobian and solve for dq
        J = get_jacobian(q)
        print("cond(J) =", np.linalg.cond(J))
        # Regurlarization/Damped Least Squares
        # HW04: dq = (J.T @ J + lambda^2 * I)^-1 @ J.T @ error
        # JJT_damp = J.T @ J + (lambda_damp**2) * np.eye(6)
        # dq = np.linalg.solve(JJT_damp, J.T @ error)
        JJT = J @ J.T 
        dq = J.T @ np.linalg.solve(JJT + lambda_damp**2 * np.eye(6), error)
        
        
        # 6. Update Joint Angles
        q = q + alpha * dq
        
        # 7. Apply joint limits
        for j in range(6):
            q[j] = np.clip(q[j], joint_limits[j,0], joint_limits[j,1])
    
    # If maximum iteration reached then solver did not converge

    print ("Solver did not converge q guess returned")
    print(f"Best q = {q_with_lowest_error}")
    return q_with_lowest_error   #q_initial     
#%%
def rpy_to_R(rpy):
    '''
    Creates rotation matrix from roll pitch yaw inputs
    TODO Verify correct order of post multiplication 

    Parameters
    ----------
    rpy : TYPE
        DESCRIPTION.

    Returns
    -------
    TYPE [3 x 3]
        DESCRIPTION. Rotation matrix

    '''
    r, p, y = rpy

    Rx = np.array([
        [1,0,0],
        [0,np.cos(r),-np.sin(r)],
        [0,np.sin(r), np.cos(r)]
    ])

    Ry = np.array([
        [np.cos(p),0,np.sin(p)],
        [0,1,0],
        [-np.sin(p),0,np.cos(p)]
    ])

    Rz = np.array([
        [np.cos(y),-np.sin(y),0],
        [np.sin(y), np.cos(y),0],
        [0,0,1]
    ])

    return Rz @ Ry @ Rx   

#TODO do I need to move this
def rpy_from_T(T):
    '''
    Assuming ZYX yaw pitch roll ordering

    Parameters
    ----------
    T : TYPE
        DESCRIPTION.

    Returns
    -------
    roll,pitch,yaw.

    '''
    pitch = - np.arcsin(T[2,0])
    roll = np.arctan2(T[2,1],T[2,2])
    yaw = np.arctan2(T[1,0],T[0,0])
    return roll,pitch,yaw     

#%%
class Cartesion_callback:

    def __init__(self):
        '''
        current_theta (q) are the joint angles of 6DOD arm
        Used as the guess into the IK numerical solver.
        This method maintains the last value to be maintained 
        IC = 0
        TODO is there a better IC
        
        Returns
        -------
        None.

        '''
        self.current_theta = np.zeros(6)
        
    def update_theta (self, cart_coord):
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
    
        mm2m = 1e-3
        deg2rad = np.pi/180
    
        # For now tis assues that the input is the target
        target_pos = cart_coord[0:3]*mm2m
        target_rpy = cart_coord[3:6]*deg2rad
        target_R = rpy_to_R(target_rpy)
    
        print("solver started" )
        self.current_theta = solve_ik(target_pos, target_R, self.current_theta, tol=1e-3, max_iter=500) #TODO determine the value of max_iter 500 
        # TODO If solver does not converge currently it will return the initial guess.
        return self.current_theta 

#%%

# Demonstrate performance
# Instantiate and intialize intial guess 
cart = Cartesion_callback()
#TODO first entry in test cases
cart_coord_target= np.array(  [198.6, 0.0, 230.0, 0.0, 0.0, 0.0, 1.0] )
test = cart.update_theta(cart_coord_target)

#TODO switch to urdf
#Home = forward_kinematics_DH(test)
#Home = forward_kinematics_URDF(test)
#Home = get_transform(test)
Home =  Transform(0,6,test) 
# Demonstrate the result in human readable format
print (f" Expecting Position = { cart_coord_target[0:3]}, Calculated Position ={Home[:3,3]*1000}")
print (f" Expecting RPY = { cart_coord_target[3:6]}, Calculated RPY ={rpy_from_T(Home)}")

#%%

# TODO Test a sequence of commands with rpy test condtions other than 0,0,0

test_sequence = [
      # 1. Home
      [198.6, 0.0, 200.0, 0.0, 0.0, 0.0, 1.0],
      # 2. X-Axis Test
      [200.0, 0.0, 200.0, 0.0, 0.0, 0.0, 1.0],
      [170.0, 0.0, 200.0, 0.0, 0.0, 0.0, 1.0],
      [198.6, 0.0, 200.0, 0.0, 0.0, 0.0, 1.0],
      # 3. Y-Axis Test
      [198.6, 50.0, 200.0, 0.0, 0.0, 0.0, 1.0],
      [198.6, -50.0, 200.0, 0.0, 0.0, 0.0, 1.0],
      [198.6, 0.0, 200.0, 0.0, 0.0, 0.0, 1.0],
      # 4. Z-Axis Test
      [198.6, 0.0, 200.0, 0.0, 0.0, 0.0, 1.0],
      [198.6, 0.0, 200.0, 0.0, 0.0, 0.0, 1.0],
  ]

test_sequence = [
      # 1. Home
      [198.6, 0.0, 230.0, 0.0, 0.0, 0.0, 1.0],
      # 2. X-Axis Test
      [230.0, 0.0, 230.0, 0.0, 0.0, 0.0, 1.0],
      [170.0, 0.0, 230.0, 0.0, 0.0, 0.0, 1.0],
      [198.6, 0.0, 230.0, 0.0, 0.0, 0.0, 1.0],
      # 3. Y-Axis Test
      [198.6, 50.0, 230.0, 0.0, 0.0, 0.0, 1.0],
      [198.6, -50.0, 230.0, 0.0, 0.0, 0.0, 1.0],
      [198.6, 0.0, 230.0, 0.0, 0.0, 0.0, 1.0],
      # 4. Z-Axis Test
      [198.6, 0.0, 260.0, 0.0, 0.0, 0.0, 1.0],
      [198.6, 0.0, 200.0, 0.0, 0.0, 0.0, 1.0],
  ]


# Remember to re-initialize the IC to zeros
cart = Cartesion_callback()

cart_coord_target = np.array([198.6, 0.0, 230.0, 0.0, 0.0, 0.0, 1.0])
cart_coord_target = np.array([198.6, 0.0, 260.0, 0.0, 0.0, 0.0, 1.0])
cart_coord_target = np.array([198.6, -50.0, 230.0, 0.0, 0.0, 0.0, 1.0])

for i in range(len(test_sequence)):
    cart_coord_target = np.array(test_sequence[i])
    thetas = cart.update_theta(cart_coord_target)
    #print (f"thetas = {thetas}")
    back_to_cart = Transform(0,6,thetas) 
    # Demonstrate the result in human readable format
    #print (f" Expecting Position = { cart_coord_target[0:3]}, Calculated Position ={back_to_cart[:3,3]*1000}")
    #print (f" Expecting RPY = { cart_coord_target[3:6]}, Calculated RPY ={rpy_from_T(back_to_cart)}")
    print(f"\nTest {i+1}")
    print("Target:", cart_coord_target[:3])
    print("Joint Solution:", np.round(thetas,3))
    print("FK Result:", np.round(back_to_cart[:3,3]*1000,3))
    print("Target RPY:", cart_coord_target[3:6])
    print("FK RPY (deg):", np.round(np.degrees(rpy_from_T(back_to_cart)),2))
 
#%% Testing
#%% Test Case "L-Shape" Pose

q_L_wrist_down = np.array([0.785, 0.785, -0.785, 0, 1.57, 0])   # 45, 45, -45, 0,90,0
#q_L_wrist_down = np.array([0,0,0,0,0,0])   # 45, 45, -45, 0,90,0    
L_position = forward_kinematics_DH(q_L_wrist_down)[:3,3]
L_rotation = forward_kinematics_DH(q_L_wrist_down)[:3,:3]    

Test_URDF = forward_kinematics_URDF(q_L_wrist_down)

L_position_URDF = forward_kinematics_URDF(q_L_wrist_down)[:3,3]
L_rotation_URDF = forward_kinematics_URDF(q_L_wrist_down)[:3,:3]   

m2in = 1/0.0254


q_0 = np.array([1,-1,1,-1,1,-1])


    
q_current = solve_ik(L_position, L_rotation, q_0)     #target_pos, target_R, q_initial

R_current = forward_kinematics_DH(q_current)[:3,:3]

print(f"Target theta's = {q_L_wrist_down}")
print(f"Resulting theta's = {q_current}")
print(f"Error in theta's= {q_L_wrist_down - q_current}")

print(f"Target position = {L_position*m2in}")
print(f"Resulting position = {L_position*m2in}")
print(f"Error in position{L_position - forward_kinematics_DH(q_current)[:3,3]}")

print(f"Target position URDF = {L_position_URDF*m2in}")

print(f"Error in position URDF vs DH {L_position - L_position_URDF}")




print(f"Target orientation = {L_rotation}")
print(f"Resulting orientation = {R_current}")
print(f"Error in orientation {rotation_error(L_rotation,R_current)}")
#%%

'''
Results

print(f"Target theta's = {q_L_wrist_down}")
Target theta's = [ 0.785  0.785 -0.785  0.     1.57   0.   ]

print(f"Resulting theta's = {q_current}")
Resulting theta's = [ 0.78507372  0.78482581 -0.7849102  -2.12865752  1.5711135  -2.12865352]

print(f"Error in theta's= {q_L_wrist_down - q_current}")
Error in theta's= [-7.37158112e-05  1.74186130e-04 -8.98022591e-05  2.12865752e+00
 -1.11349665e-03  2.12865352e+00]

print(f"Target position = {L_position}")
Target position = [2.92245749 2.92013118 8.87142889]

print(f"Resulting position = {L_position}")
Resulting position = [2.92245749 2.92013118 8.87142889]

print(f"Error in position{L_position - forward_kinematics(q_current)[:3,3]}")
Error in position[-0.00029954 -0.00053969  0.0003119 ]

print(f"Target orientation = {L_rotation}")
Target orientation = [[ 5.63312174e-04 -7.06825181e-01 -7.07388045e-01]
 [ 5.62863772e-04  7.07388269e-01 -7.06824957e-01]
 [ 9.99999683e-01 -6.11835790e-17  7.96326711e-04]]

print(f"Resulting orientation = {R_current}")
Resulting orientation = [[ 1.75601155e-04 -7.07067632e-01 -7.07145906e-01]
 [ 1.81183992e-04  7.07145928e-01 -7.07067609e-01]
 [ 9.99999968e-01 -3.96162874e-06  2.52284978e-04]]

print(f"Error in orientation {rotation_error(L_rotation,R_current)}")
Error in orientation [-0.00038181  0.00038758 -0.0003428 ]


Target orientation = [[ 0 -0.7068 -0.70681]
                      [ 0  0.7068 -0.7068]
                      [ 1 0  0]]

end effortor point up
Y axis horizontal plan cos and sin 45 degrees
Z axis horizontal plan cos and sin 45 degrees 

'''
# Sanity chech and intepretation of result 


Target_orientation = np.array ( [[ 0, -0.7068, -0.70681],
                                 [ 0,  0.7068, -0.7068],
                                 [ 1, 0 , 0]])


print (f" Determinate = {np.linalg.det(Target_orientation)}")

print (f" Well Formed if {Target_orientation @ Target_orientation.T} = Identy Matrix ")

# Geometric interpretation 

def geo_intrp_T(T):
    '''
    

    Parameters
    ----------
    T : TYPE
        DESCRIPTION.

    Returns
    -------
    x_end_effector : TYPE
        DESCRIPTION.
    y_end_effector : TYPE
        DESCRIPTION.
    z_end_effector : TYPE
        DESCRIPTION.

    '''
    x_end_effector= T[:,0]
    y_end_effector= T[:,1]
    z_end_effector= T[:,2]
    #TODO add intepretation of results
   
    return x_end_effector, y_end_effector, z_end_effector
print (f"Geometric : x_e,y_e,z_e :{geo_intrp_T(Target_orientation) }" )
#Geometric : x_e,y_e,z_e :(array([0., 0., 1.]),
# Straight up

#array([-0.7068,  0.7068,  0.    ]),
# x,y horizontal plane CCW 135 degrees about z-axis
 
#array([-0.70681, -0.7068 ,  0.     ]))
# x,y horizontal plane CCW 225 degrees about z-axis

# Human Readable


   

print (f"Euler Angles: Roll, Pitch and Yaw:{rpy_from_T(Target_orientation) }" )
# Euler Angles: Roll, Pitch and Yaw:(0.0, -1.5707963267948966, 0.0)




# Thesse do not match expected results.
#print(f"Resulting position = {L_position*m2in}")
#Resulting position = [2.92094979 2.91862469 8.8735607 ]




#%%
import numpy as np
import matplotlib.pyplot as plt

def wrist_workspace(n_samples=20000):

    # joint limits (radians)
    joint_limits = np.array([
        [-1.7453, 2.7925],
        [-0.5235, 1.2217],
        [-2.9671, 1.0472]
    ])

    pts = []

    for _ in range(n_samples):

        # sample random joint angles
        q = np.zeros(6)
        for i in range(3):
            q[i] = np.random.uniform(joint_limits[i,0], joint_limits[i,1])

        # compute wrist center
        T03 = Transform(0,3,q)
        p = T03[:3,3]

        pts.append(p)

    pts = np.array(pts)

    return pts


pts = wrist_workspace()

# Plot
fig = plt.figure()
ax = fig.add_subplot(111, projection='3d')

ax.scatter(pts[:,0]*1000, pts[:,1]*1000, pts[:,2]*1000, s=1)

ax.set_xlabel("X (mm)")
ax.set_ylabel("Y (mm)")
ax.set_zlabel("Z (mm)")
ax.set_title("Wrist Center Workspace")

plt.show()

target = np.array([198.6,0,260])

ax.scatter(target[0], target[1], target[2], 
           color='red', s=100, label="Target")

ax.legend()

plt.figure()

plt.scatter(pts[:,0]*1000, pts[:,2]*1000, s=1)
plt.scatter(198.6,260,color='red',s=80)

plt.xlabel("X (mm)")
plt.ylabel("Z (mm)")
plt.title("Arm Reach (XZ slice)")
plt.show()