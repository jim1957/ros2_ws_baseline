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
                R = R_z((Yaw) @ R_y(pitch) @ R_x (rool) 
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


#i=3
#rpy = joint.rpy
#xyz = joint.xyz
# urdf_transform(joint.xyz, joint.rpy)  #TODO test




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
    for a, alpha, d, theta in DH:
        T = T @ dh_transform(a, alpha, d, theta)

    return T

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
        Our robot is an open fram 6 DOF arm with all rotations about the z axis, one of which is 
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
        T = np.eye(4)
        T[:3, :3] = Rz
        return T
     
    T = np.eye(4)
    
    for i, joint in enumerate(joints):
        # Fixed transform from parent link to joint frame
        #print(f"i={i},joint = {joint}")
        # Rotation about joint axis, and translation
        T = T @ (joint.T_origin @ rotation_z(q[i],joint.axis[2]))
        #print(f"Joint {i+1} origin:",T[:3,3]*39.37)
        print(f"Joint {i+1}: angle={q[i]*57.32:.3f} rad, origin={T[:3,3] * 39.37}")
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

    # NOTE: a, d in meters; alpha, theta in radians.
    # Each tuple = (a_i, alpha_i, d_i, theta_i)
    # theta_i includes the joint variable q[i] plus any constant offset.
    DH = [
        (0.0254,   np.pi/2,   0.127,      q[0] + 0),
        (0.1067,   0,         0,          q[1] + np.pi/2),
        (0.0229,   np.pi/2,   0,          q[2] + 0),
        (0,       -np.pi/2,   0.1676,     q[3] + 0),
        (0,       -np.pi/2,   0,          q[4] - np.pi/2),
        (0,        0,         0.0127,     q[5] + 0),
    ]

    # Base frame: identity transform
    T = np.eye(4)

    # z₀ and p₀ (axis and origin of base frame)
    z = [np.array([0, 0, 1])]
    p = [np.array([0, 0, 0])]

    # Forward propagation of DH transforms
    for a, alpha, d, theta in DH:

        # Precompute trig terms
        ct, st = np.cos(theta), np.sin(theta)
        ca, sa = np.cos(alpha), np.sin(alpha)

        # Standard DH homogeneous transform A_i
        Ai = np.array([
            [ct, -st*ca,  st*sa, a*ct],
            [st,  ct*ca, -ct*sa, a*st],
            [0,      sa,     ca,    d],
            [0,       0,      0,    1]
        ])

        # Accumulate transform
        T = T @ Ai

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
     
    q = q_initial.copy() # creates a brand-new, identical array in a different memory location.
    lambda_damp = 0.05  # Damping factor for stability
    alpha = 0.2        # Step size (learning rate)
    
    for i in range(max_iter):
        # 1. Get current Pose via Forward Kinematics
        T_curr = forward_kinematics_DH(q) # q  4x4
        p_curr = T_curr[:3, 3]
        R_curr = T_curr[:3, :3]
        
        # 2. Compute Position Error
        e_p = target_pos - p_curr
        
        # 3. Compute Orientation Error (Skew-Symmetric)
        # Extract columns (n, s, a)
        
        e_o = rotation_error (target_R, R_curr)
  
        # 4. Combine into 6x1 Error Vector
        error = np.concatenate([e_p, e_o])
        
        # Check convergence
        if np.linalg.norm(error) < tol:
            print(f"Converged in {i} iterations")
            return q
        #TODO report exception if result does not converge
        # 5. Calculate Jacobian and solve for dq
        J = get_jacobian(q)
        # Damped Least Squares: dq = (J.T @ J + lambda^2 * I)^-1 @ J.T @ error
        JJT_damp = J.T @ J + (lambda_damp**2) * np.eye(6)
        dq = np.linalg.solve(JJT_damp, J.T @ error)
        
        # 6. Update Joint Angles
        q = q + alpha * dq
        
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
   

print (f"Euler Angles: Roll, Pitch and Yaw:{rpy_from_T(Target_orientation) }" )
# Euler Angles: Roll, Pitch and Yaw:(0.0, -1.5707963267948966, 0.0)




# Thesse do not match expected results.
#print(f"Resulting position = {L_position*m2in}")
#Resulting position = [2.92094979 2.91862469 8.8735607 ]
