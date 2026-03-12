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


def forward_kinematics(joint_angles):
    return Transform(0, 6, list(joint_angles))
