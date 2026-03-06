#!/usr/bin/env python3

# # imports
# from launch import LaunchDescription
# from launch_ros.actions import Node
# from launch.substitutions import Command
# from launch_ros.parameter_descriptions import ParameterValue
# from launch_ros.substitutions import FindPackageShare
# from launch.substitutions import PathJoinSubstitution


# from ament_index_python.packages import get_package_share_directory
# import os

# def generate_launch_description():
#     description_pkg_name = "mirobot_description"
#     control_pkg_name = "mirobot_control"
    
#     # Load URDF file

#     urdf_pkg = get_package_share_directory('mirobot_description')
#     urdf_path = os.path.join(urdf_pkg, 'urdf', 'mirobot_description.urdf')



    
#     # robot state publisher node
    
    
#     # rviz2 node (use ./rviz/mirobot.rviz configuration file)
    
#     rviz_cfg = os.path.join(urdf_pkg, 'rviz', 'mirobot.rviz')  
    
#     with open(urdf_path, 'r') as f:
#         robot_desc = f.read()
    
    
#     # tf2 node


#     # mirobot driver noder
    
    
#     # inverse kinematics solver node
    

#     # Create and return launch description

#     return LaunchDescription([
    
#         # Publishes TF from URDF
#         Node(
#             package="robot_state_publisher",
#             executable="robot_state_publisher",
#             output="screen",
#             parameters=[{
#                 'robot_description': Command([
#                     'xacro ',
#                     '/home/jim/ros2_ws/src/mirobot_description/urdf/mirobot_description.urdf'
#                 ])
#             }]
#         ),
    
#         # Provides joint sliders
#         Node(
#             package="joint_state_publisher_gui",
#             executable="joint_state_publisher_gui",
#             output="screen"
#         ),
    
#         # RViz
#         Node(
#             package="rviz2",
#             executable="rviz2",
#             output="screen",
#             arguments=["-d", '/home/jim/ros2_ws/src/mirobot_description/rviz/mirobot.rviz']
#             )],
            
#         ),



#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    pkg_share = get_package_share_directory('mirobot_description')

    urdf_file = os.path.join(pkg_share, 'urdf', 'mirobot_description.urdf')
    rviz_file = os.path.join(pkg_share, 'rviz', 'mirobot.rviz')

    with open(urdf_file, 'r') as infp:
        robot_description = infp.read()

    return LaunchDescription([

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description
            }]
        ),

        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            output='screen'
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            output='screen',
            arguments=['-d', rviz_file]
        )
    ])











