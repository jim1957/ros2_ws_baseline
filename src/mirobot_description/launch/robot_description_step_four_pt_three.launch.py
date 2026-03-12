#!/usr/bin/env python3

# imports
import os
from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    description_pkg_name = "mirobot_description"
    control_pkg_name = "mirobot_control"
    
    pkg_share = get_package_share_directory(description_pkg_name)
    pkg_control_share = get_package_share_directory(control_pkg_name)
    # Load URDF file
    urdf_path = os.path.join(pkg_share, 'urdf', 'mirobot_description.urdf')
    rviz_cfg  = os.path.join(pkg_share, 'rviz', 'mirobot.rviz')

    with open(urdf_path, 'r') as f:
        robot_desc = f.read()
    
    return LaunchDescription([
        # robot state publisher node
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_desc}]
        ),

    
    
        # rviz2 node (use ./rviz/mirobot.rviz configuration file)
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_cfg]
        ),      
    
        # Joint sliders GUI (publishes /joint_states)
        #Node(
        #    package='joint_state_publisher_gui',
        #    executable='joint_state_publisher_gui',
        #    name='joint_state_publisher_gui',
        #    output='screen',
        #    parameters=[{'robot_description': robot_desc}]
        #),

   
    # tf2 node


    # mirobot driver node
        Node(
            package=control_pkg_name,
            executable='mirobot_driver',
            name='mirobot_driver',
            output='screen',
        ),

        Node(
            package=control_pkg_name,
            executable='mirobot_commander',
            name='mirobot_cartesian_sender',
            output='screen',
        ),
    
    # inverse kinematics solver node
        Node(
            package=control_pkg_name,
            executable='mirobot_ik_solver',
            name='mirobot_ik_solver',
            output='screen',
        ),

    # # pure pursuit node
    #     Node(
    #         package=control_pkg_name,
    #         executable='mirobot_pure_pursuit_circle',
    #         name='mirobot_pure_pursuit_circle',
    #         output='screen',
    #     ),

    # # drawing node
    #     Node(
    #         package=control_pkg_name,
    #         executable='mirobot_draw',
    #         name='mirobot_draw',
    #         output='screen',
    #     ),
    # Create and return launch description
    ])