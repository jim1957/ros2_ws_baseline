#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """Launch the mirobot control system with draw, pure pursuit, IK solver, and path plotter."""
    
    return LaunchDescription([
        # Mirobot Draw Node
        Node(
            package='mirobot_control',
            executable='mirobot_draw',
            name='mirobot_draw',
            output='screen',
        ),
        
        # Mirobot Pure Pursuit Controller Node
        Node(
            package='mirobot_control',
            executable='mirobot_pure_pursuit',
            name='mirobot_pure_pursuit',
            output='screen',
        ),
        
        # Mirobot IK Solver Node
        Node(
            package='mirobot_control',
            executable='mirobot_ik_solver',
            name='mirobot_ik_solver',
            output='screen',
        ),
        
        # Path Plotter 2 Node
        Node(
            package='mirobot_control',
            executable='path_plotter2',
            name='path_plotter2',
            output='screen',
        ),
    ])
