#!/usr/bin/env python3
"""Standalone perception launch file"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation time'
    )
    
    obstacle_detector = Node(
        package='perception',
        executable='obstacle_detector_node',
        name='obstacle_detector',
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'scan_topic': '/scan',
            'output_topic': '/perception/obstacles',
            'max_range': 10.0,
            'cluster_angle_deg': 2.0,
            'min_cluster_size': 3
        }]
    )
    
    tracking_node = Node(
        package='perception',
        executable='tracking_node',
        name='tracking',
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'input_topic': '/perception/obstacles',
            'output_topic': '/obstacle_points'
        }]
    )
    
    return LaunchDescription([
        use_sim_time_arg,
        obstacle_detector,
        tracking_node
    ])