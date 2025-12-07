#!/usr/bin/env python3
"""
Main launch file for F1TENTH autonomous racing stack

Integrates:
- Perception (obstacle detection & tracking)
- Navigation (raceline planner + MPPI controller)
- Actuation (Twist to Ackermann converter)

🔗 Raceline Integration:
  - Automatically loads CSV raceline via launch argument
  - Compatible with F1TENTH standard format: x, y, yaw
  - Works with Global Racetrajectory Optimization outputs

Usage:
  # With example raceline
  ros2 launch f1tenth_navigation f1tenth_navigation.launch.py

  # With custom raceline  
  ros2 launch f1tenth_navigation f1tenth_navigation.launch.py \
    raceline_file:=levine_blocked.csv

  # With full path
  ros2 launch f1tenth_navigation f1tenth_navigation.launch.py \
    raceline_path:=/absolute/path/to/raceline.csv
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import IfCondition, UnlessCondition
from launch_ros.actions import Node, SetParameter
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    
    # ===========================================================================
    # LAUNCH ARGUMENTS
    # ===========================================================================
    
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation time'
    )
    
    raceline_file_arg = DeclareLaunchArgument(
        'raceline_file',
        default_value='example_track.csv',
        description='Name of raceline CSV file in config/racelines/'
    )
    
    raceline_path_arg = DeclareLaunchArgument(
        'raceline_path',
        default_value='',
        description='Full path to raceline CSV (overrides raceline_file if set)'
    )
    map_arg = DeclareLaunchArgument(
        'map',
        description='Full path to map yaml file to load'
    )
    # ===========================================================================
    # PACKAGE DIRECTORIES
    # ===========================================================================
    
    nav_pkg_dir = get_package_share_directory('f1tenth_navigation')
    
    # Raceline CSV path construction
    # If raceline_path is set, use it; otherwise construct from raceline_file
    raceline_csv = PathJoinSubstitution([
        FindPackageShare('f1tenth_navigation'),
        'config', 'racelines',
        LaunchConfiguration('raceline_file')
    ])
    
    # Configuration files
    nav2_params = os.path.join(nav_pkg_dir, 'config', 'nav2_params.yaml')
    
    # ===========================================================================
    # PERCEPTION NODES
    # ===========================================================================
    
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
    
    # ===========================================================================
    # NAV2 STACK WITH RACELINE PLANNER
    # ===========================================================================
    
    # Set raceline parameter before Nav2 starts
    set_raceline_param = SetParameter(
        name='planner_server.Raceline.raceline_csv',
        value=raceline_csv
    )
        
    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('nav2_bringup'),
                'launch',
                'bringup_launch.py'
            ])
        ]),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'autostart': 'true',
            'params_file': nav2_params,
            'use_respawn': 'false',
            'map': LaunchConfiguration('map')  # 👈 [추가] 이 줄을 꼭 넣어야 합니다!
        }.items()
    )
    # ===========================================================================
    # ACTUATION - Twist to Ackermann
    # ===========================================================================
    
    twist_to_drive = Node(
        package='f1tenth_navigation',
        executable='twist_to_drive.py',
        name='twist_to_drive',
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'wheelbase': 0.33,
            'max_steering_angle': 0.5
        }]
    )
    

    return LaunchDescription([
        use_sim_time_arg,
        raceline_file_arg,
        raceline_path_arg,
        map_arg,
        
        set_raceline_param,
        obstacle_detector,
        tracking_node,
        nav2_bringup,
        twist_to_drive,
    ])