#!/usr/bin/env python3
"""
Modular bringup for semantic navigation.

Examples:
  # Only Nav2 (robot/perception already running)
  ros2 launch semantic_nav_launch bringup_semantic_nav.launch.py

  # Full stack
  ros2 launch semantic_nav_launch bringup_semantic_nav.launch.py \\
      start_robot:=true start_yolo:=true start_fusion:=true start_nav:=true

Prereq: source lidar_ws + turn_on_robot + ws_yolo_lidar_fusion + nav_semantic_costmap_ws
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _share_or(path_candidates):
    for p in path_candidates:
        if os.path.exists(p):
            return p
    return path_candidates[0]


def generate_launch_description():
    start_robot = LaunchConfiguration('start_robot')
    start_yolo = LaunchConfiguration('start_yolo')
    start_fusion = LaunchConfiguration('start_fusion')
    start_nav = LaunchConfiguration('start_nav')

    # Resolve launch files (prefer installed share; fallback to known src paths)
    try:
        robot_launch = os.path.join(
            get_package_share_directory('my_robot_description'),
            'launch', 'robot_state.launch.py')
    except Exception:
        robot_launch = '/home/zuoyou39/turn_on_robot/src/my_robot_description/launch/robot_state.launch.py'

    try:
        yolo_launch = os.path.join(
            get_package_share_directory('yolo_seg_node'),
            'launch', 'yolo.launch.py')
    except Exception:
        yolo_launch = '/home/zuoyou39/ws_yolo_lidar_fusion/src/yolo_seg_node/launch/yolo.launch.py'

    try:
        fusion_launch = os.path.join(
            get_package_share_directory('obstacle_fusion'),
            'launch', 'fusion.launch.py')
    except Exception:
        fusion_launch = '/home/zuoyou39/ws_yolo_lidar_fusion/src/obstacle_fusion/launch/fusion.launch.py'

    try:
        nav_launch = os.path.join(
            get_package_share_directory('semantic_nav_launch'),
            'launch', 'nav2_with_semantic_improved.launch.py')
    except Exception:
        nav_launch = '/home/zuoyou39/nav_semantic_costmap_ws/src/semantic_nav_launch/launch/nav2_with_semantic_improved.launch.py'

    return LaunchDescription([
        DeclareLaunchArgument('start_robot', default_value='false',
                              description='Start chassis+lidar (robot_state.launch.py)'),
        DeclareLaunchArgument('start_yolo', default_value='false',
                              description='Start USB cam + YOLO'),
        DeclareLaunchArgument('start_fusion', default_value='false',
                              description='Start obstacle fusion'),
        DeclareLaunchArgument('start_nav', default_value='true',
                              description='Start Nav2 semantic navigation'),

        GroupAction(
            condition=IfCondition(start_robot),
            actions=[
                IncludeLaunchDescription(PythonLaunchDescriptionSource(robot_launch))
            ],
        ),

        # YOLO after robot a bit, if both enabled
        TimerAction(
            period=2.0,
            actions=[
                GroupAction(
                    condition=IfCondition(start_yolo),
                    actions=[
                        IncludeLaunchDescription(PythonLaunchDescriptionSource(yolo_launch))
                    ],
                )
            ],
        ),

        # Fusion after YOLO/camera
        TimerAction(
            period=6.0,
            actions=[
                GroupAction(
                    condition=IfCondition(start_fusion),
                    actions=[
                        IncludeLaunchDescription(PythonLaunchDescriptionSource(fusion_launch))
                    ],
                )
            ],
        ),

        # Nav after perception settles (or immediately if only nav)
        TimerAction(
            period=8.0,
            actions=[
                GroupAction(
                    condition=IfCondition(start_nav),
                    actions=[
                        IncludeLaunchDescription(PythonLaunchDescriptionSource(nav_launch))
                    ],
                )
            ],
        ),
    ])
