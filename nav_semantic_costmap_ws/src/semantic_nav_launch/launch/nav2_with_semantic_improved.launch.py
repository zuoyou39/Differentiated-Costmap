#!/usr/bin/env python3
"""
Semantic Nav2 (Humble): SemanticCostVelocityLayer + SemanticMPC.
Uses a real multi-node params YAML so costmap plugins load on the costmap nodes
(not flattened under controller_server — that bug skipped the semantic layer).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node


def generate_launch_description():
    src_cfg = "/home/zuoyou39/nav_semantic_costmap_ws/src/semantic_nav_launch"
    try:
        pkg_share = get_package_share_directory("semantic_nav_launch")
    except Exception:
        pkg_share = src_cfg

    default_amcl = os.path.join(pkg_share, "config", "amcl_params.yaml")
    default_nav2 = os.path.join(pkg_share, "config", "nav2_params_semantic.yaml")
    if not os.path.exists(default_nav2):
        default_nav2 = os.path.join(src_cfg, "config", "nav2_params_semantic.yaml")
    default_map = os.path.join(pkg_share, "map", "my_map.yaml")
    if not os.path.exists(default_map):
        default_map = os.path.join(src_cfg, "map", "my_map.yaml")
    if not os.path.exists(default_amcl):
        default_amcl = os.path.join(src_cfg, "config", "amcl_params.yaml")

    try:
        bt_xml = os.path.join(
            get_package_share_directory("nav2_bt_navigator"),
            "behavior_trees",
            "navigate_to_pose_w_replanning_and_recovery.xml",
        )
    except Exception:
        bt_xml = ""

    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")
    map_yaml = LaunchConfiguration("map")
    params_file = LaunchConfiguration("params_file")
    amcl_params_file = LaunchConfiguration("amcl_params_file")

    amcl_overrides = {
        "use_sim_time": False,
        "base_frame_id": "base_footprint",
        "global_frame": "map",
        "odom_frame_id": "odom_combined",
        "scan_topic": "scan",
    }

    bt_overrides = {
        "use_sim_time": False,
        "global_frame": "map",
        "robot_base_frame": "base_footprint",
        "odom_topic": "odom",
        "bt_loop_duration": 10,
        "default_server_timeout": 20,
        "enable_groot_monitoring": False,
        "default_nav_to_pose_bt_xml": bt_xml,
    }

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("autostart", default_value="true"),
            DeclareLaunchArgument("map", default_value=default_map),
            DeclareLaunchArgument("params_file", default_value=default_nav2),
            DeclareLaunchArgument("amcl_params_file", default_value=default_amcl),
            LifecycleNode(
                package="nav2_map_server",
                executable="map_server",
                name="map_server",
                namespace="",
                output="screen",
                parameters=[{"use_sim_time": False}, {"yaml_filename": map_yaml}],
            ),
            LifecycleNode(
                package="nav2_amcl",
                executable="amcl",
                name="amcl",
                namespace="",
                output="screen",
                parameters=[amcl_params_file, amcl_overrides],
            ),
            LifecycleNode(
                package="nav2_controller",
                executable="controller_server",
                name="controller_server",
                namespace="",
                output="screen",
                parameters=[params_file],
                remappings=[("cmd_vel", "cmd_vel_nav")],
            ),
            LifecycleNode(
                package="nav2_planner",
                executable="planner_server",
                name="planner_server",
                namespace="",
                output="screen",
                parameters=[params_file],
            ),
            LifecycleNode(
                package="nav2_behaviors",
                executable="behavior_server",
                name="behavior_server",
                namespace="",
                output="screen",
                parameters=[params_file],
            ),
            LifecycleNode(
                package="nav2_bt_navigator",
                executable="bt_navigator",
                name="bt_navigator",
                namespace="",
                output="screen",
                parameters=[params_file, bt_overrides],
            ),
            LifecycleNode(
                package="nav2_smoother",
                executable="smoother_server",
                name="smoother_server",
                namespace="",
                output="screen",
                parameters=[params_file],
            ),
            LifecycleNode(
                package="nav2_velocity_smoother",
                executable="velocity_smoother",
                name="velocity_smoother",
                namespace="",
                output="screen",
                parameters=[params_file],
                remappings=[
                    ("cmd_vel", "cmd_vel_nav"),
                    ("cmd_vel_smoothed", "cmd_vel"),
                ],
            ),
            LifecycleNode(
                package="nav2_waypoint_follower",
                executable="waypoint_follower",
                name="waypoint_follower",
                namespace="",
                output="screen",
                parameters=[params_file],
            ),
            TimerAction(
                period=2.0,
                actions=[
                    Node(
                        package="nav2_lifecycle_manager",
                        executable="lifecycle_manager",
                        name="lifecycle_manager_navigation",
                        namespace="",
                        output="screen",
                        parameters=[
                            {
                                "use_sim_time": False,
                                "autostart": True,
                                "bond_timeout": 25.0,
                                "attempt_respawn_reconnection": True,
                                "node_names": [
                                    "map_server",
                                    "amcl",
                                    "controller_server",
                                    "planner_server",
                                    "behavior_server",
                                    "bt_navigator",
                                    "smoother_server",
                                    "velocity_smoother",
                                    "waypoint_follower",
                                ],
                            }
                        ],
                    )
                ],
            ),
            Node(
                package="semantic_inflation_vis",
                executable="semantic_inflation_vis",
                name="semantic_inflation_vis",
                namespace="",
                output="screen",
                parameters=[{"use_sim_time": False}],
            ),
            Node(
                package="semantic_nav_launch",
                executable="goal_pose_bridge",
                name="goal_pose_bridge",
                output="screen",
                parameters=[{"use_sim_time": False}],
            ),
        ]
    )
