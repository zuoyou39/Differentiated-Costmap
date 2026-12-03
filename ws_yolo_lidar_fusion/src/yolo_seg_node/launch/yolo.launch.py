#!/usr/bin/env python3
"""
Start USB camera first, then YOLO seg node.
Usage:
  source /opt/ros/humble/setup.bash
  source ~/ws_yolo_lidar_fusion/install/setup.bash
  ros2 launch yolo_seg_node yolo.launch.py
"""

from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import Node


def generate_launch_description():
    # 1) USB camera must start before YOLO (provides /image_raw)
    usb_cam_node = Node(
        package='usb_cam',
        executable='usb_cam_node_exe',
        name='usb_cam',
        output='screen',
        parameters=[{
            # keep defaults; change video_device if needed, e.g. '/dev/video0'
            'video_device': '/dev/video0',
            'framerate': 30.0,
            'io_method': 'mmap',
            'frame_id': 'default_cam',
            'pixel_format': 'yuyv',
            'image_width': 640,
            'image_height': 480,
        }],
        remappings=[
            # usb_cam publishes image_raw by default; keep explicit for clarity
            ('image_raw', '/image_raw'),
        ],
    )

    # 2) YOLO starts after a short delay so camera topic is ready
    yolo_node = Node(
        package='yolo_seg_node',
        executable='yolo_seg_pub',
        name='yolo_seg',
        parameters=[
            {'image_topic': '/image_raw'},
            {'model_path': '/home/zuoyou39/ws_yolo_lidar_fusion/src/yolo_seg_node/models/yolov8n-seg.pt'},
            {'conf_thresh': 0.5},
        ],
        output='screen',
    )

    return LaunchDescription([
        usb_cam_node,
        TimerAction(
            period=3.0,  # wait 3s for camera to come up
            actions=[yolo_node],
        ),
    ])
