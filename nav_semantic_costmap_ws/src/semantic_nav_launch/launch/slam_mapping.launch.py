from launch import LaunchDescription
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg = get_package_share_directory("semantic_nav_launch")
    slam_cfg = os.path.join(pkg, "config", "slam_toolbox_mapping.yaml")

    '''
    # base_footprint -> base_link
    static_footprint_to_base = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=[
            '--x', '0', '--y', '0', '--z', '0.05',
            '--roll', '0', '--pitch', '0', '--yaw', '0',
            '--frame-id', 'base_footprint',
            '--child-frame-id', 'base_link'
        ]
    )

    # base_link -> laser_link
    static_base_to_laser = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=[
            '--x', '0.13', '--y', '0', '--z', '0.8',
            '--roll', '0', '--pitch', '0', '--yaw', '0',
            '--frame-id', 'base_link',
            '--child-frame-id', 'laser_link'
        ]
    )
    '''

    # ✅ 异步节点 async_slam_toolbox_node，不再严格时间同步
    slam_node = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
        parameters=[slam_cfg]
    )

    return LaunchDescription([
        #static_footprint_to_base,
        #static_base_to_laser,
        slam_node
    ])
    

