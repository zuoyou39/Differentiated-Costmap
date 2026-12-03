from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import os


def generate_launch_description():
    pkg = get_package_share_directory('obstacle_fusion')
    params = os.path.join(pkg, 'config', 'fusion_params.yaml')

    # Node name is obstacle_fusion_node in code; also provide absolute path fallback params
    # via allow undeclared? Better remap yaml by also passing as --ros-args.
    # Use parameters=[params] AND set name to obstacle_fusion to match yaml,
    # but executable constructs name "obstacle_fusion_node".
    # So rewrite: pass parameters as a list with the nested dict under the actual node name
    # easiest fix: change yaml usage with Node(..., parameters=[params]) and
    # rename yaml root - we'll also patch yaml to include both keys if needed.

    return LaunchDescription([
        Node(
            package='obstacle_fusion',
            executable='fusion_node',
            name='obstacle_fusion_node',
            output='screen',
            parameters=[params],
        ),
    ])
