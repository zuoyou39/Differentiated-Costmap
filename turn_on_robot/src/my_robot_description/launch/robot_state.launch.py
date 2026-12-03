import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction, LogInfo
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_path = get_package_share_directory('my_robot_description')
    urdf_file = os.path.join(pkg_path, 'urdf', 'tec_robot.urdf')
    with open(urdf_file, 'r', encoding='utf-8') as infp:
        robot_desc = infp.read()

    ekf_yaml = os.path.join(pkg_path, 'config', 'ekf.yaml')

    laser_x = DeclareLaunchArgument('laser_x', default_value='0.05')
    laser_y = DeclareLaunchArgument('laser_y', default_value='0.0')
    laser_z = DeclareLaunchArgument('laser_z', default_value='0.18')
    laser_yaw = DeclareLaunchArgument('laser_yaw', default_value='3.14159')
    camera_x = DeclareLaunchArgument('camera_x', default_value='-0.21')
    camera_y = DeclareLaunchArgument('camera_y', default_value='0.0')
    camera_z = DeclareLaunchArgument('camera_z', default_value='0.82')
    use_jsp_gui = DeclareLaunchArgument('use_jsp_gui', default_value='false')
    use_rviz = DeclareLaunchArgument('use_rviz', default_value='true')
    use_ekf = DeclareLaunchArgument(
        'use_ekf', default_value='true',
        description='Fuse wheel odom + IMU like ROS1 robot_pose_ekf (odom_combined)')

    rplidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('rplidar_ros'),
                'launch',
                'rplidar_a1_launch.py'
            )
        ),
        launch_arguments={
            'serial_port': '/dev/ttyUSB0',
            'serial_baudrate': '115200',
            'frame_id': 'laser_link',
        }.items()
    )

    wheeltec_with_ekf = Node(
        package='wheeltec_robot',
        executable='wheeltec_robot_node',
        name='wheeltec_robot_node',
        output='screen',
        parameters=[
            {'usart_port_name': '/dev/ttyUSB1'},
            {'serial_baud_rate': 115200},
            {'odom_frame_id': 'odom'},
            {'robot_frame_id': 'base_footprint'},
            {'gyro_frame_id': 'gyro_link'},
            {'publish_odom_tf': False},
        ],
        remappings=[('odom', 'odom_wheel')],
        condition=IfCondition(LaunchConfiguration('use_ekf')),
    )

    wheeltec_no_ekf = Node(
        package='wheeltec_robot',
        executable='wheeltec_robot_node',
        name='wheeltec_robot_node',
        output='screen',
        parameters=[
            {'usart_port_name': '/dev/ttyUSB1'},
            {'serial_baud_rate': 115200},
            {'odom_frame_id': 'odom_combined'},
            {'robot_frame_id': 'base_footprint'},
            {'gyro_frame_id': 'gyro_link'},
            {'publish_odom_tf': True},
        ],
        condition=UnlessCondition(LaunchConfiguration('use_ekf')),
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_yaml],
        remappings=[('odometry/filtered', 'odom')],
        condition=IfCondition(LaunchConfiguration('use_ekf')),
    )

    return LaunchDescription([
        laser_x, laser_y, laser_z, laser_yaw,
        camera_x, camera_y, camera_z,
        use_jsp_gui, use_rviz, use_ekf,

        LogInfo(msg='[robot_state] use_ekf=true: /odom_wheel+/imu -> EKF -> /odom + TF odom_combined'),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_desc, 'use_sim_time': False}],
        ),
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            output='screen',
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            condition=IfCondition(LaunchConfiguration('use_jsp_gui')),
        ),

        wheeltec_with_ekf,
        wheeltec_no_ekf,
        ekf_node,

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_laser',
            arguments=[
                LaunchConfiguration('laser_x'), LaunchConfiguration('laser_y'), LaunchConfiguration('laser_z'),
                LaunchConfiguration('laser_yaw'), '0', '0', 'base_footprint', 'laser_link',
            ],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_camera',
            arguments=[
                LaunchConfiguration('camera_x'), LaunchConfiguration('camera_y'), LaunchConfiguration('camera_z'),
                '0', '0', '0', 'base_footprint', 'default_cam',
            ],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_gyro',
            arguments=['0', '0', '0', '0', '0', '0', 'base_footprint', 'gyro_link'],
        ),

        TimerAction(period=2.0, actions=[rplidar_launch]),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            condition=IfCondition(LaunchConfiguration('use_rviz')),
            arguments=['-d', os.path.join(pkg_path, 'rviz', 'robot_model.rviz')],
        ),
    ])
