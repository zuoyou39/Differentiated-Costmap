# Differentiated-Costmap
项目环境：ubuntu22.04 ROS2版本humble
本代码更多实现差异化膨胀效果和差异化导航，在实际中要有好效果还需要根据情况调试参数！

包含4个工作空间:
		lidar_ws 关于雷达的驱动。需要更换成自己雷达对应驱动！
   
                turn_on_robot 关于机器人底盘及车身模型启动，机器人各传感器坐标转化，上下位机通讯协议。需要更换成自己移动机器人的代码！

		ws_yolo_lidar_fusion 关于启动usb_camera相机，yolov8-seg分割，雷达点云聚类，实例级融合（plaintext是结构说明）
		
		nav_semantic_costmap_ws 关于地图差异化膨胀可视化，差异化导航，路经规划实现（plaintext是结构说明）
		
各个工作空间需要编译，并在.bashrc中修改环境。
各个参数需根据实际情况更改，雷达有效范围等参数请修改。
编译时出现错误，提示需要安装的库，请按提示安装。
yolov8-seg的权重根据上位机性能选择。

启动脚本： ros2 launch my_robot_description robot_state.launch.py （启动底盘和雷达，更换成自己的代码后，根据自己情况更换这一步）

	ros2 launch yolo_seg_node yolo.launch.py		（启动usb_camera相机节点，启动yolov8-seg）
	
	ros2 launch obstacle_fusion fusion.launch.py		（启动融合）
	
	ros2 launch semantic_nav_launch nav2_with_semantic_improved.launch.py	（启动差异化膨胀的可视化和导航）
	
	rviz2		（启动可视化）
	
Rviz2配置：	
	在Rviz2中左侧Displays添加（Add）相关节点。
	Map话题/map，Map话题/semantic_red_zone，Map话题/semantic_buld_zone,
	选择并勾选TF，在地图中，使用2D Pose Estimate对机器人进行初始位置校正，此时才会显示代价地图。
	Fixed Frame：选择map
	添加RobotModel(如果有)
	image选择yolo相关话题,
	添加MarkerArray,选择semantic_inflation_markers
	LaserScan等等
	2D Goal Pose下发目标点
