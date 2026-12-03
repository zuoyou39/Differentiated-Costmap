#pragma once
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <vector>
#include <Eigen/Dense>

struct LidarCluster {
  Eigen::Vector2d center;
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud;
  int point_num;
};

struct SemanticInstance {
  Eigen::Vector2d center_lidar; //投影到雷达坐标系下的2D中心
  int class_id;
  int semantic_type; //0静态 1准静态 2动态
  bool is_remote = false;
};

struct FusedObstacle {
  Eigen::Vector2d center;
  int type; //0-static,1-semi,2-dynamic,3-unknown,4-far_semantic
  int match_state;    // 0:激光+YOLO匹配成功(绿) 1:仅激光未知(灰) 2:仅远距离语义(黄)
  int class_id;
  // Footprint points in laser_link for shape-aware inflation
  std::vector<Eigen::Vector2d> points;
  double radius{0.15};
};
