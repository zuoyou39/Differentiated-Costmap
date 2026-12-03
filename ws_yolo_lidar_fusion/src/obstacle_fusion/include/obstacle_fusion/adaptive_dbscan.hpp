#pragma once
#include <vector>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>

struct Point2D {
  double x, y, dist;
  int idx;
};

class AdaptiveDBSCAN {
public:
  AdaptiveDBSCAN(double k, int min_pts);
  void setInputCloud(const pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud);
  std::vector<std::vector<int>> cluster();

private:
  double k_;
  int min_pts_;
  std::vector<Point2D> points_;
  std::vector<bool> visited_;
  std::vector<bool> noise_;

  void expandCluster(int idx, int cluster_id, std::vector<int> &cluster);
  std::vector<int> getNeighbors(int idx);
};
