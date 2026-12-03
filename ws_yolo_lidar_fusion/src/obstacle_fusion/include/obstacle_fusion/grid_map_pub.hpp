#pragma once
#include "obstacle_fusion/obstacle_cluster.hpp"
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <vector>

class GridMapPublisher{
public:
  GridMapPublisher(double res, double w, double h, double ox, double oy);
  nav_msgs::msg::OccupancyGrid generateGrid(const std::vector<FusedObstacle> &obs_list);
private:
  double res_;
  double width_, height_;
  double origin_x_, origin_y_;
  int cells_x_, cells_y_;
};

