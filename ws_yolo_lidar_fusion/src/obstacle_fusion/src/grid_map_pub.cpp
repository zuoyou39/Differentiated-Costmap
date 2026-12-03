#include "obstacle_fusion/grid_map_pub.hpp"
#include <algorithm>

GridMapPublisher::GridMapPublisher(double res, double w, double h, double ox, double oy)
: res_(res), width_(w), height_(h), origin_x_(ox), origin_y_(oy)
{
  cells_x_ = static_cast<int>(width_ / res_);
  cells_y_ = static_cast<int>(height_ / res_);
}

nav_msgs::msg::OccupancyGrid GridMapPublisher::generateGrid(const std::vector<FusedObstacle> & obs_list)
{
  nav_msgs::msg::OccupancyGrid grid;
  grid.info.resolution = res_;
  grid.info.width = cells_x_;
  grid.info.height = cells_y_;
  grid.info.origin.position.x = origin_x_;
  grid.info.origin.position.y = origin_y_;
  grid.info.origin.orientation.w = 1.0;
  grid.data.assign(cells_x_ * cells_y_, 0);

  auto world2cell = [&](double wx, double wy, int & cx, int & cy) -> bool {
    cx = static_cast<int>((wx - origin_x_) / res_);
    cy = static_cast<int>((wy - origin_y_) / res_);
    if (cx < 0 || cx >= cells_x_ || cy < 0 || cy >= cells_y_) {
      return false;
    }
    return true;
  };

  for (auto & obs : obs_list) {
    int val;
    switch (obs.type) {
      case 0: val = 80; break;
      case 1: val = 70; break;
      case 2: val = 100; break;
      case 3: val = 50; break;
      case 4: val = 30; break;
      default: val = 50;
    }

    auto mark = [&](double wx, double wy) {
      int cx, cy;
      if (!world2cell(wx, wy, cx, cy)) {
        return;
      }
      auto & cell = grid.data[cy * cells_x_ + cx];
      cell = static_cast<int8_t>(std::max<int>(cell, val));
    };

    if (!obs.points.empty()) {
      for (const auto & p : obs.points) {
        mark(p(0), p(1));
      }
    } else {
      mark(obs.center(0), obs.center(1));
    }
  }
  return grid;
}
