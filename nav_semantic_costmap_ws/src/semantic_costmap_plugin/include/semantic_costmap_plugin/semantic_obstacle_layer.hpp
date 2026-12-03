#pragma once
#include "nav2_costmap_2d/costmap_layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "semantic_obstacle_msgs/msg/semantic_obstacle_array.hpp"
#include <rclcpp/rclcpp.hpp>
#include <vector>
#include <mutex>

namespace semantic_costmap_plugin
{
class SemanticObstacleLayer : public nav2_costmap_2d::CostmapLayer
{
public:
  SemanticObstacleLayer();
  virtual ~SemanticObstacleLayer();

  virtual void onInitialize();
  virtual void updateBounds(double robot_x, double robot_y, double robot_yaw, double* min_x, double* min_y, double* max_x, double* max_y);
  virtual void updateCosts(nav2_costmap_2d::Costmap2D& master_grid, int min_i, int min_j, int max_i, int max_j);
  virtual void reset();
  virtual bool isClearable() override;

private:
  void obstacleCallback(const semantic_obstacle_msgs::msg::SemanticObstacleArray::SharedPtr msg);
  void markObstacle(nav2_costmap_2d::Costmap2D & master_grid, double ox, double oy, double inflate_radius);

  rclcpp::Subscription<semantic_obstacle_msgs::msg::SemanticObstacleArray>::SharedPtr sub_;
  std::vector<semantic_obstacle_msgs::msg::SemanticObstacle> obstacle_list_;
  std::mutex data_mutex_;

  // 分类膨胀半径，参数可yaml配置
  double inflate_static_;
  double inflate_semi_static_;
  double inflate_dynamic_;
  double inflate_unknown_;
  double inflate_far_semantic_;
  bool enabled_;
};
} // namespace semantic_costmap_plugin

