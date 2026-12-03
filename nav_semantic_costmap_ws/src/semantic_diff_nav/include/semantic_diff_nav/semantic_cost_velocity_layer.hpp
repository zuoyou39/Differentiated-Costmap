#pragma once

#include "semantic_diff_nav/sigmoid_model.hpp"

#include "nav2_costmap_2d/costmap_layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "semantic_obstacle_msgs/msg/semantic_obstacle_array.hpp"

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>

#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace semantic_diff_nav
{

/**
 * Dual-channel semantic cost + velocity layer (paper-aligned):
 * - Class-wise two-layer dilation (r_ban / r_inf) with sigmoid cost & vmax
 * - Shape-aware from footprint points
 * - Instance-level redraw each cycle to suppress dynamic map pollution
 * - Transforms /semantic_obstacles from message frame (usually map) into
 *   this costmap's global frame (map or odom_combined)
 */
class SemanticCostVelocityLayer : public nav2_costmap_2d::CostmapLayer
{
public:
  SemanticCostVelocityLayer();
  ~SemanticCostVelocityLayer() override;

  void onInitialize() override;
  void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y, double * max_x, double * max_y) override;
  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid,
    int min_i, int min_j, int max_i, int max_j) override;
  void reset() override;
  bool isClearable() override;
  void activate() override;
  void deactivate() override;
  void matchSize() override;

private:
  void obstacleCallback(const semantic_obstacle_msgs::msg::SemanticObstacleArray::SharedPtr msg);
  ClassModelParams paramsForType(int type) const;
  void ensureVelocityBuffer(unsigned int size_x, unsigned int size_y);
  void clearLayerWindow(int min_i, int min_j, int max_i, int max_j);
  void paintObstacle(
    const semantic_obstacle_msgs::msg::SemanticObstacle & obs,
    int min_i, int min_j, int max_i, int max_j);
  void publishDebugGrids();

  /** Copy raw obstacles into costmap frame. Returns false if TF unavailable. */
  bool getObstaclesInCostmapFrame(
    std::vector<semantic_obstacle_msgs::msg::SemanticObstacle> & out);

  bool transformObstacle(
    const semantic_obstacle_msgs::msg::SemanticObstacle & in,
    const geometry_msgs::msg::TransformStamped & tf,
    semantic_obstacle_msgs::msg::SemanticObstacle & out) const;

  rclcpp::Subscription<semantic_obstacle_msgs::msg::SemanticObstacleArray>::SharedPtr sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr cost_grid_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr vmax_grid_pub_;

  std::mutex data_mutex_;
  std::vector<semantic_obstacle_msgs::msg::SemanticObstacle> obstacle_list_;
  std::string obstacle_frame_{"map"};
  rclcpp::Time last_obstacle_stamp_{0, 0, RCL_ROS_TIME};

  bool have_prev_bounds_{false};
  double prev_min_x_{0}, prev_min_y_{0}, prev_max_x_{0}, prev_max_y_{0};

  bool enabled_{true};
  std::string topic_{"/semantic_obstacles"};
  double obstacle_timeout_sec_{0.8};
  double c_max_{253.0};
  double v_free_{0.5};
  double min_ignore_range_{0.9};
  double robot_x_{0.0};
  double robot_y_{0.0};
  double default_body_radius_{0.15};
  bool publish_debug_grids_{true};
  /** Only local costmap should publish /semantic_vmax_grid for MPC (avoids map/odom fight). */
  bool publish_vmax_grid_{false};
  double min_obstacle_range_{0.9};
  double ignore_near_robot_m_{0.9};
  double tf_tolerance_sec_{0.2};

  std::unordered_map<int, ClassModelParams> class_params_;

  std::vector<float> vmax_buffer_;
  unsigned int vmax_size_x_{0};
  unsigned int vmax_size_y_{0};
};

}  // namespace semantic_diff_nav
