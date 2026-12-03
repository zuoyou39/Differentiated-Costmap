#pragma once

#include "nav2_core/controller.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>

#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace semantic_diff_nav
{

/**
 * Sampling MPC for Mecanum (holonomic) base.
 * Extended cost:
 *   J = Σ(||x-xref||^2 + ||u||^2) + Σ C(x,y) + Σ (v / vmax(x,y))^2
 * Control u = [vx, vy, wz] in robot frame.
 */
class SemanticMpcController : public nav2_core::Controller
{
public:
  SemanticMpcController() = default;
  ~SemanticMpcController() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;
  void setPlan(const nav_msgs::msg::Path & path) override;

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;

  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;

private:
  struct Sample
  {
    double vx{0.0};
    double vy{0.0};
    double wz{0.0};
  };

  struct TrajCost
  {
    double total{1e9};
    double track{0.0};
    double ctrl{0.0};
    double grid_cost{0.0};
    double v_limit{0.0};
  };

  void vmaxCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
  double lookupCost(double x, double y) const;
  double lookupVmax(double x, double y) const;
  double pathTrackingCost(double x, double y, double yaw) const;
  TrajCost evaluateTrajectory(
    double x, double y, double yaw,
    double vx0, double vy0, const Sample & u) const;
  geometry_msgs::msg::TwistStamped makeCmd(
    const builtin_interfaces::msg::Time & stamp,
    double vx, double vy, double wz) const;

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav2_costmap_2d::Costmap2D * costmap_{nullptr};
  std::string name_;
  std::string plugin_name_;

  rclcpp::Logger logger_{rclcpp::get_logger("SemanticMpcController")};
  rclcpp::Clock::SharedPtr clock_;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr vmax_sub_;
  mutable std::mutex vmax_mutex_;
  nav_msgs::msg::OccupancyGrid vmax_grid_;
  bool has_vmax_{false};

  nav_msgs::msg::Path global_plan_;
  mutable std::mutex plan_mutex_;

  int horizon_{12};
  double dt_{0.1};
  int sample_vx_{7};
  int sample_vy_{7};
  int sample_w_{9};
  double max_vx_{0.5};
  double max_vy_{0.5};
  double max_w_{1.2};
  double max_accel_{0.8};
  double max_dw_{1.5};
  double w_track_{1.0};
  double w_ctrl_{0.05};
  double w_cost_{0.02};
  double w_vlim_{1.0};
  double v_free_{0.5};
  double goal_tol_{0.25};
  double speed_limit_{0.5};
  bool speed_limit_percent_{false};
  std::string vmax_topic_{"/semantic_vmax_grid"};
};

}  // namespace semantic_diff_nav
