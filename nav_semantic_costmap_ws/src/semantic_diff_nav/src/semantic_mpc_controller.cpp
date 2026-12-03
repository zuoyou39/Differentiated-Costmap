#include "semantic_diff_nav/semantic_mpc_controller.hpp"

#include <pluginlib/class_list_macros.hpp>
#include <tf2/utils.h>

#include <algorithm>
#include <cmath>
#include <limits>

PLUGINLIB_EXPORT_CLASS(semantic_diff_nav::SemanticMpcController, nav2_core::Controller)

namespace semantic_diff_nav
{

void SemanticMpcController::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("SemanticMpcController: weak node expired");
  }

  tf_ = tf;
  costmap_ros_ = costmap_ros;
  costmap_ = costmap_ros_->getCostmap();
  plugin_name_ = name;
  name_ = name;
  logger_ = node->get_logger();
  clock_ = node->get_clock();

  auto declare = [&](const std::string & key, const rclcpp::ParameterValue & val) {
    if (!node->has_parameter(name + "." + key)) {
      node->declare_parameter(name + "." + key, val);
    }
  };

  declare("horizon", rclcpp::ParameterValue(12));
  declare("dt", rclcpp::ParameterValue(0.1));
  declare("sample_vx", rclcpp::ParameterValue(7));
  declare("sample_vy", rclcpp::ParameterValue(7));
  declare("sample_w", rclcpp::ParameterValue(9));
  declare("max_vx", rclcpp::ParameterValue(0.5));
  declare("max_vy", rclcpp::ParameterValue(0.5));
  declare("max_w", rclcpp::ParameterValue(1.2));
  declare("max_accel", rclcpp::ParameterValue(0.8));
  declare("max_dw", rclcpp::ParameterValue(1.5));
  declare("w_track", rclcpp::ParameterValue(1.0));
  declare("w_ctrl", rclcpp::ParameterValue(0.05));
  declare("w_cost", rclcpp::ParameterValue(0.02));
  declare("w_vlim", rclcpp::ParameterValue(1.0));
  declare("v_free", rclcpp::ParameterValue(0.5));
  declare("goal_tol", rclcpp::ParameterValue(0.25));
  declare("vmax_topic", rclcpp::ParameterValue(std::string("/semantic_vmax_grid")));

  node->get_parameter(name + ".horizon", horizon_);
  node->get_parameter(name + ".dt", dt_);
  node->get_parameter(name + ".sample_vx", sample_vx_);
  node->get_parameter(name + ".sample_vy", sample_vy_);
  node->get_parameter(name + ".sample_w", sample_w_);
  node->get_parameter(name + ".max_vx", max_vx_);
  node->get_parameter(name + ".max_vy", max_vy_);
  node->get_parameter(name + ".max_w", max_w_);
  node->get_parameter(name + ".max_accel", max_accel_);
  node->get_parameter(name + ".max_dw", max_dw_);
  node->get_parameter(name + ".w_track", w_track_);
  node->get_parameter(name + ".w_ctrl", w_ctrl_);
  node->get_parameter(name + ".w_cost", w_cost_);
  node->get_parameter(name + ".w_vlim", w_vlim_);
  node->get_parameter(name + ".v_free", v_free_);
  node->get_parameter(name + ".goal_tol", goal_tol_);
  node->get_parameter(name + ".vmax_topic", vmax_topic_);

  speed_limit_ = std::max(max_vx_, max_vy_);
  // Match publisher QoS (transient_local + reliable) so vmax is received
  const auto vmax_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
  vmax_sub_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
    vmax_topic_, vmax_qos,
    std::bind(&SemanticMpcController::vmaxCallback, this, std::placeholders::_1));

  RCLCPP_INFO(
    logger_,
    "SemanticMpcController (Mecanum) configured. vmax_topic=%s",
    vmax_topic_.c_str());
}

void SemanticMpcController::cleanup()
{
  vmax_sub_.reset();
}

void SemanticMpcController::activate() {}
void SemanticMpcController::deactivate() {}

void SemanticMpcController::setPlan(const nav_msgs::msg::Path & path)
{
  std::lock_guard<std::mutex> lock(plan_mutex_);
  global_plan_ = path;
}

void SemanticMpcController::setSpeedLimit(const double & speed_limit, const bool & percentage)
{
  speed_limit_percent_ = percentage;
  const double base = std::max(max_vx_, max_vy_);
  if (percentage) {
    speed_limit_ = base * speed_limit / 100.0;
  } else {
    speed_limit_ = speed_limit;
  }
}

void SemanticMpcController::vmaxCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(vmax_mutex_);
  vmax_grid_ = *msg;
  has_vmax_ = true;
}

double SemanticMpcController::lookupCost(double x, double y) const
{
  unsigned int mx = 0, my = 0;
  if (!costmap_->worldToMap(x, y, mx, my)) {
    return 254.0;
  }
  const unsigned char c = costmap_->getCost(mx, my);
  if (c == nav2_costmap_2d::NO_INFORMATION) {
    return 100.0;
  }
  return static_cast<double>(c);
}

double SemanticMpcController::lookupVmax(double x, double y) const
{
  std::lock_guard<std::mutex> lock(vmax_mutex_);
  if (!has_vmax_ || vmax_grid_.data.empty()) {
    return v_free_;
  }

  const auto & info = vmax_grid_.info;
  const int mx = static_cast<int>(std::floor((x - info.origin.position.x) / info.resolution));
  const int my = static_cast<int>(std::floor((y - info.origin.position.y) / info.resolution));
  if (mx < 0 || my < 0 ||
    mx >= static_cast<int>(info.width) || my >= static_cast<int>(info.height))
  {
    return v_free_;
  }
  const int8_t occ = vmax_grid_.data[my * info.width + mx];
  if (occ < 0) {
    return v_free_;
  }
  // OccupancyGrid stores vmax as percent of v_free
  return v_free_ * (static_cast<double>(occ) / 100.0);
}

double SemanticMpcController::pathTrackingCost(double x, double y, double yaw) const
{
  std::lock_guard<std::mutex> lock(plan_mutex_);
  if (global_plan_.poses.empty()) {
    return 0.0;
  }

  double best = std::numeric_limits<double>::max();
  size_t best_i = 0;
  for (size_t i = 0; i < global_plan_.poses.size(); ++i) {
    const auto & p = global_plan_.poses[i].pose.position;
    const double d = std::hypot(p.x - x, p.y - y);
    if (d < best) {
      best = d;
      best_i = i;
    }
  }

  double yaw_err = 0.0;
  if (best_i + 1 < global_plan_.poses.size()) {
    const auto & a = global_plan_.poses[best_i].pose.position;
    const auto & b = global_plan_.poses[best_i + 1].pose.position;
    const double path_yaw = std::atan2(b.y - a.y, b.x - a.x);
    yaw_err = std::atan2(std::sin(yaw - path_yaw), std::cos(yaw - path_yaw));
  }
  // Holonomic: yaw error weight lower (can translate sideways)
  return best * best + 0.1 * yaw_err * yaw_err;
}

SemanticMpcController::TrajCost SemanticMpcController::evaluateTrajectory(
  double x, double y, double yaw,
  double vx0, double vy0, const Sample & u) const
{
  TrajCost J;
  double vx = vx0;
  double vy = vy0;

  for (int k = 0; k < horizon_; ++k) {
    const double dvx = std::clamp(u.vx - vx, -max_accel_ * dt_, max_accel_ * dt_);
    const double dvy = std::clamp(u.vy - vy, -max_accel_ * dt_, max_accel_ * dt_);
    vx = std::clamp(vx + dvx, -max_vx_, max_vx_);
    vy = std::clamp(vy + dvy, -max_vy_, max_vy_);

    // Clamp planar speed by external speed limit
    const double speed = std::hypot(vx, vy);
    const double v_cap = std::min(speed_limit_, std::max(max_vx_, max_vy_));
    if (speed > v_cap && speed > 1e-6) {
      const double s = v_cap / speed;
      vx *= s;
      vy *= s;
    }

    const double wz = std::clamp(u.wz, -max_w_, max_w_);

    // Body -> world for Mecanum
    x += (vx * std::cos(yaw) - vy * std::sin(yaw)) * dt_;
    y += (vx * std::sin(yaw) + vy * std::cos(yaw)) * dt_;
    yaw += wz * dt_;

    const double C = lookupCost(x, y);
    if (C >= nav2_costmap_2d::LETHAL_OBSTACLE) {
      J.total = 1e6;
      return J;
    }

    const double v_mag = std::hypot(vx, vy);
    const double vmax = std::max(0.05, lookupVmax(x, y));
    J.track += pathTrackingCost(x, y, yaw);
    J.ctrl += (u.vx * u.vx + u.vy * u.vy + u.wz * u.wz);
    J.grid_cost += C;                         // Σ C(x,y)
    J.v_limit += std::pow(v_mag / vmax, 2.0); // Σ (v/vmax)^2
  }

  J.total = w_track_ * J.track + w_ctrl_ * J.ctrl + w_cost_ * J.grid_cost + w_vlim_ * J.v_limit;
  return J;
}

geometry_msgs::msg::TwistStamped SemanticMpcController::makeCmd(
  const builtin_interfaces::msg::Time & stamp,
  double vx, double vy, double wz) const
{
  geometry_msgs::msg::TwistStamped cmd;
  cmd.header.stamp = stamp;
  cmd.header.frame_id = costmap_ros_->getBaseFrameID();
  cmd.twist.linear.x = vx;
  cmd.twist.linear.y = vy;
  cmd.twist.angular.z = wz;
  return cmd;
}

geometry_msgs::msg::TwistStamped SemanticMpcController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * /*goal_checker*/)
{
  const double x = pose.pose.position.x;
  const double y = pose.pose.position.y;
  const double yaw = tf2::getYaw(pose.pose.orientation);
  const double vx0 = velocity.linear.x;
  const double vy0 = velocity.linear.y;

  {
    std::lock_guard<std::mutex> lock(plan_mutex_);
    if (!global_plan_.poses.empty()) {
      const auto & g = global_plan_.poses.back().pose.position;
      if (std::hypot(g.x - x, g.y - y) < goal_tol_) {
        return makeCmd(pose.header.stamp, 0.0, 0.0, 0.0);
      }
    }
  }

  Sample best_u{0.0, 0.0, 0.0};
  TrajCost best;
  best.total = std::numeric_limits<double>::max();

  auto linspace = [](double lo, double hi, int n) {
    std::vector<double> vals;
    if (n <= 1) {
      vals.push_back(0.5 * (lo + hi));
      return vals;
    }
    vals.reserve(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i) {
      vals.push_back(lo + (hi - lo) * i / (n - 1));
    }
    return vals;
  };

  const double vx_lim = std::min(max_vx_, speed_limit_);
  const double vy_lim = std::min(max_vy_, speed_limit_);
  const auto vxs = linspace(-vx_lim, vx_lim, sample_vx_);
  const auto vys = linspace(-vy_lim, vy_lim, sample_vy_);
  const auto wzs = linspace(-max_w_, max_w_, sample_w_);

  for (double vx : vxs) {
    for (double vy : vys) {
      if (std::hypot(vx - vx0, vy - vy0) > max_accel_ * dt_ * 4.0) {
        continue;
      }
      for (double wz : wzs) {
        Sample u{vx, vy, wz};
        const TrajCost J = evaluateTrajectory(x, y, yaw, vx0, vy0, u);
        if (J.total < best.total) {
          best = J;
          best_u = u;
        }
      }
    }
  }

  RCLCPP_DEBUG(
    logger_,
    "MPC best vx=%.2f vy=%.2f wz=%.2f J=%.2f (track=%.2f cost=%.2f vlim=%.2f)",
    best_u.vx, best_u.vy, best_u.wz, best.total, best.track, best.grid_cost, best.v_limit);

  return makeCmd(pose.header.stamp, best_u.vx, best_u.vy, best_u.wz);
}

}  // namespace semantic_diff_nav
