#include "semantic_diff_nav/semantic_cost_velocity_layer.hpp"

#include "nav2_costmap_2d/cost_values.hpp"

#include <pluginlib/class_list_macros.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

PLUGINLIB_EXPORT_CLASS(semantic_diff_nav::SemanticCostVelocityLayer, nav2_costmap_2d::Layer)

namespace semantic_diff_nav
{

SemanticCostVelocityLayer::SemanticCostVelocityLayer() = default;
SemanticCostVelocityLayer::~SemanticCostVelocityLayer() = default;

void SemanticCostVelocityLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("SemanticCostVelocityLayer: expired node");
  }

  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("topic", rclcpp::ParameterValue(std::string("/semantic_obstacles")));
  declareParameter("obstacle_timeout_sec", rclcpp::ParameterValue(0.8));
  declareParameter("c_max", rclcpp::ParameterValue(253.0));
  declareParameter("v_free", rclcpp::ParameterValue(0.5));
  declareParameter("default_body_radius", rclcpp::ParameterValue(0.2));
  declareParameter("publish_debug_grids", rclcpp::ParameterValue(true));
  // Default false: enable only on local_costmap so MPC gets odom-frame vmax
  declareParameter("publish_vmax_grid", rclcpp::ParameterValue(false));
  declareParameter("min_ignore_range", rclcpp::ParameterValue(0.9));
  declareParameter("ignore_near_robot_m", rclcpp::ParameterValue(0.9));
  declareParameter("tf_tolerance_sec", rclcpp::ParameterValue(0.2));

  declareParameter("static.r_ban", rclcpp::ParameterValue(0.20));
  declareParameter("static.r_inf", rclcpp::ParameterValue(0.20));
  declareParameter("static.theta_c", rclcpp::ParameterValue(8.0));
  declareParameter("static.s_v", rclcpp::ParameterValue(6.0));
  declareParameter("static.x0", rclcpp::ParameterValue(0.45));

  declareParameter("semi.r_ban", rclcpp::ParameterValue(0.25));
  declareParameter("semi.r_inf", rclcpp::ParameterValue(0.50));
  declareParameter("semi.theta_c", rclcpp::ParameterValue(9.0));
  declareParameter("semi.s_v", rclcpp::ParameterValue(8.0));
  declareParameter("semi.x0", rclcpp::ParameterValue(0.42));

  declareParameter("dynamic.r_ban", rclcpp::ParameterValue(0.25));
  declareParameter("dynamic.r_inf", rclcpp::ParameterValue(0.90));
  declareParameter("dynamic.theta_c", rclcpp::ParameterValue(11.0));
  declareParameter("dynamic.s_v", rclcpp::ParameterValue(12.0));
  declareParameter("dynamic.x0", rclcpp::ParameterValue(0.38));

  declareParameter("unknown.r_ban", rclcpp::ParameterValue(0.25));
  declareParameter("unknown.r_inf", rclcpp::ParameterValue(0.50));
  declareParameter("unknown.theta_c", rclcpp::ParameterValue(9.0));
  declareParameter("unknown.s_v", rclcpp::ParameterValue(9.0));
  declareParameter("unknown.x0", rclcpp::ParameterValue(0.42));

  declareParameter("far.r_ban", rclcpp::ParameterValue(0.45));
  declareParameter("far.r_inf", rclcpp::ParameterValue(0.9));
  declareParameter("far.theta_c", rclcpp::ParameterValue(8.0));
  declareParameter("far.s_v", rclcpp::ParameterValue(8.0));
  declareParameter("far.x0", rclcpp::ParameterValue(0.45));

  node->get_parameter(name_ + ".enabled", enabled_);
  node->get_parameter(name_ + ".topic", topic_);
  node->get_parameter(name_ + ".obstacle_timeout_sec", obstacle_timeout_sec_);
  node->get_parameter(name_ + ".c_max", c_max_);
  node->get_parameter(name_ + ".v_free", v_free_);
  node->get_parameter(name_ + ".default_body_radius", default_body_radius_);
  node->get_parameter(name_ + ".publish_debug_grids", publish_debug_grids_);
  node->get_parameter(name_ + ".publish_vmax_grid", publish_vmax_grid_);
  node->get_parameter(name_ + ".min_ignore_range", min_ignore_range_);
  node->get_parameter(name_ + ".ignore_near_robot_m", ignore_near_robot_m_);
  node->get_parameter(name_ + ".tf_tolerance_sec", tf_tolerance_sec_);
  min_obstacle_range_ = ignore_near_robot_m_;

  auto load_class = [&](const std::string & prefix, int type_id) {
    ClassModelParams p;
    node->get_parameter(name_ + "." + prefix + ".r_ban", p.r_ban);
    node->get_parameter(name_ + "." + prefix + ".r_inf", p.r_inf);
    node->get_parameter(name_ + "." + prefix + ".theta_c", p.theta_c);
    node->get_parameter(name_ + "." + prefix + ".s_v", p.s_v);
    node->get_parameter(name_ + "." + prefix + ".x0", p.x0);
    class_params_[type_id] = p;
  };
  load_class("static", 0);
  load_class("semi", 1);
  load_class("dynamic", 2);
  load_class("unknown", 3);
  load_class("far", 4);
  {
    auto & ps = class_params_[0];
    if (ps.r_inf > ps.r_ban) {
      ps.r_inf = ps.r_ban;
    }
  }

  RCLCPP_INFO(
    logger_,
    "Inflation radii [m]: static(red-only)=%.2f | semi=%.2f/%.2f | dynamic=%.2f/%.2f",
    class_params_[0].r_ban,
    class_params_[1].r_ban, class_params_[1].r_inf,
    class_params_[2].r_ban, class_params_[2].r_inf);

  sub_ = node->create_subscription<semantic_obstacle_msgs::msg::SemanticObstacleArray>(
    topic_, rclcpp::QoS(10).reliable(),
    std::bind(&SemanticCostVelocityLayer::obstacleCallback, this, std::placeholders::_1));

  const auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
  if (publish_debug_grids_) {
    cost_grid_pub_ = node->create_publisher<nav_msgs::msg::OccupancyGrid>(
      "/semantic_cost_grid", map_qos);
  }
  if (publish_vmax_grid_) {
    vmax_grid_pub_ = node->create_publisher<nav_msgs::msg::OccupancyGrid>(
      "/semantic_vmax_grid", map_qos);
  }

  current_ = true;
  matchSize();
  RCLCPP_INFO(
    logger_,
    "SemanticCostVelocityLayer ready topic=%s publish_vmax_grid=%s (TF into costmap frame)",
    topic_.c_str(), publish_vmax_grid_ ? "true" : "false");
}

void SemanticCostVelocityLayer::matchSize()
{
  CostmapLayer::matchSize();
  auto * master = layered_costmap_->getCostmap();
  ensureVelocityBuffer(master->getSizeInCellsX(), master->getSizeInCellsY());
}

void SemanticCostVelocityLayer::activate() {}
void SemanticCostVelocityLayer::deactivate() {}

void SemanticCostVelocityLayer::reset()
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  obstacle_list_.clear();
  have_prev_bounds_ = false;
  resetMaps();
  std::fill(vmax_buffer_.begin(), vmax_buffer_.end(), static_cast<float>(v_free_));
  current_ = true;
}

bool SemanticCostVelocityLayer::isClearable()
{
  return true;
}

void SemanticCostVelocityLayer::obstacleCallback(
  const semantic_obstacle_msgs::msg::SemanticObstacleArray::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  obstacle_list_.assign(msg->obstacles.begin(), msg->obstacles.end());
  obstacle_frame_ = msg->header.frame_id.empty() ? "map" : msg->header.frame_id;
  last_obstacle_stamp_ = msg->header.stamp;
  current_ = true;
}

ClassModelParams SemanticCostVelocityLayer::paramsForType(int type) const
{
  auto it = class_params_.find(type);
  if (it != class_params_.end()) {
    return it->second;
  }
  return class_params_.at(3);
}

void SemanticCostVelocityLayer::ensureVelocityBuffer(unsigned int size_x, unsigned int size_y)
{
  if (vmax_buffer_.size() != static_cast<size_t>(size_x * size_y) ||
    vmax_size_x_ != size_x || vmax_size_y_ != size_y)
  {
    vmax_size_x_ = size_x;
    vmax_size_y_ = size_y;
    vmax_buffer_.assign(static_cast<size_t>(size_x * size_y), static_cast<float>(v_free_));
  }
}

void SemanticCostVelocityLayer::clearLayerWindow(int min_i, int min_j, int max_i, int max_j)
{
  for (int j = min_j; j < max_j; ++j) {
    for (int i = min_i; i < max_i; ++i) {
      setCost(i, j, nav2_costmap_2d::FREE_SPACE);
      vmax_buffer_[getIndex(i, j)] = static_cast<float>(v_free_);
    }
  }
}

bool SemanticCostVelocityLayer::transformObstacle(
  const semantic_obstacle_msgs::msg::SemanticObstacle & in,
  const geometry_msgs::msg::TransformStamped & tf,
  semantic_obstacle_msgs::msg::SemanticObstacle & out) const
{
  out = in;
  geometry_msgs::msg::PointStamped pin, pout;
  pin.header.frame_id = tf.header.frame_id;  // unused by doTransform when using stamped tf
  pin.point = in.position;
  tf2::doTransform(pin, pout, tf);
  out.position = pout.point;

  out.points.clear();
  out.points.reserve(in.points.size());
  for (const auto & pt : in.points) {
    pin.point = pt;
    tf2::doTransform(pin, pout, tf);
    out.points.push_back(pout.point);
  }
  if (out.points.empty()) {
    out.points.push_back(out.position);
  }
  return true;
}

bool SemanticCostVelocityLayer::getObstaclesInCostmapFrame(
  std::vector<semantic_obstacle_msgs::msg::SemanticObstacle> & out)
{
  out.clear();
  std::string src_frame;
  std::vector<semantic_obstacle_msgs::msg::SemanticObstacle> raw;
  rclcpp::Time stamp;
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    raw = obstacle_list_;
    src_frame = obstacle_frame_;
    stamp = last_obstacle_stamp_;
  }

  if (raw.empty()) {
    return true;
  }

  const std::string dst_frame = layered_costmap_->getGlobalFrameID();
  if (src_frame.empty()) {
    src_frame = "map";
  }

  if (src_frame == dst_frame) {
    out = std::move(raw);
    return true;
  }

  auto node = node_.lock();
  if (!tf_) {
    if (node) {
      RCLCPP_WARN_THROTTLE(
        logger_, *node->get_clock(), 2000,
        "SemanticCostVelocityLayer: no TF buffer, cannot %s -> %s",
        src_frame.c_str(), dst_frame.c_str());
    }
    return false;
  }

  geometry_msgs::msg::TransformStamped tf_stamped;
  try {
    // Latest transform: AMCL continuously updates map<->odom
    tf_stamped = tf_->lookupTransform(
      dst_frame, src_frame, tf2::TimePointZero,
      tf2::durationFromSec(tf_tolerance_sec_));
  } catch (const tf2::TransformException & ex) {
    if (node) {
      RCLCPP_WARN_THROTTLE(
        logger_, *node->get_clock(), 2000,
        "SemanticCostVelocityLayer TF %s<-%s failed: %s",
        dst_frame.c_str(), src_frame.c_str(), ex.what());
    }
    return false;
  }

  out.reserve(raw.size());
  for (const auto & obs : raw) {
    semantic_obstacle_msgs::msg::SemanticObstacle transformed;
    transformObstacle(obs, tf_stamped, transformed);
    out.push_back(std::move(transformed));
  }

  (void)stamp;
  return true;
}

void SemanticCostVelocityLayer::paintObstacle(
  const semantic_obstacle_msgs::msg::SemanticObstacle & obs,
  int min_i, int min_j, int max_i, int max_j)
{
  const auto p = paramsForType(obs.type);
  const double r_ban = std::max(0.0, p.r_ban);
  const bool red_only = (obs.type == 0) || (p.r_inf <= r_ban + 1e-9);
  const double r_outer = red_only ? r_ban : p.r_inf;
  if (r_outer <= 1e-9) {
    return;
  }

  std::vector<geometry_msgs::msg::Point> pts = obs.points;
  if (pts.empty()) {
    pts.push_back(obs.position);
  }

  // Ignore obstacles whose footprint is entirely within min_ignore_range of robot
  if (min_ignore_range_ > 1e-6) {
    bool all_near = true;
    for (const auto & pt : pts) {
      if (std::hypot(pt.x - robot_x_, pt.y - robot_y_) >= min_ignore_range_) {
        all_near = false;
        break;
      }
    }
    if (std::hypot(obs.position.x - robot_x_, obs.position.y - robot_y_) >= min_ignore_range_) {
      all_near = false;
    }
    if (all_near) {
      return;
    }
  }

  const double res = getResolution();
  const int r_cells = static_cast<int>(std::ceil(r_outer / res));

  for (const auto & pt : pts) {
    unsigned int mx = 0, my = 0;
    if (!worldToMap(pt.x, pt.y, mx, my)) {
      continue;
    }

    for (int dy = -r_cells; dy <= r_cells; ++dy) {
      for (int dx = -r_cells; dx <= r_cells; ++dx) {
        const int cx = static_cast<int>(mx) + dx;
        const int cy = static_cast<int>(my) + dy;
        if (cx < min_i || cy < min_j || cx >= max_i || cy >= max_j) {
          continue;
        }
        if (cx < 0 || cy < 0 ||
          cx >= static_cast<int>(getSizeInCellsX()) ||
          cy >= static_cast<int>(getSizeInCellsY()))
        {
          continue;
        }

        const double d = std::hypot(dx * res, dy * res);
        if (d > r_outer) {
          continue;
        }

        unsigned char new_cost = 0;
        float new_vmax = static_cast<float>(v_free_);
        if (d <= r_ban) {
          new_cost = nav2_costmap_2d::LETHAL_OBSTACLE;
          new_vmax = 0.0f;
        } else if (!red_only) {
          const double xi = normalizedXi(d, r_ban, r_outer);
          const double ck = costFromXi(xi, c_max_, p.theta_c, p.x0);
          const double vk = vmaxFromXi(xi, v_free_, p.s_v, p.x0);
          new_cost = toNavCost(ck, c_max_);
          new_vmax = static_cast<float>(vk);
        } else {
          continue;
        }

        const unsigned char old = getCost(cx, cy);
        if (old == nav2_costmap_2d::NO_INFORMATION || new_cost > old) {
          setCost(cx, cy, new_cost);
        }
        const unsigned int idx = getIndex(cx, cy);
        vmax_buffer_[idx] = std::min(vmax_buffer_[idx], new_vmax);
      }
    }
  }
}

void SemanticCostVelocityLayer::updateBounds(
  double robot_x, double robot_y, double /*robot_yaw*/,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  if (!enabled_) {
    return;
  }

  robot_x_ = robot_x;
  robot_y_ = robot_y;

  auto node = node_.lock();
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (node && obstacle_timeout_sec_ > 0.0 && !obstacle_list_.empty()) {
      const double age = (node->now() - last_obstacle_stamp_).seconds();
      if (last_obstacle_stamp_.nanoseconds() > 0 && age > obstacle_timeout_sec_) {
        std::vector<semantic_obstacle_msgs::msg::SemanticObstacle> kept;
        for (const auto & o : obstacle_list_) {
          if (o.type == 0) {
            kept.push_back(o);
          }
        }
        obstacle_list_.swap(kept);
      }
    }
  }

  std::vector<semantic_obstacle_msgs::msg::SemanticObstacle> local_obs;
  if (!getObstaclesInCostmapFrame(local_obs)) {
    // Keep previous bounds so stale paint can be cleared next successful cycle
    if (have_prev_bounds_) {
      *min_x = std::min(*min_x, prev_min_x_);
      *min_y = std::min(*min_y, prev_min_y_);
      *max_x = std::max(*max_x, prev_max_x_);
      *max_y = std::max(*max_y, prev_max_y_);
    }
    return;
  }

  if (have_prev_bounds_) {
    *min_x = std::min(*min_x, prev_min_x_);
    *min_y = std::min(*min_y, prev_min_y_);
    *max_x = std::max(*max_x, prev_max_x_);
    *max_y = std::max(*max_y, prev_max_y_);
  }

  double cur_min_x = 1e9, cur_min_y = 1e9, cur_max_x = -1e9, cur_max_y = -1e9;
  bool any = false;
  for (const auto & obs : local_obs) {
    const auto p = paramsForType(obs.type);
    const double r = p.r_inf;
    auto expand = [&](double x, double y) {
      any = true;
      cur_min_x = std::min(cur_min_x, x - r);
      cur_min_y = std::min(cur_min_y, y - r);
      cur_max_x = std::max(cur_max_x, x + r);
      cur_max_y = std::max(cur_max_y, y + r);
      *min_x = std::min(*min_x, x - r);
      *min_y = std::min(*min_y, y - r);
      *max_x = std::max(*max_x, x + r);
      *max_y = std::max(*max_y, y + r);
    };
    if (!obs.points.empty()) {
      for (const auto & pt : obs.points) {
        expand(pt.x, pt.y);
      }
    } else {
      expand(obs.position.x, obs.position.y);
    }
  }

  if (any) {
    prev_min_x_ = cur_min_x;
    prev_min_y_ = cur_min_y;
    prev_max_x_ = cur_max_x;
    prev_max_y_ = cur_max_y;
    have_prev_bounds_ = true;
  } else if (have_prev_bounds_) {
    have_prev_bounds_ = false;
  }
}

void SemanticCostVelocityLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid,
  int min_i, int min_j, int max_i, int max_j)
{
  if (!enabled_) {
    return;
  }

  std::vector<semantic_obstacle_msgs::msg::SemanticObstacle> local_obs;
  if (!getObstaclesInCostmapFrame(local_obs)) {
    current_ = false;
    return;
  }

  ensureVelocityBuffer(getSizeInCellsX(), getSizeInCellsY());

  min_i = std::max(0, min_i);
  min_j = std::max(0, min_j);
  max_i = std::min(static_cast<int>(getSizeInCellsX()), max_i);
  max_j = std::min(static_cast<int>(getSizeInCellsY()), max_j);

  clearLayerWindow(min_i, min_j, max_i, max_j);

  for (const auto & obs : local_obs) {
    const double dist_robot = std::hypot(
      obs.position.x - robot_x_, obs.position.y - robot_y_);
    if (min_obstacle_range_ > 1e-6 && dist_robot < min_obstacle_range_) {
      continue;
    }
    paintObstacle(obs, min_i, min_j, max_i, max_j);
  }

  updateWithMax(master_grid, min_i, min_j, max_i, max_j);

  if (publish_debug_grids_ || publish_vmax_grid_) {
    publishDebugGrids();
  }
  current_ = true;
}

void SemanticCostVelocityLayer::publishDebugGrids()
{
  auto fill_meta = [&](nav_msgs::msg::OccupancyGrid & msg) {
    msg.header.stamp = node_.lock() ? node_.lock()->now() : rclcpp::Time(0);
    msg.header.frame_id = layered_costmap_->getGlobalFrameID();
    msg.info.resolution = getResolution();
    msg.info.width = getSizeInCellsX();
    msg.info.height = getSizeInCellsY();
    msg.info.origin.position.x = getOriginX();
    msg.info.origin.position.y = getOriginY();
    msg.info.origin.orientation.w = 1.0;
    msg.data.assign(msg.info.width * msg.info.height, 0);
  };

  nav_msgs::msg::OccupancyGrid cost_msg;
  nav_msgs::msg::OccupancyGrid vmax_msg;
  if (publish_debug_grids_ && cost_grid_pub_) {
    fill_meta(cost_msg);
  }
  if (publish_vmax_grid_ && vmax_grid_pub_) {
    fill_meta(vmax_msg);
  }

  for (unsigned int j = 0; j < getSizeInCellsY(); ++j) {
    for (unsigned int i = 0; i < getSizeInCellsX(); ++i) {
      const unsigned int idx = getIndex(i, j);
      if (publish_debug_grids_ && cost_grid_pub_) {
        const unsigned char c = getCost(i, j);
        if (c == nav2_costmap_2d::LETHAL_OBSTACLE) {
          cost_msg.data[idx] = 100;
        } else if (c == nav2_costmap_2d::NO_INFORMATION) {
          cost_msg.data[idx] = -1;
        } else if (c == nav2_costmap_2d::FREE_SPACE) {
          cost_msg.data[idx] = 0;
        } else {
          cost_msg.data[idx] = static_cast<int8_t>(std::clamp(c * 100 / 254, 0, 100));
        }
      }
      if (publish_vmax_grid_ && vmax_grid_pub_ && idx < vmax_buffer_.size()) {
        vmax_msg.data[idx] = toOccPercent(vmax_buffer_[idx], v_free_);
      }
    }
  }

  if (publish_debug_grids_ && cost_grid_pub_) {
    cost_grid_pub_->publish(cost_msg);
  }
  if (publish_vmax_grid_ && vmax_grid_pub_) {
    vmax_grid_pub_->publish(vmax_msg);
  }
}

}  // namespace semantic_diff_nav
