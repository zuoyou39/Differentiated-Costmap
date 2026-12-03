#include "obstacle_fusion/adaptive_dbscan.hpp"
#include "obstacle_fusion/semantic_match.hpp"
#include "obstacle_fusion/grid_map_pub.hpp"
#include "obstacle_fusion/obstacle_cluster.hpp"
#include "semantic_obstacle_msgs/msg/semantic_obstacle_array.hpp"
#include "semantic_obstacle_msgs/msg/yolo_instance_array.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <Eigen/Geometry>
#include <cmath>
#include <map>
#include <opencv2/opencv.hpp>
#include <cv_bridge/cv_bridge.h>

#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>

using namespace rclcpp;

typedef message_filters::sync_policies::ApproximateTime<
  sensor_msgs::msg::LaserScan,
  sensor_msgs::msg::Image,
  semantic_obstacle_msgs::msg::YoloInstanceArray> SyncPolicy;

class FusionNode : public Node
{
public:
  FusionNode()
  : Node("obstacle_fusion_node"),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_)
  {
    declare_parameter("dbscan_k", 0.12);
    declare_parameter("min_cluster_points", 5);
    declare_parameter("max_lidar_range", 8.0);
    declare_parameter("min_obstacle_range", 0.9);
    declare_parameter("match_threshold_d", 0.6);
    declare_parameter("grid_resolution", 0.1);
    declare_parameter("grid_width", 40.0);
    declare_parameter("grid_height", 40.0);
    declare_parameter("grid_origin_x", -20.0);
    declare_parameter("grid_origin_y", -20.0);
    declare_parameter("sync_slop_sec", 3.0);
    declare_parameter("remote_fake_depth", 5.0);
    declare_parameter("wall_min_points", 15);
    declare_parameter("wall_min_extent", 0.80);

    declare_parameter("fx", 535.4);
    declare_parameter("fy", 539.2);
    declare_parameter("cx", 320.0);
    declare_parameter("cy", 240.0);
    declare_parameter("k1", 0.0387);
    declare_parameter("k2", 0.0747);
    declare_parameter("p1", 0.0029);
    declare_parameter("p2", -0.0037);
    declare_parameter("k3", 0.0);

    declare_parameter("camera_to_lidar_x", 0.37);
    declare_parameter("camera_to_lidar_y", 0.0);
    declare_parameter("camera_to_lidar_z", -0.66);
    declare_parameter("camera_to_lidar_rpy_r", 0.0);
    declare_parameter("camera_to_lidar_rpy_p", 0.05);
    declare_parameter("camera_to_lidar_rpy_y", 0.0);

    // Parallel arrays: COCO id -> semantic type (0静 1准静 2动)
    declare_parameter<std::vector<int64_t>>(
      "semantic_class_ids",
      {0, 1, 2, 3, 5, 7, 14, 15, 16, 17, 24, 26, 28, 39, 41, 56, 57, 58, 59, 60, 62, 63, 66, 73,
       9, 10, 11, 12, 13});
    declare_parameter<std::vector<int64_t>>(
      "semantic_class_types",
      {2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
       0, 0, 0, 0, 1});

    const double k = get_parameter("dbscan_k").as_double();
    const int min_pts = get_parameter("min_cluster_points").as_int();
    max_lidar_range_ = get_parameter("max_lidar_range").as_double();
    min_obstacle_range_ = get_parameter("min_obstacle_range").as_double();
    const double match_d = get_parameter("match_threshold_d").as_double();
    const double gr = get_parameter("grid_resolution").as_double();
    const double gw = get_parameter("grid_width").as_double();
    const double gh = get_parameter("grid_height").as_double();
    const double gox = get_parameter("grid_origin_x").as_double();
    const double goy = get_parameter("grid_origin_y").as_double();
    sync_slop_sec_ = get_parameter("sync_slop_sec").as_double();
    remote_fake_depth_ = get_parameter("remote_fake_depth").as_double();
    wall_min_points_ = get_parameter("wall_min_points").as_int();
    wall_min_extent_ = get_parameter("wall_min_extent").as_double();

    fx_ = get_parameter("fx").as_double();
    fy_ = get_parameter("fy").as_double();
    cx_ = get_parameter("cx").as_double();
    cy_ = get_parameter("cy").as_double();
    dist_coeffs_ = (cv::Mat_<double>(5, 1)
      << get_parameter("k1").as_double(),
      get_parameter("k2").as_double(),
      get_parameter("p1").as_double(),
      get_parameter("p2").as_double(),
      get_parameter("k3").as_double());
    cam_intrinsic_ = (cv::Mat_<double>(3, 3)
      << fx_, 0, cx_,
      0, fy_, cy_,
      0, 0, 1);

    std::map<int, int> sem_map;
    const auto ids = get_parameter("semantic_class_ids").as_integer_array();
    const auto types = get_parameter("semantic_class_types").as_integer_array();
    if (ids.size() != types.size()) {
      RCLCPP_WARN(get_logger(),
        "semantic_class_ids/types size mismatch (%zu vs %zu), using intersection",
        ids.size(), types.size());
    }
    const size_t nmap = std::min(ids.size(), types.size());
    for (size_t i = 0; i < nmap; ++i) {
      sem_map[static_cast<int>(ids[i])] = static_cast<int>(types[i]);
    }

    dbscan_ = std::make_shared<AdaptiveDBSCAN>(k, min_pts);
    matcher_ = std::make_shared<SemanticMatcher>(
      match_d, sem_map, wall_min_points_, wall_min_extent_);
    grid_pub_ = std::make_shared<GridMapPublisher>(gr, gw, gh, gox, goy);

    rmw_qos_profile_t qos = rmw_qos_profile_sensor_data;
    scan_sub_.subscribe(this, "/scan", qos);
    seg_mask_sub_.subscribe(this, "/yolo/seg_mask", qos);
    yolo_sub_.subscribe(this, "/yolo/instance_info", qos);

    sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(
      SyncPolicy(50), scan_sub_, seg_mask_sub_, yolo_sub_);
    sync_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(sync_slop_sec_));
    sync_->registerCallback(
      std::bind(
        &FusionNode::sync_callback, this,
        std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));

    grid_publisher_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/fusion/occupancy_grid", 10);
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/fusion/cluster_marker", 10);
    semantic_obs_pub_ = create_publisher<semantic_obstacle_msgs::msg::SemanticObstacleArray>(
      "/semantic_obstacles", rclcpp::QoS(10).reliable());

    const double tx = get_parameter("camera_to_lidar_x").as_double();
    const double ty = get_parameter("camera_to_lidar_y").as_double();
    const double tz = get_parameter("camera_to_lidar_z").as_double();
    const double r = get_parameter("camera_to_lidar_rpy_r").as_double();
    const double p = get_parameter("camera_to_lidar_rpy_p").as_double();
    const double y = get_parameter("camera_to_lidar_rpy_y").as_double();
    Eigen::Quaterniond q =
      Eigen::AngleAxisd(y, Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(p, Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(r, Eigen::Vector3d::UnitX());
    cam2lidar_.translation() << tx, ty, tz;
    cam2lidar_.linear() = q.toRotationMatrix();
    lidar2cam_ = cam2lidar_.inverse();

    RCLCPP_INFO(
      get_logger(),
      "Fusion ready: 3-way sync + instance-id mask | class_map=%zu | max_range=%.1f",
      sem_map.size(), max_lidar_range_);
  }

private:
  std::shared_ptr<AdaptiveDBSCAN> dbscan_;
  std::shared_ptr<SemanticMatcher> matcher_;
  std::shared_ptr<GridMapPublisher> grid_pub_;

  message_filters::Subscriber<sensor_msgs::msg::LaserScan> scan_sub_;
  message_filters::Subscriber<sensor_msgs::msg::Image> seg_mask_sub_;
  message_filters::Subscriber<semantic_obstacle_msgs::msg::YoloInstanceArray> yolo_sub_;
  std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;

  Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_publisher_;
  Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  Publisher<semantic_obstacle_msgs::msg::SemanticObstacleArray>::SharedPtr semantic_obs_pub_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  Eigen::Affine3d cam2lidar_;
  Eigen::Affine3d lidar2cam_;

  double fx_{0}, fy_{0}, cx_{0}, cy_{0};
  cv::Mat cam_intrinsic_, dist_coeffs_;
  double max_lidar_range_{8.0};
  double min_obstacle_range_{0.9};
  double sync_slop_sec_{3.0};
  double remote_fake_depth_{5.0};
  int wall_min_points_{15};
  double wall_min_extent_{0.80};

  bool projectLidarToImage(const Eigen::Vector3d & p_lidar, int & ui, int & vi) const
  {
    const Eigen::Vector3d p_cam = lidar2cam_ * p_lidar;
    if (p_cam(2) < 0.05) {
      return false;
    }
    std::vector<cv::Point3d> obj{cv::Point3d(p_cam(0), p_cam(1), p_cam(2))};
    std::vector<cv::Point2d> img;
    cv::projectPoints(
      obj, cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0),
      cam_intrinsic_, dist_coeffs_, img);
    ui = static_cast<int>(std::lround(img[0].x));
    vi = static_cast<int>(std::lround(img[0].y));
    return true;
  }

  void sync_callback(
    const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan_msg,
    const sensor_msgs::msg::Image::ConstSharedPtr & mask_msg,
    const semantic_obstacle_msgs::msg::YoloInstanceArray::ConstSharedPtr & yolo_msg)
  {
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    const float range_cap = static_cast<float>(
      std::min(max_lidar_range_, static_cast<double>(scan_msg->range_max)));
    for (size_t i = 0; i < scan_msg->ranges.size(); ++i) {
      const float r = scan_msg->ranges[i];
      if (!std::isfinite(r) || r < scan_msg->range_min || r < min_obstacle_range_ || r > range_cap) {
        continue;
      }
      const double ang = scan_msg->angle_min + static_cast<double>(i) * scan_msg->angle_increment;
      pcl::PointXYZ pt;
      pt.x = r * std::cos(ang);
      pt.y = r * std::sin(ang);
      pt.z = 0.0f;
      cloud->push_back(pt);
    }

    cv::Mat id_mask;
    try {
      auto cv_ptr = cv_bridge::toCvShare(mask_msg, "mono8");
      id_mask = cv_ptr->image;
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_WARN(get_logger(), "mask convert failed (need mono8 instance-id): %s", e.what());
      return;
    }
    if (id_mask.empty() || id_mask.type() != CV_8UC1) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "seg_mask is not mono8");
      return;
    }

    std::vector<SemanticInstance> current_semantic;
    current_semantic.reserve(yolo_msg->instances.size());
    for (size_t inst_idx = 0; inst_idx < yolo_msg->instances.size(); ++inst_idx) {
      const auto & yi = yolo_msg->instances[inst_idx];
      const uint8_t want_id = static_cast<uint8_t>(inst_idx + 1);

      std::vector<Eigen::Vector3d> pts_in_mask;
      pts_in_mask.reserve(64);
      for (const auto & pt : cloud->points) {
        Eigen::Vector3d p_lidar(pt.x, pt.y, pt.z);
        int ui = 0, vi = 0;
        if (!projectLidarToImage(p_lidar, ui, vi)) {
          continue;
        }
        if (ui < 0 || vi < 0 || ui >= id_mask.cols || vi >= id_mask.rows) {
          continue;
        }
        if (id_mask.at<uint8_t>(vi, ui) == want_id) {
          pts_in_mask.push_back(p_lidar);
        }
      }

      SemanticInstance si;
      si.class_id = yi.class_id;
      const auto & type_map = matcher_->GetTypeMap();
      if (type_map.count(yi.class_id)) {
        si.semantic_type = type_map.at(yi.class_id);
      } else {
        si.semantic_type = 1;  // unmapped COCO → quasi-static default
      }

      if (!pts_in_mask.empty()) {
        Eigen::Vector2d sum(0, 0);
        for (const auto & p : pts_in_mask) {
          sum += Eigen::Vector2d(p(0), p(1));
        }
        sum /= static_cast<double>(pts_in_mask.size());
        si.center_lidar = sum;
        si.is_remote = false;
      } else {
        // No lidar on this instance mask: far / FOV-only semantic
        const double depth = remote_fake_depth_;
        Eigen::Vector3d cam_pt;
        cam_pt[0] = (yi.cx - cx_) / fx_ * depth;
        cam_pt[1] = (yi.cy - cy_) / fy_ * depth;
        cam_pt[2] = depth;
        const Eigen::Vector3d lidar_pt = cam2lidar_ * cam_pt;
        si.center_lidar << lidar_pt(0), lidar_pt(1);
        si.is_remote = true;
      }
      current_semantic.push_back(si);
    }

    dbscan_->setInputCloud(cloud);
    const auto cluster_idx_list = dbscan_->cluster();
    std::vector<LidarCluster> lidar_clusters;
    lidar_clusters.reserve(cluster_idx_list.size());
    for (const auto & cid : cluster_idx_list) {
      LidarCluster lc;
      lc.cloud.reset(new pcl::PointCloud<pcl::PointXYZ>);
      double sx = 0, sy = 0;
      for (int pid : cid) {
        if (pid < 0 || pid >= static_cast<int>(cloud->points.size())) {
          continue;
        }
        lc.cloud->push_back(cloud->points[pid]);
        sx += cloud->points[pid].x;
        sy += cloud->points[pid].y;
      }
      lc.point_num = static_cast<int>(lc.cloud->size());
      if (lc.point_num == 0) {
        continue;
      }
      lc.center << sx / lc.point_num, sy / lc.point_num;
      lidar_clusters.push_back(std::move(lc));
    }

    auto fused_obs = matcher_->match(lidar_clusters, current_semantic);

    auto grid_msg = grid_pub_->generateGrid(fused_obs);
    grid_msg.header = scan_msg->header;
    grid_msg.header.frame_id = "laser_link";
    grid_publisher_->publish(grid_msg);

    visualization_msgs::msg::MarkerArray marr;
    int mid = 0;
    for (const auto & obs : fused_obs) {
      visualization_msgs::msg::Marker m;
      m.header = scan_msg->header;
      m.header.frame_id = "laser_link";
      m.id = mid++;
      m.type = visualization_msgs::msg::Marker::SPHERE;
      m.action = visualization_msgs::msg::Marker::ADD;
      m.pose.position.x = obs.center(0);
      m.pose.position.y = obs.center(1);
      m.pose.position.z = 0.0;
      m.scale.x = 0.2;
      m.scale.y = 0.2;
      m.scale.z = 0.2;
      m.color.a = 0.85f;
      if (obs.match_state == 0) {
        m.color.g = 1.0f;  // matched
      } else if (obs.match_state == 1) {
        m.color.r = m.color.g = m.color.b = 0.55f;  // lidar-only
      } else {
        m.color.r = 1.0f;
        m.color.g = 1.0f;  // far semantic
      }
      marr.markers.push_back(m);
    }
    marker_pub_->publish(marr);

    semantic_obstacle_msgs::msg::SemanticObstacleArray obs_array_msg;
    obs_array_msg.header = scan_msg->header;
    obs_array_msg.header.frame_id = "map";

    geometry_msgs::msg::TransformStamped tf_stamped;
    bool get_tf_ok = true;
    try {
      tf_stamped = tf_buffer_.lookupTransform(
        "map", "laser_link", scan_msg->header.stamp, rclcpp::Duration::from_seconds(0.2));
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "TF map<-laser_link: %s", ex.what());
      get_tf_ok = false;
    }

    if (get_tf_ok) {
      for (const auto & obs : fused_obs) {
        semantic_obstacle_msgs::msg::SemanticObstacle single_obs;
        geometry_msgs::msg::PointStamped pt_in, pt_out;
        pt_in.header = scan_msg->header;
        pt_in.header.frame_id = "laser_link";
        pt_in.point.x = obs.center(0);
        pt_in.point.y = obs.center(1);
        pt_in.point.z = 0.0;
        tf2::doTransform(pt_in, pt_out, tf_stamped);
        // Debug-friendly: ignore near-body detections (stand next to robot)
        const double range_laser = std::hypot(obs.center(0), obs.center(1));
        if (range_laser < min_obstacle_range_) {
          continue;
        }

        single_obs.position = pt_out.point;
        single_obs.type = obs.type;
        single_obs.radius = obs.radius;

        auto points_src = obs.points;
        if (points_src.empty()) {
          points_src.push_back(obs.center);
        }
        single_obs.points.reserve(points_src.size());
        for (const auto & lp : points_src) {
          pt_in.point.x = lp(0);
          pt_in.point.y = lp(1);
          pt_in.point.z = 0.0;
          tf2::doTransform(pt_in, pt_out, tf_stamped);
          single_obs.points.push_back(pt_out.point);
        }
        obs_array_msg.obstacles.push_back(single_obs);
      }
    }
    semantic_obs_pub_->publish(obs_array_msg);

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "fused: lidar_clusters=%zu yolo=%zu out=%zu",
      lidar_clusters.size(), current_semantic.size(), fused_obs.size());
  }
};

int main(int argc, char ** argv)
{
  init(argc, argv);
  spin(std::make_shared<FusionNode>());
  shutdown();
  return 0;
}
