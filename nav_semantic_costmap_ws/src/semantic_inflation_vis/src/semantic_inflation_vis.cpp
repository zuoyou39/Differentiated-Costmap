
#include <rclcpp/rclcpp.hpp>
#include <semantic_obstacle_msgs/msg/semantic_obstacle_array.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <vector>

using namespace rclcpp;

/**
 * Shape-aware two-layer inflation visualization.
 * OccupancyGrids stay for debugging; colored CUBE_LIST markers give true red/blue in RViz.
 */
class SemanticInflationVis : public Node
{
public:
  SemanticInflationVis() : Node("semantic_inflation_vis")
  {
    resolution_ = 0.05;
    width_ = 400;
    height_ = 400;
    origin_x_ = -10.0;
    origin_y_ = -10.0;

    const auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    pub_red_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/semantic_red_zone", rclcpp::QoS(rclcpp::KeepLast(5)).reliable().durability_volatile());
    pub_blue_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/semantic_blue_zone", rclcpp::QoS(rclcpp::KeepLast(5)).reliable().durability_volatile());
    pub_markers_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/semantic_inflation_markers", rclcpp::QoS(1));

    sub_ = create_subscription<semantic_obstacle_msgs::msg::SemanticObstacleArray>(
      "/semantic_obstacles", rclcpp::QoS(10).reliable(),
      std::bind(&SemanticInflationVis::cbObstacles, this, std::placeholders::_1));

    // Prefer latched /map; also accept volatile in case map_server QoS differs
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/map", map_qos,
      std::bind(&SemanticInflationVis::cbMap, this, std::placeholders::_1));
    map_sub_vol_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/map", rclcpp::QoS(1).reliable(),
      std::bind(&SemanticInflationVis::cbMap, this, std::placeholders::_1));

    timer_ = create_wall_timer(
      std::chrono::milliseconds(500),
      std::bind(&SemanticInflationVis::onTimer, this));

    publishEmpty("map");
    RCLCPP_INFO(get_logger(),
      "semantic_inflation_vis ready (colored markers on /semantic_inflation_markers)");
  }

private:
  double resolution_;
  int width_, height_;
  double origin_x_, origin_y_;
  bool have_map_geom_{false};

  std::mutex mutex_;
  semantic_obstacle_msgs::msg::SemanticObstacleArray::SharedPtr last_obs_;
  nav_msgs::msg::OccupancyGrid last_red_, last_blue_;
  visualization_msgs::msg::MarkerArray last_markers_;
  bool have_last_{false};

  Subscription<semantic_obstacle_msgs::msg::SemanticObstacleArray>::SharedPtr sub_;
  Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_vol_;
  Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_red_, pub_blue_;
  Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_markers_;
  TimerBase::SharedPtr timer_;

  void radiiForType(int type, double & r_red, double & r_blue) const
  {
    // static: red-only 0.20; semi/unknown: 0.25/0.50; dynamic: 0.25/0.90
    if (type == 0) {          // static
      r_red = 0.20; r_blue = 0.0;
    } else if (type == 1) {   // semi
      r_red = 0.25; r_blue = 0.50;
    } else if (type == 2) {   // dynamic
      r_red = 0.25; r_blue = 0.90;
    } else if (type == 3) {   // unknown
      r_red = 0.25; r_blue = 0.50;
    } else if (type == 4) {   // far
      r_red = 0.25; r_blue = 0.50;
    } else {
      r_red = 0.25; r_blue = 0.50;
    }
  }

  void cbMap(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    if (!msg || msg->info.width == 0 || msg->info.height == 0) {
      return;
    }
    const unsigned int max_side = 1200;
    if (msg->info.width > max_side || msg->info.height > max_side) {
      return;
    }
    resolution_ = msg->info.resolution;
    width_ = static_cast<int>(msg->info.width);
    height_ = static_cast<int>(msg->info.height);
    origin_x_ = msg->info.origin.position.x;
    origin_y_ = msg->info.origin.position.y;
    have_map_geom_ = true;
  }

  void publishEmpty(const std::string & frame)
  {
    nav_msgs::msg::OccupancyGrid g;
    g.header.stamp = now();
    g.header.frame_id = frame;
    g.info.resolution = resolution_;
    g.info.width = width_;
    g.info.height = height_;
    g.info.origin.position.x = origin_x_;
    g.info.origin.position.y = origin_y_;
    g.info.origin.orientation.w = 1.0;
    g.data.assign(static_cast<size_t>(width_ * height_), 0);
    pub_red_->publish(g);
    pub_blue_->publish(g);
    std::lock_guard<std::mutex> lock(mutex_);
    last_red_ = g;
    last_blue_ = g;
    have_last_ = true;
  }

  void paintDistanceBand(
    nav_msgs::msg::OccupancyGrid & red_grid,
    nav_msgs::msg::OccupancyGrid & blue_grid,
    const std::vector<geometry_msgs::msg::Point> & pts,
    double r_red, double r_blue)
  {
    if (pts.empty()) {
      return;
    }

    // Single-layer (static/unknown): r_blue==0 → paint red only out to r_red.
    // Dual-layer (semi/dynamic): red core to r_red, blue ring r_red..r_blue.
    const bool paint_blue = (r_blue > r_red + 1e-6);
    const double r_outer = paint_blue ? r_blue : std::max(r_red, 0.0);
    if (r_outer <= 1e-9) {
      return;
    }

    double minx = pts[0].x, maxx = pts[0].x, miny = pts[0].y, maxy = pts[0].y;
    for (const auto & p : pts) {
      minx = std::min(minx, p.x); maxx = std::max(maxx, p.x);
      miny = std::min(miny, p.y); maxy = std::max(maxy, p.y);
    }
    minx -= r_outer; maxx += r_outer;
    miny -= r_outer; maxy += r_outer;

    const int i0 = std::max(0, static_cast<int>(std::floor((minx - origin_x_) / resolution_)));
    const int i1 = std::min(width_ - 1, static_cast<int>(std::floor((maxx - origin_x_) / resolution_)));
    const int j0 = std::max(0, static_cast<int>(std::floor((miny - origin_y_) / resolution_)));
    const int j1 = std::min(height_ - 1, static_cast<int>(std::floor((maxy - origin_y_) / resolution_)));
    if (i1 < i0 || j1 < j0) {
      return;
    }

    const double r_outer2 = r_outer * r_outer;
    for (int j = j0; j <= j1; ++j) {
      for (int i = i0; i <= i1; ++i) {
        const double wx = origin_x_ + (i + 0.5) * resolution_;
        const double wy = origin_y_ + (j + 0.5) * resolution_;
        double d2min = std::numeric_limits<double>::max();
        for (const auto & p : pts) {
          const double dx = wx - p.x;
          const double dy = wy - p.y;
          d2min = std::min(d2min, dx * dx + dy * dy);
        }
        if (d2min > r_outer2) {
          continue;
        }
        const double d = std::sqrt(d2min);
        const int idx = j * width_ + i;
        if (d <= r_red) {
          red_grid.data[idx] = 100;
        } else if (paint_blue && d <= r_blue) {
          blue_grid.data[idx] = static_cast<int8_t>(std::max<int>(blue_grid.data[idx], 50));
        }
      }
    }
  }

  visualization_msgs::msg::Marker makeCubeList(
    const std_msgs::msg::Header & header,
    const std::string & ns,
    int id,
    float r, float g, float b, float a,
    double z,
    const nav_msgs::msg::OccupancyGrid & grid,
    int8_t min_val,
    bool exclude_if_red,
    const nav_msgs::msg::OccupancyGrid * red_grid) const
  {
    visualization_msgs::msg::Marker m;
    m.header = header;
    m.ns = ns;
    m.id = id;
    m.type = visualization_msgs::msg::Marker::CUBE_LIST;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.orientation.w = 1.0;
    m.scale.x = resolution_ * 0.95;
    m.scale.y = resolution_ * 0.95;
    m.scale.z = 0.03;
    m.color.r = r; m.color.g = g; m.color.b = b; m.color.a = a;
    m.lifetime = rclcpp::Duration::from_seconds(0.8);

    const int w = static_cast<int>(grid.info.width);
    const int h = static_cast<int>(grid.info.height);
    for (int j = 0; j < h; ++j) {
      for (int i = 0; i < w; ++i) {
        const int idx = j * w + i;
        if (grid.data[idx] < min_val) {
          continue;
        }
        if (exclude_if_red && red_grid && red_grid->data[idx] >= 100) {
          continue;  // keep outer blue ring only outside red core
        }
        geometry_msgs::msg::Point p;
        p.x = grid.info.origin.position.x + (i + 0.5) * grid.info.resolution;
        p.y = grid.info.origin.position.y + (j + 0.5) * grid.info.resolution;
        p.z = z;
        m.points.push_back(p);
      }
    }
    // RViz rejects empty CUBE_LIST; add a dummy invisible point far away if needed
    if (m.points.empty()) {
      geometry_msgs::msg::Point p;
      p.x = p.y = p.z = 0.0;
      m.points.push_back(p);
      m.color.a = 0.0f;
    }
    return m;
  }

  void render(const semantic_obstacle_msgs::msg::SemanticObstacleArray & msg)
  {
    if (!have_map_geom_ && !msg.obstacles.empty()) {
      double minx = 1e9, maxx = -1e9, miny = 1e9, maxy = -1e9;
      bool any = false;
      for (const auto & obs : msg.obstacles) {
        auto pts = obs.points;
        if (pts.empty()) {
          pts.push_back(obs.position);
        }
        for (const auto & p : pts) {
          any = true;
          minx = std::min(minx, p.x); maxx = std::max(maxx, p.x);
          miny = std::min(miny, p.y); maxy = std::max(maxy, p.y);
        }
      }
      if (any) {
        const double pad = 2.0;
        origin_x_ = minx - pad;
        origin_y_ = miny - pad;
        width_ = std::max(50, static_cast<int>(std::ceil((maxx - minx + 2 * pad) / resolution_)));
        height_ = std::max(50, static_cast<int>(std::ceil((maxy - miny + 2 * pad) / resolution_)));
        width_ = std::min(width_, 1200);
        height_ = std::min(height_, 1200);
      }
    }

    nav_msgs::msg::OccupancyGrid red_grid, blue_grid;
    red_grid.header.stamp = now();
    red_grid.header.frame_id = "map";
    blue_grid.header = red_grid.header;
    red_grid.info.resolution = resolution_;
    red_grid.info.width = width_;
    red_grid.info.height = height_;
    red_grid.info.origin.position.x = origin_x_;
    red_grid.info.origin.position.y = origin_y_;
    red_grid.info.origin.orientation.w = 1.0;
    blue_grid.info = red_grid.info;
    red_grid.data.assign(static_cast<size_t>(width_ * height_), 0);
    blue_grid.data.assign(static_cast<size_t>(width_ * height_), 0);

    visualization_msgs::msg::MarkerArray markers;
    visualization_msgs::msg::Marker clear;
    clear.header = red_grid.header;
    clear.ns = "semantic_inflation";
    clear.id = 0;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    markers.markers.push_back(clear);

    visualization_msgs::msg::Marker fp;
    fp.header = red_grid.header;
    fp.ns = "semantic_footprint";
    fp.id = 1;
    fp.type = visualization_msgs::msg::Marker::POINTS;
    fp.action = visualization_msgs::msg::Marker::ADD;
    fp.scale.x = 0.04;
    fp.scale.y = 0.04;
    fp.color.r = 0.0f; fp.color.g = 1.0f; fp.color.b = 1.0f; fp.color.a = 1.0f;
    fp.lifetime = rclcpp::Duration::from_seconds(0.8);

    int mid = 10;
    size_t total_pts = 0;
    for (const auto & obs : msg.obstacles) {
      double r_red = 0.25, r_blue = 0.50;
      radiiForType(obs.type, r_red, r_blue);
      std::vector<geometry_msgs::msg::Point> pts = obs.points;
      if (pts.empty()) {
        pts.push_back(obs.position);
      }
      total_pts += pts.size();
      for (const auto & p : pts) {
        fp.points.push_back(p);
      }
      paintDistanceBand(red_grid, blue_grid, pts, r_red, r_blue);

      visualization_msgs::msg::Marker m;
      m.header = red_grid.header;
      m.ns = "semantic_center";
      m.id = mid++;
      m.type = visualization_msgs::msg::Marker::SPHERE;
      m.action = visualization_msgs::msg::Marker::ADD;
      m.pose.position = obs.position;
      m.pose.orientation.w = 1.0;
      m.scale.x = m.scale.y = m.scale.z = 0.08;
      m.color.a = 0.9f;
      if (obs.type == 2) {
        m.color.g = 1.0f;
      } else if (obs.type == 4) {
        m.color.r = 1.0f; m.color.g = 1.0f;
      } else if (obs.type == 3) {
        m.color.r = m.color.g = m.color.b = 0.55f;
      } else {
        m.color.r = 0.2f; m.color.g = 0.4f; m.color.b = 1.0f;
      }
      m.lifetime = rclcpp::Duration::from_seconds(0.8);
      markers.markers.push_back(m);
    }

    markers.markers.push_back(fp);
    // True RGB layers for RViz (Map display cannot show red/blue)
    // Outer band: grey (matches paper/demo look); inner: red
    markers.markers.push_back(
      makeCubeList(red_grid.header, "semantic_blue_cubes", 2,
        0.15f, 0.45f, 1.0f, 0.40f, 0.01, blue_grid, 50, true, &red_grid));
    markers.markers.push_back(
      makeCubeList(red_grid.header, "semantic_red_cubes", 3,
        1.0f, 0.12f, 0.12f, 0.55f, 0.02, red_grid, 100, false, nullptr));

    pub_red_->publish(red_grid);
    pub_blue_->publish(blue_grid);
    pub_markers_->publish(markers);

    {
      std::lock_guard<std::mutex> lock(mutex_);
      last_red_ = red_grid;
      last_blue_ = blue_grid;
      last_markers_ = markers;
      have_last_ = true;
    }

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "colored inflate: obs=%zu pts=%zu", msg.obstacles.size(), total_pts);
  }

  void cbObstacles(const semantic_obstacle_msgs::msg::SemanticObstacleArray::SharedPtr msg)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      last_obs_ = msg;
    }
    render(*msg);
  }

  void onTimer()
  {
    semantic_obstacle_msgs::msg::SemanticObstacleArray::SharedPtr obs;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      obs = last_obs_;
      if (!obs && have_last_) {
        last_red_.header.stamp = now();
        last_blue_.header.stamp = now();
        pub_red_->publish(last_red_);
        pub_blue_->publish(last_blue_);
        pub_markers_->publish(last_markers_);
        return;
      }
    }
    if (obs) {
      render(*obs);
    }
  }
};

int main(int argc, char ** argv)
{
  init(argc, argv);
  spin(std::make_shared<SemanticInflationVis>());
  shutdown();
  return 0;
}
