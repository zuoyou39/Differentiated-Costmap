#include "semantic_costmap_plugin/semantic_obstacle_layer.hpp"
#include <pluginlib/class_list_macros.hpp>
#include <cmath>


// PLUGINLIB_EXPORT_CLASS：pluginlib 核心宏，把这个类注册成 Nav2 能动态加载的插件  
//  第一个参数：你的类  第二个参数：基类 nav2_costmap_2d::Layer（Nav2 代价地图层基类）   Nav2 启动 costmap 时，会根据 `package.xml` + 插件描述文件找到这个类，实例化
PLUGINLIB_EXPORT_CLASS(semantic_costmap_plugin::SemanticObstacleLayer, nav2_costmap_2d::Layer)

namespace semantic_costmap_plugin		//简单空构造析构，Nav2 Layer 插件标准写法
{
SemanticObstacleLayer::SemanticObstacleLayer()
{
}

SemanticObstacleLayer::~SemanticObstacleLayer()
{
}


//onInitialize () 【插件初始化入口，最重要】  Nav2 在加载这个 layer 的时候，自动调用 `onInitialize()`，相当于这个层的初始化函数。
void SemanticObstacleLayer::onInitialize()
{
  auto node = node_.lock();		//`node_`：Layer 基类自带的弱指针，指向 Nav2 的节点；`lock()` 转 shared_ptr
  if (!node)
  {
    RCLCPP_ERROR(logger_, "SemanticObstacleLayer: node is expired!");
    current_ = false;
    return;
  }
  
  //声明参数、读取参数，参数写在 costmap.yaml 里        不同类型障碍物**独立膨胀半径**
  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("inflate_static", rclcpp::ParameterValue(0.40));
  declareParameter("inflate_semi_static", rclcpp::ParameterValue(0.25));
  declareParameter("inflate_dynamic", rclcpp::ParameterValue(0.15));
  declareParameter("inflate_unknown", rclcpp::ParameterValue(0.30));
  declareParameter("inflate_far_semantic", rclcpp::ParameterValue(0.20));

  node->get_parameter(name_ + "." + "enabled", enabled_);
  node->get_parameter(name_ + "." + "inflate_static", inflate_static_);
  node->get_parameter(name_ + "." + "inflate_semi_static", inflate_semi_static_);
  node->get_parameter(name_ + "." + "inflate_dynamic", inflate_dynamic_);
  node->get_parameter(name_ + "." + "inflate_unknown", inflate_unknown_);
  node->get_parameter(name_ + "." + "inflate_far_semantic", inflate_far_semantic_);

  //订阅话题 `/semantic_obstacles`，消息类型是自定义消息 `SemanticObstacleArray`（障碍物数组）
  sub_ = node->create_subscription<semantic_obstacle_msgs::msg::SemanticObstacleArray>(   
    "/semantic_obstacles",
    rclcpp::QoS(10),
    std::bind(&SemanticObstacleLayer::obstacleCallback, this, std::placeholders::_1));
  current_ = true;
}

//缺点：**没有时间戳校验、没有超时过期逻辑**。如果上游语义检测节点停了，障碍物会永久留在地图上，不会自动消失
void SemanticObstacleLayer::obstacleCallback(const semantic_obstacle_msgs::msg::SemanticObstacleArray::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  obstacle_list_.clear();
  obstacle_list_.assign(msg->obstacles.begin(), msg->obstacles.end());
}


//updateBounds 【更新地图边界】
void SemanticObstacleLayer::updateBounds(double, double, double, double* min_x, double* min_y, double* max_x, double* max_y)
{
  if (!enabled_) return;
  std::lock_guard<std::mutex> lock(data_mutex_);
  for(auto &obs : obstacle_list_)
  {
    double r = 0.0;
    switch(obs.type)
    {
      case 0: r = inflate_static_; break;
      case 1: r = inflate_semi_static_; break;
      case 2: r = inflate_dynamic_; break;
      case 3: r = inflate_unknown_; break;
      case 4: r = inflate_far_semantic_; break;
      default: r = 0.2; break;
    }
    double x = obs.position.x;
    double y = obs.position.y;
    *min_x = std::min(*min_x, x - r);
    *min_y = std::min(*min_y, y - r);
    *max_x = std::max(*max_x, x + r);
    *max_y = std::max(*max_y, y + r);
  }
}

//markObstacle 辅助函数：圆形填充障碍物
void SemanticObstacleLayer::markObstacle(nav2_costmap_2d::Costmap2D & master_grid, double ox, double oy, double inflate_radius)
{
  unsigned int mx, my;
  if(!master_grid.worldToMap(ox, oy, mx, my)) return;
  double resolution = master_grid.getResolution();
  int r_cell = static_cast<int>(std::ceil(inflate_radius / resolution));
  for(int i = -r_cell; i <= r_cell; i++)
  {
    for(int j = -r_cell; j <= r_cell; j++)
    {
      unsigned int cx = mx + i;
      unsigned int cy = my + j;
      if(cx >= master_grid.getSizeInCellsX() || cy >= master_grid.getSizeInCellsY()) continue;
      double dist = std::hypot(i*resolution, j*resolution);
      if(dist <= inflate_radius)
      {
        master_grid.setCost(cx, cy, 254);
      }
    }
  }
}

//updateCosts 【写入代价，核心绘制函数】
void SemanticObstacleLayer::updateCosts(nav2_costmap_2d::Costmap2D& master_grid, int min_i, int min_j, int max_i, int max_j)
{
  (void)min_i;
  (void)min_j;
  (void)max_i;
  (void)max_j;

  if (!enabled_) return;
  std::lock_guard<std::mutex> lock(data_mutex_);
  for(auto &obs : obstacle_list_)
  {
    double r = 0.0;
    switch(obs.type)
    {
      case 0: r = inflate_static_; break;
      case 1: r = inflate_semi_static_; break;
      case 2: r = inflate_dynamic_; break;
      case 3: r = inflate_unknown_; break;
      case 4: r = inflate_far_semantic_; break;
      default: r = 0.2; break;
    }
    markObstacle(master_grid, obs.position.x, obs.position.y, r);
  }
}

void SemanticObstacleLayer::reset()
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  obstacle_list_.clear();
}

// 新增：实现纯虚函数 isClearable  Nav2 Layer 的纯虚函数：是否允许局部清除本层代价。返回 false：**本层标记的障碍物不能被其他层 / 清除逻辑擦除**。
bool SemanticObstacleLayer::isClearable()
{
  return false;
}

} // namespace semantic_costmap_plugin

