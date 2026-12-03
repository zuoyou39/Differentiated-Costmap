#include "obstacle_fusion/adaptive_dbscan.hpp"
#include <cmath>

AdaptiveDBSCAN::AdaptiveDBSCAN(double k, int min_pts)
: k_(k), min_pts_(min_pts)
{}

void AdaptiveDBSCAN::setInputCloud(const pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud)
{
  points_.clear();
  // 循环改成size_t，消除符号警告
  for(size_t i = 0; i < cloud->size(); ++i)
  {
    auto &p = cloud->points[i];
    double d = std::hypot(p.x, p.y);
    points_.push_back({p.x, p.y, d, static_cast<int>(i)});
  }
  visited_.assign(points_.size(), 0);   // 0 = false
  noise_.assign(points_.size(), 0);     // 0 = false
}

std::vector<int> AdaptiveDBSCAN::getNeighbors(int idx)
{
  std::vector<int> res;
  auto &p = points_[idx];
  double eps = k_ * p.dist;
  for(size_t j = 0; j < points_.size(); ++j)
  {
    if(static_cast<int>(j) == idx) continue;
    double dx = p.x - points_[j].x;
    double dy = p.y - points_[j].y;
    if(std::hypot(dx, dy) < eps)
    {
      res.push_back(static_cast<int>(j));
    }
  }
  return res;
}

void AdaptiveDBSCAN::expandCluster(int idx, int /*cluster_id*/, std::vector<int> &cluster)
{
  std::vector<int> seeds = getNeighbors(idx);
  if(seeds.size() < static_cast<size_t>(min_pts_))
  {
    noise_[idx] = 1;
    return;
  }
  cluster.push_back(idx);
  visited_[idx] = 1;

  for(size_t q_idx = 0; q_idx < seeds.size(); ++q_idx)
  {
    int q = seeds[q_idx];
    if(visited_[q] == 0)
    {
      visited_[q] = 1;
      auto nbs_q = getNeighbors(q);
      if(nbs_q.size() >= static_cast<size_t>(min_pts_))
      {
        seeds.insert(seeds.end(), nbs_q.begin(), nbs_q.end());
      }
      cluster.push_back(q);
    }
  }
}

std::vector<std::vector<int>> AdaptiveDBSCAN::cluster()
{
  std::vector<std::vector<int>> clusters;
  int cluster_id = 0;
  for(size_t i = 0; i < points_.size(); ++i)
  {
    if(visited_[i] == 0)
    {
      std::vector<int> c;
      expandCluster(static_cast<int>(i), cluster_id, c);
      if(c.size() >= static_cast<size_t>(min_pts_))
      {
        clusters.push_back(c);
        cluster_id++;
      }
    }
  }
  return clusters;
}

