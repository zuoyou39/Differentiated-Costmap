#include "obstacle_fusion/semantic_match.hpp"
#include <algorithm>
#include <cmath>
#include <unordered_set>

namespace
{
std::vector<Eigen::Vector2d> downsamplePoints(
  const pcl::PointCloud<pcl::PointXYZ>::Ptr & cloud, double voxel = 0.03)
{
  std::vector<Eigen::Vector2d> out;
  if (!cloud || cloud->empty()) {
    return out;
  }
  std::unordered_set<long long> seen;
  seen.reserve(cloud->size() * 2);
  const double inv = 1.0 / std::max(1e-6, voxel);
  for (const auto & p : cloud->points) {
    const long long ix = static_cast<long long>(std::llround(p.x * inv));
    const long long iy = static_cast<long long>(std::llround(p.y * inv));
    const long long key = ix * 73856093LL ^ iy * 19349663LL;
    if (seen.insert(key).second) {
      out.emplace_back(p.x, p.y);
    }
  }
  return out;
}

std::vector<Eigen::Vector2d> densifyByAngle(
  std::vector<Eigen::Vector2d> pts, double step = 0.04)
{
  if (pts.size() < 2) {
    return pts;
  }
  std::sort(pts.begin(), pts.end(), [](const Eigen::Vector2d & a, const Eigen::Vector2d & b) {
      return std::atan2(a.y(), a.x()) < std::atan2(b.y(), b.x());
    });

  std::vector<Eigen::Vector2d> dense;
  dense.reserve(pts.size() * 2);
  auto append_segment = [&](const Eigen::Vector2d & a, const Eigen::Vector2d & b) {
      dense.push_back(a);
      const double dist = (b - a).norm();
      if (dist < 1e-6) {
        return;
      }
      const int n = static_cast<int>(std::floor(dist / step));
      for (int i = 1; i <= n; ++i) {
        const double t = static_cast<double>(i) * step / dist;
        if (t >= 1.0) {
          break;
        }
        dense.push_back(a + t * (b - a));
      }
    };

  for (size_t i = 0; i + 1 < pts.size(); ++i) {
    if ((pts[i + 1] - pts[i]).norm() < 0.45) {
      append_segment(pts[i], pts[i + 1]);
    } else {
      dense.push_back(pts[i]);
    }
  }
  dense.push_back(pts.back());
  return dense;
}

double estimateRadius(const Eigen::Vector2d & center, const std::vector<Eigen::Vector2d> & pts)
{
  double r = 0.05;
  for (const auto & p : pts) {
    r = std::max(r, (p - center).norm());
  }
  return r;
}

void fillFromCluster(FusedObstacle & obs, const LidarCluster & lc)
{
  obs.center = lc.center;
  obs.points = densifyByAngle(downsamplePoints(lc.cloud, 0.03), 0.04);
  if (obs.points.empty()) {
    obs.points.push_back(lc.center);
  }
  obs.radius = estimateRadius(obs.center, obs.points);
}

// Long contiguous lidar arcs (walls/columns) → permanent static when YOLO-unmatched
bool looksLikeStaticStructure(
  const LidarCluster & lc, int min_points, double min_extent)
{
  if (lc.point_num < min_points || !lc.cloud || lc.cloud->size() < 2) {
    return false;
  }
  double minx = lc.cloud->points[0].x, maxx = minx;
  double miny = lc.cloud->points[0].y, maxy = miny;
  for (const auto & p : lc.cloud->points) {
    minx = std::min(minx, static_cast<double>(p.x));
    maxx = std::max(maxx, static_cast<double>(p.x));
    miny = std::min(miny, static_cast<double>(p.y));
    maxy = std::max(maxy, static_cast<double>(p.y));
  }
  const double extent = std::hypot(maxx - minx, maxy - miny);
  const double span = std::max(maxx - minx, maxy - miny);
  return extent >= min_extent || span >= min_extent;
}
}  // namespace

SemanticMatcher::SemanticMatcher(
  double thresh_d,
  const std::map<int, int> & type_map,
  int wall_min_points,
  double wall_min_extent)
: thresh_d_(thresh_d),
  type_map_(type_map),
  wall_min_points_(wall_min_points),
  wall_min_extent_(wall_min_extent) {}

std::vector<FusedObstacle> SemanticMatcher::match(
  const std::vector<LidarCluster> & lidar_clusters,
  const std::vector<SemanticInstance> & sem_insts)
{
  std::vector<FusedObstacle> fused;
  std::vector<bool> lidar_matched(lidar_clusters.size(), false);
  std::vector<bool> sem_matched(sem_insts.size(), false);

  // Prefer non-remote semantics first for geometric matching
  std::vector<size_t> sem_order;
  sem_order.reserve(sem_insts.size());
  for (size_t j = 0; j < sem_insts.size(); ++j) {
    if (!sem_insts[j].is_remote) {
      sem_order.push_back(j);
    }
  }
  for (size_t j = 0; j < sem_insts.size(); ++j) {
    if (sem_insts[j].is_remote) {
      sem_order.push_back(j);
    }
  }

  for (size_t i = 0; i < lidar_clusters.size(); ++i) {
    const auto & lc = lidar_clusters[i];
    double min_dist = 1e9;
    int best_j = -1;
    for (size_t jj = 0; jj < sem_order.size(); ++jj) {
      const size_t j = sem_order[jj];
      if (sem_matched[j] || sem_insts[j].is_remote) {
        continue;  // remote has no real lidar footprint for geometric match
      }
      const double dist = (lc.center - sem_insts[j].center_lidar).norm();
      if (dist < min_dist) {
        min_dist = dist;
        best_j = static_cast<int>(j);
      }
    }
    if (best_j != -1 && min_dist < thresh_d_) {
      FusedObstacle obs;
      fillFromCluster(obs, lc);
      obs.type = sem_insts[best_j].semantic_type;
      obs.match_state = 0;
      obs.class_id = sem_insts[best_j].class_id;
      fused.push_back(std::move(obs));
      lidar_matched[i] = true;
      sem_matched[best_j] = true;
    }
  }

  for (size_t i = 0; i < lidar_clusters.size(); ++i) {
    if (lidar_matched[i]) {
      continue;
    }
    FusedObstacle obs;
    fillFromCluster(obs, lidar_clusters[i]);
    if (looksLikeStaticStructure(lidar_clusters[i], wall_min_points_, wall_min_extent_)) {
      obs.type = 0;  // wall/column-like → permanent static
    } else {
      obs.type = 3;  // unknown
    }
    obs.match_state = 1;
    obs.class_id = -1;
    fused.push_back(std::move(obs));
  }

  for (size_t j = 0; j < sem_insts.size(); ++j) {
    if (sem_matched[j]) {
      continue;
    }
    FusedObstacle obs;
    obs.center = sem_insts[j].center_lidar;
    obs.points.push_back(sem_insts[j].center_lidar);
    obs.radius = 0.20;
    obs.type = 4;  // far / lidar-unreachable semantic
    obs.match_state = 2;
    obs.class_id = sem_insts[j].class_id;
    // keep YOLO class semantics for far objects too
    if (sem_insts[j].semantic_type >= 0 && sem_insts[j].semantic_type <= 2) {
      // still mark as far (type 4) for inflation policy; class stored in class_id
    }
    fused.push_back(std::move(obs));
  }
  return fused;
}
