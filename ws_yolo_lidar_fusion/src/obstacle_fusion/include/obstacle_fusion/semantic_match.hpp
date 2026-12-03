#pragma once
#include "obstacle_fusion/obstacle_cluster.hpp"
#include <vector>
#include <map>

class SemanticMatcher
{
public:
  SemanticMatcher(
    double thresh_d,
    const std::map<int, int> & type_map,
    int wall_min_points = 15,
    double wall_min_extent = 0.80);

  std::vector<FusedObstacle> match(
    const std::vector<LidarCluster> & lidar_clusters,
    const std::vector<SemanticInstance> & sem_insts);

  const std::map<int, int> & GetTypeMap() const {return type_map_;}

private:
  double thresh_d_;
  std::map<int, int> type_map_;
  int wall_min_points_;
  double wall_min_extent_;
};
