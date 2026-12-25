#ifndef GREENHOUSE_EXPLORATION__FRONTIER_DETECTOR_HPP_
#define GREENHOUSE_EXPLORATION__FRONTIER_DETECTOR_HPP_

#include <vector>

#include "greenhouse_exploration/types.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"

namespace greenhouse_exploration
{

/// Finds frontiers: free cells of the map that touch unknown space.
class FrontierDetector
{
public:
  /// Groups neighbouring frontier cells and drops groups shorter than min_frontier_size_m.
  std::vector<FrontierCluster> detectFrontiers(
    const nav_msgs::msg::OccupancyGrid & map,
    double min_frontier_size_m) const;

private:
  bool isInside(const nav_msgs::msg::OccupancyGrid & map, int x, int y) const;
  int indexOf(const nav_msgs::msg::OccupancyGrid & map, int x, int y) const;
  bool isFree(const nav_msgs::msg::OccupancyGrid & map, int x, int y) const;
  bool isFrontierCell(const nav_msgs::msg::OccupancyGrid & map, int x, int y) const;
  void fillClusterGeometry(const nav_msgs::msg::OccupancyGrid & map, FrontierCluster & cluster)
  const;
};

}  // namespace greenhouse_exploration

#endif  // GREENHOUSE_EXPLORATION__FRONTIER_DETECTOR_HPP_
