#include "greenhouse_exploration/frontier_detector.hpp"

#include <algorithm>
#include <cstdint>
#include <queue>
#include <utility>

namespace greenhouse_exploration
{

bool FrontierDetector::isInside(const nav_msgs::msg::OccupancyGrid & map, int x, int y) const
{
  return x >= 0 && y >= 0 &&
         x < static_cast<int>(map.info.width) &&
         y < static_cast<int>(map.info.height);
}

int FrontierDetector::indexOf(const nav_msgs::msg::OccupancyGrid & map, int x, int y) const
{
  return y * static_cast<int>(map.info.width) + x;
}

bool FrontierDetector::isFree(const nav_msgs::msg::OccupancyGrid & map, int x, int y) const
{
  if (!isInside(map, x, y)) {
    return false;
  }
  const auto value = map.data[indexOf(map, x, y)];
  return value >= 0 && value <= kFreeMax;
}

bool FrontierDetector::isFrontierCell(
  const nav_msgs::msg::OccupancyGrid & map,
  int x,
  int y) const
{
  if (!isFree(map, x, y)) {
    return false;
  }

  for (int dy = -1; dy <= 1; ++dy) {
    for (int dx = -1; dx <= 1; ++dx) {
      if (dx == 0 && dy == 0) {
        continue;
      }
      const int nx = x + dx;
      const int ny = y + dy;
      if (isInside(map, nx, ny) && map.data[indexOf(map, nx, ny)] == kUnknown) {
        return true;
      }
    }
  }
  return false;
}

std::vector<FrontierCluster> FrontierDetector::detectFrontiers(
  const nav_msgs::msg::OccupancyGrid & map,
  double min_frontier_size_m) const
{
  const int width = static_cast<int>(map.info.width);
  const int height = static_cast<int>(map.info.height);
  std::vector<uint8_t> frontier(width * height, 0);
  std::vector<uint8_t> visited(width * height, 0);

  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      frontier[indexOf(map, x, y)] = isFrontierCell(map, x, y) ? 1 : 0;
    }
  }

  std::vector<FrontierCluster> clusters;
  const double min_cells = std::max(1.0, min_frontier_size_m / map.info.resolution);

  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      const int start = indexOf(map, x, y);
      if (!frontier[start] || visited[start]) {
        continue;
      }

      FrontierCluster cluster;
      std::queue<std::pair<int, int>> queue;
      queue.push({x, y});
      visited[start] = 1;

      while (!queue.empty()) {
        const auto cell = queue.front();
        const int cx = cell.first;
        const int cy = cell.second;
        queue.pop();
        cluster.cells.push_back(indexOf(map, cx, cy));

        for (int dy = -1; dy <= 1; ++dy) {
          for (int dx = -1; dx <= 1; ++dx) {
            if (dx == 0 && dy == 0) {
              continue;
            }
            const int nx = cx + dx;
            const int ny = cy + dy;
            if (!isInside(map, nx, ny)) {
              continue;
            }
            const int neighbor = indexOf(map, nx, ny);
            if (frontier[neighbor] && !visited[neighbor]) {
              visited[neighbor] = 1;
              queue.push({nx, ny});
            }
          }
        }
      }

      if (static_cast<double>(cluster.cells.size()) < min_cells) {
        continue;
      }

      fillClusterGeometry(map, cluster);
      clusters.push_back(cluster);
    }
  }

  return clusters;
}

void FrontierDetector::fillClusterGeometry(
  const nav_msgs::msg::OccupancyGrid & map,
  FrontierCluster & cluster) const
{
  double sum_x = 0.0;
  double sum_y = 0.0;
  double unknown_sum_x = 0.0;
  double unknown_sum_y = 0.0;
  int unknown_count = 0;
  const int width = static_cast<int>(map.info.width);

  for (const auto cell : cluster.cells) {
    const int mx = cell % width;
    const int my = cell / width;
    const double wx = map.info.origin.position.x + (static_cast<double>(mx) + 0.5) *
      map.info.resolution;
    const double wy = map.info.origin.position.y + (static_cast<double>(my) + 0.5) *
      map.info.resolution;
    sum_x += wx;
    sum_y += wy;

    // The mean of the unknown cells next to the frontier tells which side is unexplored.
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        const int nx = mx + dx;
        const int ny = my + dy;
        if (isInside(map, nx, ny) && map.data[indexOf(map, nx, ny)] == kUnknown) {
          unknown_sum_x += map.info.origin.position.x +
            (static_cast<double>(nx) + 0.5) * map.info.resolution;
          unknown_sum_y += map.info.origin.position.y +
            (static_cast<double>(ny) + 0.5) * map.info.resolution;
          unknown_count += 1;
        }
      }
    }
  }

  const double cell_count = static_cast<double>(cluster.cells.size());
  cluster.centroid_x = sum_x / cell_count;
  cluster.centroid_y = sum_y / cell_count;
  cluster.unknown_x = unknown_count > 0 ? unknown_sum_x / unknown_count : cluster.centroid_x;
  cluster.unknown_y = unknown_count > 0 ? unknown_sum_y / unknown_count : cluster.centroid_y;
  cluster.size_m = cell_count * map.info.resolution;
}

}  // namespace greenhouse_exploration
