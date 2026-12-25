#ifndef GREENHOUSE_EXPLORATION__TYPES_HPP_
#define GREENHOUSE_EXPLORATION__TYPES_HPP_

#include <cstdint>
#include <vector>

#include "rclcpp/time.hpp"

namespace greenhouse_exploration
{

constexpr int8_t kUnknown = -1;
constexpr int8_t kFreeMax = 20;
constexpr double kBlacklistRadius = 0.5;
constexpr double kBlacklistTimeoutSeconds = 60.0;
constexpr double kVisitedGoalTimeoutSeconds = 180.0;

struct FrontierCluster
{
  std::vector<int> cells;
  double centroid_x{0.0};
  double centroid_y{0.0};
  double unknown_x{0.0};
  double unknown_y{0.0};
  double size_m{0.0};
};

struct FailedGoal
{
  double x{0.0};
  double y{0.0};
  rclcpp::Time failure_time;
  int failure_count{1};
};

struct VisitedGoal
{
  double x{0.0};
  double y{0.0};
  rclcpp::Time visited_time;
};

enum class NavigationOutcome
{
  SUCCEEDED,
  FAILED,
  REJECTED,
};

}  // namespace greenhouse_exploration

#endif  // GREENHOUSE_EXPLORATION__TYPES_HPP_
