#ifndef GREENHOUSE_BOX_DETECTOR__BOX_SCORE_HPP_
#define GREENHOUSE_BOX_DETECTOR__BOX_SCORE_HPP_

#include <algorithm>
#include <cmath>

namespace greenhouse_box_detector
{
constexpr double kBoxLongSide = 1.03;  // [m] box of the real greenhouse, as seen in the map
constexpr double kBoxShortSide = 0.20;  // [m]
constexpr double kMinBoxScore = 0.90;  // clusters that score lower are not boxes

// How well a rectangle matches a flower box, from 0 to 1. The order of the sides does not matter.
inline double scoreBoxDimensions(
  double side_a, double side_b, double box_long_side = kBoxLongSide,
  double box_short_side = kBoxShortSide)
{
  const double long_side = std::max(side_a, side_b);
  const double short_side = std::min(side_a, side_b);
  if (short_side <= 0.0) {
    return 0.0;
  }

  const double expected_ratio = box_long_side / box_short_side;
  const double length_error = std::abs(long_side - box_long_side) / box_long_side;
  const double width_error = std::abs(short_side - box_short_side) / box_short_side;
  const double ratio_error =
    std::abs(long_side / short_side - expected_ratio) / expected_ratio;
  const double total_error = 0.4 * length_error + 0.4 * width_error + 0.2 * ratio_error;
  return std::clamp(1.0 - total_error, 0.0, 1.0);
}
}  // namespace greenhouse_box_detector

#endif  // GREENHOUSE_BOX_DETECTOR__BOX_SCORE_HPP_
