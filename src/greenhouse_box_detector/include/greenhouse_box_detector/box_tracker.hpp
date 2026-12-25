#ifndef GREENHOUSE_BOX_DETECTOR__BOX_TRACKER_HPP_
#define GREENHOUSE_BOX_DETECTOR__BOX_TRACKER_HPP_

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "greenhouse_box_detector/msg/greenhouse_box_detection.hpp"
#include "rclcpp/time.hpp"

namespace greenhouse_box_detector
{

// Stores everything the tracker knows about a box
struct BoxTrack
{
  uint32_t track_id{0};
  greenhouse_box_detector::msg::GreenhouseBoxDetection detection;
  rclcpp::Time first_seen;
  rclcpp::Time last_seen;
  int observations{0};
};

// Gives every box a number that stays the same while the map changes.
class BoxTracker
{
public:
  // Averages a detection with the box it belongs to, or starts a new box.
  void updateDetections(
    const std::vector<greenhouse_box_detector::msg::GreenhouseBoxDetection> & detections,
    const rclcpp::Time & stamp);

  // Boxes seen at least min_observations times.
  std::vector<greenhouse_box_detector::msg::GreenhouseBoxDetection> trackedDetections(
    int min_observations) const;

  std::size_t trackCount() const;

private:
  // The known box with about the same position, direction and size, if there is one.
  std::optional<std::size_t> findMatchingBox(
    const greenhouse_box_detector::msg::GreenhouseBoxDetection & detection) const;

  uint32_t next_track_id_{1};
  std::vector<BoxTrack> tracks_;
};

}  // namespace greenhouse_box_detector

#endif  // GREENHOUSE_BOX_DETECTOR__BOX_TRACKER_HPP_
