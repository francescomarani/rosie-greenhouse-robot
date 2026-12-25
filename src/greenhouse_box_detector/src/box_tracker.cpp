#include "greenhouse_box_detector/box_tracker.hpp"

#include <algorithm>
#include <cmath>

#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace greenhouse_box_detector
{
namespace
{
// Two detections closer than all of these are the same box.
constexpr double kPositionMergeDistance = 0.4;  // [m]
constexpr double kOrientationMergeTolerance = 15.0 * 3.14159265358979323846 / 180.0;  // [rad]
constexpr double kSizeMergeTolerance = 0.3;  // [m]

double yawFromQuaternion(const geometry_msgs::msg::Quaternion & q)
{
  tf2::Quaternion tf_q;
  tf2::fromMsg(q, tf_q);
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
  tf2::Matrix3x3(tf_q).getRPY(roll, pitch, yaw);
  return yaw;
}

double angleDistance(double a, double b)
{
  return std::abs(std::atan2(std::sin(a - b), std::cos(a - b)));
}

double distance2d(double ax, double ay, double bx, double by)
{
  return std::hypot(ax - bx, ay - by);
}
}  // namespace

void BoxTracker::updateDetections(
  const std::vector<greenhouse_box_detector::msg::GreenhouseBoxDetection> & detections,
  const rclcpp::Time & stamp)
{
  for (const auto & detection : detections) {
    auto match = findMatchingBox(detection);
    if (match.has_value()) {
      auto & track = tracks_[match.value()];
      const double old_weight = static_cast<double>(track.observations);
      const double new_weight = old_weight + 1.0;

      // Smooth repeated observations while preserving the stable track id.
      track.detection.center.x =
        (track.detection.center.x * old_weight + detection.center.x) / new_weight;
      track.detection.center.y =
        (track.detection.center.y * old_weight + detection.center.y) / new_weight;
      track.detection.outer_dimensions.x =
        (track.detection.outer_dimensions.x * old_weight + detection.outer_dimensions.x) /
        new_weight;
      track.detection.outer_dimensions.y =
        (track.detection.outer_dimensions.y * old_weight + detection.outer_dimensions.y) /
        new_weight;
      track.detection.pose = detection.pose;
      track.detection.confidence_score =
        std::max(track.detection.confidence_score, detection.confidence_score);
      track.detection.detection_id = track.track_id;
      track.last_seen = stamp;
      track.observations += 1;
    } else {
      BoxTrack track;
      track.track_id = next_track_id_++;
      track.detection = detection;
      track.detection.detection_id = track.track_id;
      track.first_seen = stamp;
      track.last_seen = stamp;
      track.observations = 1;
      tracks_.push_back(track);
    }
  }
}

std::vector<greenhouse_box_detector::msg::GreenhouseBoxDetection> BoxTracker::trackedDetections(
  int min_observations) const
{
  std::vector<greenhouse_box_detector::msg::GreenhouseBoxDetection> tracked;
  for (const auto & track : tracks_) {
    if (track.observations >= min_observations) {
      tracked.push_back(track.detection);
    }
  }
  return tracked;
}

std::size_t BoxTracker::trackCount() const
{
  return tracks_.size();
}

std::optional<std::size_t> BoxTracker::findMatchingBox(
  const greenhouse_box_detector::msg::GreenhouseBoxDetection & detection) const
{
  const double yaw = yawFromQuaternion(detection.pose.orientation);
  for (std::size_t i = 0; i < tracks_.size(); ++i) {
    const auto & existing = tracks_[i].detection;
    if (distance2d(
        detection.center.x, detection.center.y,
        existing.center.x, existing.center.y) > kPositionMergeDistance)
    {
      continue;
    }

    if (angleDistance(yaw, yawFromQuaternion(existing.pose.orientation)) >
      kOrientationMergeTolerance)
    {
      continue;
    }

    if (std::abs(detection.outer_dimensions.x - existing.outer_dimensions.x) >
      kSizeMergeTolerance)
    {
      continue;
    }

    if (std::abs(detection.outer_dimensions.y - existing.outer_dimensions.y) >
      kSizeMergeTolerance)
    {
      continue;
    }

    return i;
  }

  return std::nullopt;
}

}  // namespace greenhouse_box_detector
