#include <gtest/gtest.h>

#include "greenhouse_box_detector/box_score.hpp"
#include "greenhouse_box_detector/box_tracker.hpp"

using greenhouse_box_detector::BoxTracker;
using greenhouse_box_detector::kBoxLongSide;
using greenhouse_box_detector::kBoxShortSide;
using greenhouse_box_detector::kMinBoxScore;
using greenhouse_box_detector::scoreBoxDimensions;
using Detection = greenhouse_box_detector::msg::GreenhouseBoxDetection;

Detection boxAt(double x, double y)
{
  Detection detection;
  detection.center.x = x;
  detection.center.y = y;
  detection.outer_dimensions.x = kBoxLongSide;
  detection.outer_dimensions.y = kBoxShortSide;
  detection.pose.orientation.w = 1.0;
  return detection;
}

TEST(BoxScore, ExactBoxScoresOneInEitherOrientation)
{
  EXPECT_DOUBLE_EQ(scoreBoxDimensions(kBoxLongSide, kBoxShortSide), 1.0);
  EXPECT_DOUBLE_EQ(scoreBoxDimensions(kBoxShortSide, kBoxLongSide), 1.0);
}

// The simulated boxes are 1.10 x 0.25 m and show up like that, or one cell shorter, in the map.
TEST(BoxScore, ExpectedSizeCanBeChanged)
{
  EXPECT_LT(scoreBoxDimensions(1.10, 0.25), kMinBoxScore);
  EXPECT_GE(scoreBoxDimensions(1.10, 0.25, 1.10, 0.25), kMinBoxScore);
  EXPECT_GE(scoreBoxDimensions(1.05, 0.25, 1.10, 0.25), kMinBoxScore);
}

TEST(BoxScore, RejectsWallsAndLines)
{
  EXPECT_LT(scoreBoxDimensions(5.0, 0.10), kMinBoxScore);
  EXPECT_DOUBLE_EQ(scoreBoxDimensions(1.0, 0.0), 0.0);
}

TEST(BoxTracker, KeepsOneNumberPerBoxAndAveragesItsPosition)
{
  BoxTracker tracker;
  tracker.updateDetections({boxAt(1.0, 1.0)}, rclcpp::Time(0, 0));
  tracker.updateDetections({boxAt(1.1, 1.0), boxAt(3.0, 1.0)}, rclcpp::Time(1, 0));

  const auto boxes = tracker.trackedDetections(1);
  ASSERT_EQ(boxes.size(), 2u);
  EXPECT_EQ(boxes[0].detection_id, 1u);
  EXPECT_EQ(boxes[1].detection_id, 2u);
  EXPECT_NEAR(boxes[0].center.x, 1.05, 1e-9);
  EXPECT_EQ(tracker.trackedDetections(2).size(), 1u);
}
