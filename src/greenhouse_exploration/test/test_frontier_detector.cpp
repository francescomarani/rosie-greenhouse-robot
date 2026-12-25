#include <gtest/gtest.h>

#include "greenhouse_exploration/frontier_detector.hpp"

using greenhouse_exploration::FrontierDetector;

// A map of 10 x 10 cells of 1 m: free on the left of `free_columns`, unknown on the right.
nav_msgs::msg::OccupancyGrid halfKnownMap(int free_columns)
{
  nav_msgs::msg::OccupancyGrid map;
  map.info.width = 10;
  map.info.height = 10;
  map.info.resolution = 1.0;
  map.data.assign(100, -1);
  for (int y = 0; y < 10; ++y) {
    for (int x = 0; x < free_columns; ++x) {
      map.data[y * 10 + x] = 0;
    }
  }
  return map;
}

TEST(FrontierDetector, FindsTheBorderBetweenFreeAndUnknown)
{
  const auto frontiers = FrontierDetector{}.detectFrontiers(halfKnownMap(4), 1.0);

  ASSERT_EQ(frontiers.size(), 1u);
  EXPECT_NEAR(frontiers[0].centroid_x, 3.5, 1e-6);  // centre of the last free column
  EXPECT_GT(frontiers[0].unknown_x, frontiers[0].centroid_x);
}

TEST(FrontierDetector, FullyKnownMapHasNoFrontier)
{
  EXPECT_TRUE(FrontierDetector{}.detectFrontiers(halfKnownMap(10), 1.0).empty());
}
