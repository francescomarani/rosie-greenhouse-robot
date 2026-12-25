#include <memory>
#include <string>
#include <functional>
#include <vector>
#include <cstdint>
#include <algorithm>
#include <cmath>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "geometry_msgs/msg/quaternion.hpp"

#include "greenhouse_box_detector/box_score.hpp"
#include "greenhouse_box_detector/msg/greenhouse_box_detection.hpp"
#include "greenhouse_box_detector/msg/greenhouse_box_detection_array.hpp"


geometry_msgs::msg::Quaternion yawToQuaternion(double yaw_rad)
{
  geometry_msgs::msg::Quaternion q;

  q.x = 0.0;
  q.y = 0.0;
  q.z = std::sin(yaw_rad / 2.0);
  q.w = std::cos(yaw_rad / 2.0);

  return q;
}

// Finds rectangles of the size of a flower box among the occupied cells of the map.
class GreenhouseBoxDetectorNode : public rclcpp::Node
{
public:
  GreenhouseBoxDetectorNode()
  : Node("greenhouse_box_detector_node")
  {
    map_topic_ = "/map";
    boxes_topic_ = "/greenhouse_boxes";
    occupied_threshold_ = 70;
    box_length_ = declare_parameter<double>("box_length", greenhouse_box_detector::kBoxLongSide);
    box_width_ = declare_parameter<double>("box_width", greenhouse_box_detector::kBoxShortSide);

    map_subscriber_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
      map_topic_,
      rclcpp::QoS(1).transient_local().reliable(),
      std::bind(&GreenhouseBoxDetectorNode::mapCallback, this, std::placeholders::_1)
    );

    boxes_publisher_ =
      this->create_publisher<greenhouse_box_detector::msg::GreenhouseBoxDetectionArray>(
      boxes_topic_,
      10
      );

    RCLCPP_INFO(this->get_logger(), "Greenhouse box detector node started");
    RCLCPP_INFO(this->get_logger(), "Subscribing to: %s", map_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "Publishing to: %s", boxes_topic_.c_str());
  }

private:
  // Runs for every new map: group the occupied cells, fit a rectangle around each group and
  // keep the rectangles that have the size of a flower box.
  void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr map_msg)
  {
    greenhouse_box_detector::msg::GreenhouseBoxDetectionArray detections_msg;
    detections_msg.header = map_msg->header;

    const int width = static_cast<int>(map_msg->info.width);
    const int height = static_cast<int>(map_msg->info.height);
    const double resolution = static_cast<double>(map_msg->info.resolution);

    cv::Mat binary_map(height, width, CV_8UC1, cv::Scalar(0));

    for (int index = 0; index < static_cast<int>(map_msg->data.size()); ++index) {
      const int8_t value = map_msg->data[index];

      if (value > occupied_threshold_) {
        const int x = index % width;
        const int y = index / width;

        binary_map.at<unsigned char>(y, x) = 255;
      }
    }

    cv::Mat labels;
    cv::Mat stats;
    cv::Mat centroids;

    // Find connected occupied clusters
    const int number_of_labels = cv::connectedComponentsWithStats(
      binary_map,
      labels,
      stats,
      centroids,
      8,
      CV_32S
    );

    const int number_of_clusters = number_of_labels - 1;

    RCLCPP_INFO(
      this->get_logger(),
      "Found %d occupied cluster(s)",
      number_of_clusters
    );

    std::vector<std::vector<cv::Point>> clusters(number_of_labels);
    for (int y = 0; y < labels.rows; ++y) {
      for (int x = 0; x < labels.cols; ++x) {
        clusters[labels.at<int>(y, x)].emplace_back(x, y);
      }
    }

    for (int label = 1; label < number_of_labels; ++label) {  // label 0 is the background
      const auto & cluster_points = clusters[label];

      if (cluster_points.size() < 5) {
        continue;
      }

      // Fit rotated rectangles, convert pixels to approximate meters and score
      cv::RotatedRect rotated_box = cv::minAreaRect(cluster_points);

      const double observed_width_m =
        static_cast<double>(rotated_box.size.width) * resolution;

      const double observed_height_m =
        static_cast<double>(rotated_box.size.height) * resolution;

      const double confidence_score =
        greenhouse_box_detector::scoreBoxDimensions(
        observed_width_m, observed_height_m, box_length_, box_width_);

      if (confidence_score < greenhouse_box_detector::kMinBoxScore) {
        continue;
      }

      double angle_deg = rotated_box.angle;

      if (rotated_box.size.width < rotated_box.size.height) {
        angle_deg += 90.0;
      }

      // Convert the pixel centre to world coordinates
      const double pi = 3.14159265358979323846;
      const double yaw_rad = angle_deg * pi / 180.0;

      const double world_x =
        map_msg->info.origin.position.x +
        (static_cast<double>(rotated_box.center.x) + 0.5) * resolution;

      const double world_y =
        map_msg->info.origin.position.y +
        (static_cast<double>(rotated_box.center.y) + 0.5) * resolution;

      const double long_side_m = std::max(observed_width_m, observed_height_m);
      const double short_side_m = std::min(observed_width_m, observed_height_m);

      greenhouse_box_detector::msg::GreenhouseBoxDetection detection;

      detection.detection_id = static_cast<uint32_t>(label);

      detection.center.x = world_x;
      detection.center.y = world_y;
      detection.center.z = 0.0;

      detection.outer_dimensions.x = long_side_m;
      detection.outer_dimensions.y = short_side_m;
      detection.outer_dimensions.z = 0.0;

      detection.pose.position.x = world_x;
      detection.pose.position.y = world_y;
      detection.pose.position.z = 0.0;
      detection.pose.orientation = yawToQuaternion(yaw_rad);

      detection.confidence_score = static_cast<float>(confidence_score);

      detections_msg.detections.push_back(detection);

      RCLCPP_INFO(
        this->get_logger(),
        "Cluster %d: centre=(%.3f, %.3f), size=%.3f x %.3f m, yaw=%.2f deg, confidence=%.2f",
        label,
        world_x,
        world_y,
        long_side_m,
        short_side_m,
        angle_deg,
        confidence_score
      );
    }

    boxes_publisher_->publish(detections_msg);
  }

  std::string map_topic_;
  std::string boxes_topic_;

  int occupied_threshold_;
  double box_length_;  // [m]
  double box_width_;  // [m]

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_subscriber_;

  rclcpp::Publisher<greenhouse_box_detector::msg::GreenhouseBoxDetectionArray>::SharedPtr
    boxes_publisher_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<GreenhouseBoxDetectorNode>();

  rclcpp::spin(node);

  rclcpp::shutdown();
  return 0;
}
