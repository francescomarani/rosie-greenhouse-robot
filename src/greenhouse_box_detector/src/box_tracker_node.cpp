#include <memory>
#include <mutex>
#include <string>

#include "greenhouse_box_detector/box_tracker.hpp"
#include "greenhouse_box_detector/msg/greenhouse_box_detection_array.hpp"
#include "rclcpp/rclcpp.hpp"

namespace greenhouse_box_detector
{

class BoxTrackerNode : public rclcpp::Node
{
public:
  BoxTrackerNode()
  : Node("greenhouse_box_tracker_node")
  {
    input_topic_ = declare_parameter<std::string>("input_topic", "/greenhouse_boxes");
    output_topic_ = declare_parameter<std::string>("output_topic", "/tracked_greenhouse_boxes");
    min_observations_ = declare_parameter<int>("min_observations", 1);

    detections_sub_ = create_subscription<msg::GreenhouseBoxDetectionArray>(
      input_topic_, 10,
      std::bind(&BoxTrackerNode::detectionsCallback, this, std::placeholders::_1));

    tracked_pub_ = create_publisher<msg::GreenhouseBoxDetectionArray>(output_topic_, 10);

    RCLCPP_INFO(get_logger(), "Greenhouse box tracker node started");
    RCLCPP_INFO(get_logger(), "Subscribing to raw detections: %s", input_topic_.c_str());
    RCLCPP_INFO(get_logger(), "Publishing stable tracks: %s", output_topic_.c_str());
  }

private:
  void detectionsCallback(const msg::GreenhouseBoxDetectionArray::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    tracker_.updateDetections(msg->detections, now());

    msg::GreenhouseBoxDetectionArray tracked_msg;
    tracked_msg.header = msg->header;
    tracked_msg.detections = tracker_.trackedDetections(min_observations_);
    tracked_pub_->publish(tracked_msg);

    RCLCPP_DEBUG(
      get_logger(),
      "Tracking %zu unique box candidate(s); publishing %zu after min_observations=%d",
      tracker_.trackCount(),
      tracked_msg.detections.size(),
      min_observations_);
  }

  std::string input_topic_;
  std::string output_topic_;
  int min_observations_{1};

  std::mutex mutex_;
  BoxTracker tracker_;
  rclcpp::Subscription<msg::GreenhouseBoxDetectionArray>::SharedPtr detections_sub_;
  rclcpp::Publisher<msg::GreenhouseBoxDetectionArray>::SharedPtr tracked_pub_;
};

}  // namespace greenhouse_box_detector

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<greenhouse_box_detector::BoxTrackerNode>());
  rclcpp::shutdown();
  return 0;
}
