#include <memory>
#include <cmath>
#include <chrono>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/int32.hpp"
#include "cv_bridge/cv_bridge.h"
#include <opencv2/opencv.hpp>

extern "C" {
    #include "apriltag.h"
    #include "tag36h11.h"
}

// Publishes the id of the largest AprilTag in the camera image, or -1 when there is none.
// The image is only processed once per second to leave the robot's computer free.
class AprilTagFilterNode : public rclcpp::Node
{
public:
  AprilTagFilterNode()
  : Node("apriltag_detector_node")
  {
    tf_ = tag36h11_create();
    td_ = apriltag_detector_create();
    apriltag_detector_add_family(td_, tf_);

    id_pub_ = this->create_publisher<std_msgs::msg::Int32>("/current_AprilTag_id", 10);

    const auto image_topic =
      declare_parameter<std::string>("image_topic", "/mirte/arm_camera/image_raw");
    image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
      image_topic, 1,
      [this](const sensor_msgs::msg::Image::SharedPtr msg) {
        last_msg_ = msg;
      });

    timer_ = this->create_wall_timer(
      std::chrono::seconds(1),
      std::bind(&AprilTagFilterNode::process_image, this));
  }

  ~AprilTagFilterNode()
  {
    apriltag_detector_destroy(td_);
    tag36h11_destroy(tf_);
  }

private:
  void process_image()
  {
    if (!last_msg_) {
      return;
    }

    cv_bridge::CvImagePtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvCopy(last_msg_, sensor_msgs::image_encodings::MONO8);
    } catch (cv_bridge::Exception & e) {
      RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
      return;
    }

    image_u8_t apriltag_img = {
      cv_ptr->image.cols,
      cv_ptr->image.rows,
      cv_ptr->image.cols,
      cv_ptr->image.data
    };

    zarray_t * detections = apriltag_detector_detect(td_, &apriltag_img);

    int largest_id = -1;
    double max_area = 1000.0;  // [px^2] smaller tags are ignored

    for (int i = 0; i < zarray_size(detections); i++) {
      apriltag_detection_t * det;
      zarray_get(detections, i, &det);

      double width = std::abs(det->p[1][0] - det->p[0][0]);
      double height = std::abs(det->p[3][1] - det->p[0][1]);
      double area = width * height;

      if (area > max_area) {
        max_area = area;
        largest_id = det->id;
      }
    }

    apriltag_detections_destroy(detections);

    auto result_msg = std::make_unique<std_msgs::msg::Int32>();
    result_msg->data = largest_id;
    id_pub_->publish(std::move(result_msg));
  }

  apriltag_family_t * tf_;
  apriltag_detector_t * td_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr id_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  sensor_msgs::msg::Image::SharedPtr last_msg_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<AprilTagFilterNode>());
  rclcpp::shutdown();
  return 0;
}
