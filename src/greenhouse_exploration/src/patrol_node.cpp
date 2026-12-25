#include <algorithm>
#include <chrono>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "greenhouse_box_detector/msg/greenhouse_box_detection_array.hpp"
#include "greenhouse_exploration/action/inspect_box.hpp"
#include "greenhouse_exploration/action/patrol_boxes.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

namespace greenhouse_exploration
{

/// Sends the robot past all confirmed boxes, one after the other, and starts again.
/// The inspection of each box is done by InspectNode.
class PatrolNode : public rclcpp::Node
{
public:
  using PatrolBoxes = greenhouse_exploration::action::PatrolBoxes;
  using GoalHandlePatrol = rclcpp_action::ServerGoalHandle<PatrolBoxes>;
  using InspectBox = greenhouse_exploration::action::InspectBox;
  using GoalHandleInspect = rclcpp_action::ClientGoalHandle<InspectBox>;

  PatrolNode()
  : Node("patrol_node")
  {
    box_topic_ = declare_parameter<std::string>("box_topic", "/tracked_greenhouse_boxes");
    inspect_action_name_ = declare_parameter<std::string>("inspect_action_name", "/inspect_box");
    default_standoff_distance_ = declare_parameter<double>("standoff_distance", 0.45);
    inspect_goal_timeout_ = declare_parameter<double>("inspect_goal_timeout", 90.0);
    retry_wait_ = declare_parameter<double>("retry_wait", 1.0);

    boxes_sub_ = create_subscription<greenhouse_box_detector::msg::GreenhouseBoxDetectionArray>(
      box_topic_, 10, std::bind(&PatrolNode::boxesCallback, this, std::placeholders::_1));
    status_pub_ = create_publisher<std_msgs::msg::String>("/patrol/status", 10);
    inspect_client_ = rclcpp_action::create_client<InspectBox>(this, inspect_action_name_);

    action_server_ = rclcpp_action::create_server<PatrolBoxes>(
      this,
      "/patrol_boxes",
      std::bind(&PatrolNode::handleGoal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&PatrolNode::handleCancel, this, std::placeholders::_1),
      std::bind(&PatrolNode::handleAccepted, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "Patrol action server ready on /patrol_boxes");
  }

private:
  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const PatrolBoxes::Goal> goal)
  {
    if (goal->target_box_count <= 0) {
      RCLCPP_WARN(get_logger(), "Rejecting patrol goal with non-positive target_box_count");
      return rclcpp_action::GoalResponse::REJECT;
    }
    if (active_goal_) {
      RCLCPP_WARN(get_logger(), "Rejecting patrol goal because another patrol is active");
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handleCancel(const std::shared_ptr<GoalHandlePatrol>)
  {
    RCLCPP_INFO(get_logger(), "Patrol cancel requested");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handleAccepted(const std::shared_ptr<GoalHandlePatrol> goal_handle)
  {
    active_goal_ = true;
    std::thread{std::bind(&PatrolNode::execute, this, goal_handle)}.detach();
  }

  void boxesCallback(const greenhouse_box_detector::msg::GreenhouseBoxDetectionArray::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    tracked_boxes_ = msg->detections;
  }

  /// Boxes the detector is sure enough about, always in the same order.
  std::vector<greenhouse_box_detector::msg::GreenhouseBoxDetection> confirmedBoxes(
    double confidence_threshold)
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    std::vector<greenhouse_box_detector::msg::GreenhouseBoxDetection> confirmed;
    for (const auto & box : tracked_boxes_) {
      if (box.confidence_score >= confidence_threshold) {
        confirmed.push_back(box);
      }
    }
    std::sort(
      confirmed.begin(), confirmed.end(),
      [](const auto & lhs, const auto & rhs) {
        return lhs.detection_id < rhs.detection_id;
      });
    return confirmed;
  }

  bool waitForInspectServer(const std::shared_ptr<GoalHandlePatrol> & goal_handle)
  {
    while (rclcpp::ok() && !goal_handle->is_canceling()) {
      if (inspect_client_->wait_for_action_server(500ms)) {
        return true;
      }
      publishFeedback(goal_handle, "WAIT_FOR_INSPECT", "Waiting for /inspect_box action server");
    }
    return false;
  }

  /// Asks for the inspection of one box and waits until it is finished or cancelled.
  bool inspectBox(
    const std::shared_ptr<GoalHandlePatrol> & patrol_goal,
    const greenhouse_box_detector::msg::GreenhouseBoxDetection & box,
    int current_box_index)
  {
    InspectBox::Goal inspect_goal;
    inspect_goal.box = box;
    inspect_goal.standoff_distance = static_cast<float>(default_standoff_distance_);
    inspect_goal.goal_timeout = static_cast<float>(inspect_goal_timeout_);

    auto goal_future = inspect_client_->async_send_goal(inspect_goal);
    if (goal_future.wait_for(5s) != std::future_status::ready) {
      RCLCPP_WARN(get_logger(), "Timed out while sending inspect goal");
      return false;
    }

    auto inspect_goal_handle = goal_future.get();
    if (!inspect_goal_handle) {
      RCLCPP_WARN(get_logger(), "Inspect node rejected patrol inspection goal");
      return false;
    }

    current_inspect_goal_ = inspect_goal_handle;
    auto result_future = inspect_client_->async_get_result(inspect_goal_handle);
    while (rclcpp::ok()) {
      if (patrol_goal->is_canceling()) {
        cancelCurrentInspectGoal();
        return false;
      }

      const auto confirmed_count = confirmedBoxes(
        patrol_goal->get_goal()->confidence_threshold).size();
      publishFeedback(
        patrol_goal, "INSPECT", "Inspecting box", confirmed_count,
        current_box_index, box.detection_id);

      if (result_future.wait_for(500ms) == std::future_status::ready) {
        current_inspect_goal_.reset();
        const auto result = result_future.get();
        return result.code == rclcpp_action::ResultCode::SUCCEEDED && result.result->success;
      }
    }

    return false;
  }

  void cancelCurrentInspectGoal()
  {
    if (current_inspect_goal_) {
      try {
        inspect_client_->async_cancel_goal(current_inspect_goal_);
      } catch (const std::exception & ex) {
        RCLCPP_WARN(get_logger(), "Unable to cancel inspect goal: %s", ex.what());
      }
      current_inspect_goal_.reset();
    }
  }

  /// The patrol itself. A box that fails is skipped, the round goes on.
  void execute(const std::shared_ptr<GoalHandlePatrol> goal_handle)
  {
    const auto goal = goal_handle->get_goal();
    auto result = std::make_shared<PatrolBoxes::Result>();

    if (!waitForInspectServer(goal_handle)) {
      finishCancelled(goal_handle, result, "cancelled");
      return;
    }

    int completed_inspections = 0;
    int completed_cycles = 0;

    while (rclcpp::ok()) {
      if (goal_handle->is_canceling()) {
        finishCancelled(goal_handle, result, "cancelled");
        return;
      }

      auto boxes = confirmedBoxes(goal->confidence_threshold);
      if (static_cast<int>(boxes.size()) < goal->target_box_count) {
        publishFeedback(
          goal_handle, "WAIT_FOR_BOXES", "Waiting for confident box detections", boxes.size());
        rclcpp::sleep_for(
          std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::duration<double>(retry_wait_)));
        continue;
      }

      for (std::size_t i = 0; i < boxes.size(); ++i) {
        if (goal_handle->is_canceling()) {
          finishCancelled(goal_handle, result, "cancelled");
          return;
        }

        publishFeedback(
          goal_handle, "INSPECT", "Starting box inspection", boxes.size(),
          static_cast<int>(i), boxes[i].detection_id);
        if (inspectBox(goal_handle, boxes[i], static_cast<int>(i))) {
          completed_inspections += 1;
        } else if (goal_handle->is_canceling()) {
          finishCancelled(goal_handle, result, "cancelled");
          return;
        } else {
          RCLCPP_WARN(
            get_logger(), "Inspection for box %u failed; continuing patrol", boxes[i].detection_id);
        }
      }

      completed_cycles += 1;
      result->completed_inspections = completed_inspections;
      result->completed_cycles = completed_cycles;

      if (goal->max_cycles > 0 && completed_cycles >= goal->max_cycles) {
        finish(goal_handle, result, true, "requested_cycles_complete");
        return;
      }

      publishFeedback(goal_handle, "CYCLE_COMPLETE", "Restarting patrol cycle", boxes.size());
    }

    finish(goal_handle, result, false, "node_shutdown");
  }

  void finish(
    const std::shared_ptr<GoalHandlePatrol> & goal_handle,
    const std::shared_ptr<PatrolBoxes::Result> & result,
    bool success,
    const std::string & reason)
  {
    active_goal_ = false;
    result->success = success;
    result->completion_reason = reason;
    publishStatus(success ? "DONE" : "FAILED", reason);
    goal_handle->succeed(result);
  }

  void finishCancelled(
    const std::shared_ptr<GoalHandlePatrol> & goal_handle,
    const std::shared_ptr<PatrolBoxes::Result> & result,
    const std::string & reason)
  {
    active_goal_ = false;
    result->success = false;
    result->completion_reason = reason;
    publishStatus("DONE", reason);
    goal_handle->canceled(result);
  }

  void publishFeedback(
    const std::shared_ptr<GoalHandlePatrol> & goal_handle,
    const std::string & state,
    const std::string & message,
    std::size_t confirmed_box_count = 0,
    int current_box_index = -1,
    uint32_t current_box_id = 0)
  {
    auto feedback = std::make_shared<PatrolBoxes::Feedback>();
    feedback->current_state = state;
    feedback->latest_status_message = message;
    feedback->confirmed_box_count = static_cast<int32_t>(confirmed_box_count);
    feedback->current_box_index = current_box_index;
    feedback->current_box_id = current_box_id;
    feedback->completed_inspections = 0;
    feedback->completed_cycles = 0;
    goal_handle->publish_feedback(feedback);
    publishStatus(state, message);
  }

  void publishStatus(const std::string & state, const std::string & message)
  {
    std_msgs::msg::String status;
    status.data = "Patrol state: " + state + " | " + message;
    status_pub_->publish(status);
  }

  std::string box_topic_;
  std::string inspect_action_name_;
  double default_standoff_distance_{0.45};
  double inspect_goal_timeout_{90.0};
  double retry_wait_{1.0};
  bool active_goal_{false};

  std::mutex data_mutex_;
  std::vector<greenhouse_box_detector::msg::GreenhouseBoxDetection> tracked_boxes_;
  GoalHandleInspect::SharedPtr current_inspect_goal_;
  rclcpp::Subscription<greenhouse_box_detector::msg::GreenhouseBoxDetectionArray>::SharedPtr
    boxes_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp_action::Client<InspectBox>::SharedPtr inspect_client_;
  rclcpp_action::Server<PatrolBoxes>::SharedPtr action_server_;
};

}  // namespace greenhouse_exploration

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<greenhouse_exploration::PatrolNode>());
  rclcpp::shutdown();
  return 0;
}
