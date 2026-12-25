// Inspect action server (/inspect_box).
//
// Drives the base to a ring of poses around a greenhouse box and, at each pose,
// runs the arm named-view sequence (side_view, inside_view, safe_pose) via
// /arm_scan/move_view. Driven by the patrol node.

#include <array>
#include <chrono>
#include <cmath>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "greenhouse_exploration/action/inspect_box.hpp"
#include "greenhouse_exploration/geometry_utils.hpp"
#include "mirte_arm_scan_interfaces/action/move_arm_view.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

namespace greenhouse_exploration
{
namespace
{
constexpr double kPi = 3.14159265358979323846;

// Use the reported dimension if it looks valid (> 5 cm), else the fallback.
double normalizedDimension(double value, double fallback)
{
  return value > 0.05 ? value : fallback;
}
}  // namespace

/// Coordinates base navigation and arm views to inspect one greenhouse box.
class InspectNode : public rclcpp::Node
{
public:
  using InspectBox = greenhouse_exploration::action::InspectBox;
  using GoalHandleInspect = rclcpp_action::ServerGoalHandle<InspectBox>;
  using MoveArmView = mirte_arm_scan_interfaces::action::MoveArmView;
  using GoalHandleMoveArm = rclcpp_action::ClientGoalHandle<MoveArmView>;
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandleNavigate = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  InspectNode()
  : Node("inspect_node")
  {
    navigate_action_name_ = declare_parameter<std::string>(
      "navigate_action_name",
      "navigate_to_pose");
    arm_view_action_name_ = declare_parameter<std::string>(
      "arm_view_action_name", "/arm_scan/move_view");
    global_frame_ = declare_parameter<std::string>("global_frame", "map");
    default_long_side_ = declare_parameter<double>("default_long_side", 1.10);
    default_short_side_ = declare_parameter<double>("default_short_side", 0.25);
    default_standoff_distance_ = declare_parameter<double>("standoff_distance", 0.45);
    goal_timeout_ = declare_parameter<double>("goal_timeout", 90.0);
    side_view_duration_ = declare_parameter<double>("side_view_duration", 5.0);
    inside_view_duration_ = declare_parameter<double>("inside_view_duration", 5.0);
    arm_velocity_scale_ = declare_parameter<double>("arm_velocity_scale", 0.16);
    arm_acceleration_scale_ = declare_parameter<double>("arm_acceleration_scale", 0.12);
    pose_reached_settle_time_ = declare_parameter<double>("pose_reached_settle_time", 0.5);

    nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, navigate_action_name_);
    arm_client_ = rclcpp_action::create_client<MoveArmView>(this, arm_view_action_name_);
    status_pub_ = create_publisher<std_msgs::msg::String>("/inspection/status", 10);

    action_server_ = rclcpp_action::create_server<InspectBox>(
      this,
      "/inspect_box",
      std::bind(&InspectNode::handleGoal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&InspectNode::handleCancel, this, std::placeholders::_1),
      std::bind(&InspectNode::handleAccepted, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "Inspect action server ready on /inspect_box");
  }

private:
  /// Reject a new goal if an inspection is already running.
  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const InspectBox::Goal>)
  {
    if (active_goal_) {
      RCLCPP_WARN(get_logger(), "Rejecting inspect goal because another inspection is active");
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handleCancel(const std::shared_ptr<GoalHandleInspect>)
  {
    RCLCPP_INFO(get_logger(), "Inspection cancel requested");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  /// Run execute() in a detached thread so the action server stays responsive.
  void handleAccepted(const std::shared_ptr<GoalHandleInspect> goal_handle)
  {
    active_goal_ = true;
    std::thread{std::bind(&InspectNode::execute, this, goal_handle)}.detach();
  }

  /// Build the eight base poses around the box: one at each end and three
  /// along each side, every pose one standoff away and facing the box.
  std::vector<geometry_msgs::msg::PoseStamped> inspectionPoses(
    const std::shared_ptr<const InspectBox::Goal> & goal)
  {
    const auto & box = goal->box;
    const double reported_long = std::max(box.outer_dimensions.x, box.outer_dimensions.y);
    const double reported_short = std::min(box.outer_dimensions.x, box.outer_dimensions.y);
    const double long_side = normalizedDimension(reported_long, default_long_side_);
    const double short_side = normalizedDimension(reported_short, default_short_side_);
    const double standoff = goal->standoff_distance > 0.0 ?
      goal->standoff_distance : default_standoff_distance_;
    const double yaw = yawFromQuaternion(box.pose.orientation);

    // (lx, ly) is the box long axis, (sx, sy) the short axis, both unit vectors.
    const double lx = std::cos(yaw);
    const double ly = std::sin(yaw);
    const double sx = -std::sin(yaw);
    const double sy = std::cos(yaw);
    const double cx = box.center.x;
    const double cy = box.center.y;

    struct InspectionPoseSpec
    {
      double along_long;
      double along_short;
      double yaw;
    };

    const double long_clearance = long_side * 0.5 + standoff;
    const double short_clearance = short_side * 0.5 + standoff;

    const std::array<InspectionPoseSpec, 8> pose_specs{{
      {-long_clearance, 0.0, yaw},
      {-long_side * 0.25, short_clearance, yaw - kPi * 0.5},
      {0.0, short_clearance, yaw - kPi * 0.5},
      {long_side * 0.25, short_clearance, yaw - kPi * 0.5},
      {long_clearance, 0.0, yaw + kPi},
      {long_side * 0.25, -short_clearance, yaw + kPi * 0.5},
      {0.0, -short_clearance, yaw + kPi * 0.5},
      {-long_side * 0.25, -short_clearance, yaw + kPi * 0.5},
    }};

    std::vector<geometry_msgs::msg::PoseStamped> poses;
    poses.reserve(pose_specs.size());
    for (const auto & spec : pose_specs) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header.frame_id = global_frame_;
      pose.header.stamp = now();
      pose.pose.position.x = cx + lx * spec.along_long + sx * spec.along_short;
      pose.pose.position.y = cy + ly * spec.along_long + sy * spec.along_short;
      pose.pose.position.z = 0.0;
      pose.pose.orientation = quaternionFromYaw(spec.yaw);
      poses.push_back(pose);
    }

    return poses;
  }

  /// Block until both Nav2 and the arm view server are available, or cancel.
  bool waitForServers(const std::shared_ptr<GoalHandleInspect> & goal_handle)
  {
    while (rclcpp::ok() && !goal_handle->is_canceling()) {
      const bool nav_ready = nav_client_->wait_for_action_server(500ms);
      const bool arm_ready = arm_client_->wait_for_action_server(500ms);
      if (nav_ready && arm_ready) {
        return true;
      }
      publishFeedback(goal_handle, "WAIT_FOR_SERVERS", "Waiting for Nav2 and arm view servers");
    }
    return false;
  }

  /// Send one Nav2 goal and wait for it, honoring cancel and a timeout.
  bool navigateTo(
    const geometry_msgs::msg::PoseStamped & pose,
    const std::shared_ptr<GoalHandleInspect> & inspect_goal,
    double timeout_seconds)
  {
    NavigateToPose::Goal nav_goal;
    nav_goal.pose = pose;

    auto goal_future = nav_client_->async_send_goal(nav_goal);
    if (goal_future.wait_for(5s) != std::future_status::ready) {
      RCLCPP_WARN(get_logger(), "Timed out while sending inspection navigation goal");
      return false;
    }

    auto nav_goal_handle = goal_future.get();
    if (!nav_goal_handle) {
      RCLCPP_WARN(get_logger(), "Nav2 rejected inspection navigation goal");
      return false;
    }

    current_nav_goal_ = nav_goal_handle;
    auto result_future = nav_client_->async_get_result(nav_goal_handle);
    const auto start = now();

    while (rclcpp::ok()) {
      if (inspect_goal->is_canceling()) {
        cancelCurrentNavGoal();
        return false;
      }

      if ((now() - start).seconds() > timeout_seconds) {
        RCLCPP_WARN(get_logger(), "Inspection navigation goal timed out");
        cancelCurrentNavGoal();
        return false;
      }

      if (result_future.wait_for(250ms) == std::future_status::ready) {
        current_nav_goal_.reset();
        const auto result = result_future.get();
        return result.code == rclcpp_action::ResultCode::SUCCEEDED;
      }
    }

    return false;
  }

  void cancelCurrentNavGoal()
  {
    if (current_nav_goal_) {
      try {
        nav_client_->async_cancel_goal(current_nav_goal_);
      } catch (const std::exception & ex) {
        RCLCPP_WARN(get_logger(), "Unable to cancel inspection navigation goal: %s", ex.what());
      }
      current_nav_goal_.reset();
    }
  }

  /// Run the per-pose arm sequence: side_view, inside_view, then safe_pose.
  bool runArmInspection(
    const std::shared_ptr<GoalHandleInspect> & inspect_goal,
    uint32_t box_id,
    int pose_index)
  {
    (void)box_id;

    if (!moveArmToView(inspect_goal, "side_view")) {
      return false;
    }
    publishFeedback(inspect_goal, "SIDE_VIEW", "Holding side view pose", pose_index);
    if (!sleepWithCancel(inspect_goal, side_view_duration_)) {
      return false;
    }

    if (!moveArmToView(inspect_goal, "inside_view")) {
      return false;
    }
    publishFeedback(inspect_goal, "INSIDE_VIEW", "Holding inside view pose", pose_index);
    if (!sleepWithCancel(inspect_goal, inside_view_duration_)) {
      return false;
    }

    return moveArmToView(inspect_goal, "safe_pose");
  }

  /// Send one /arm_scan/move_view goal and wait for success, honoring cancel.
  bool moveArmToView(
    const std::shared_ptr<GoalHandleInspect> & inspect_goal,
    const std::string & view_name)
  {
    MoveArmView::Goal arm_goal;
    arm_goal.view_name = view_name;
    arm_goal.velocity_scale = static_cast<float>(arm_velocity_scale_);
    arm_goal.acceleration_scale = static_cast<float>(arm_acceleration_scale_);

    publishFeedback(inspect_goal, "ARM_MOVE", "Moving arm to " + view_name);
    auto goal_future = arm_client_->async_send_goal(arm_goal);
    if (goal_future.wait_for(5s) != std::future_status::ready) {
      RCLCPP_WARN(get_logger(), "Timed out while sending arm view goal: %s", view_name.c_str());
      return false;
    }

    auto arm_goal_handle = goal_future.get();
    if (!arm_goal_handle) {
      RCLCPP_WARN(get_logger(), "Arm view server rejected goal: %s", view_name.c_str());
      return false;
    }

    current_arm_goal_ = arm_goal_handle;
    auto result_future = arm_client_->async_get_result(arm_goal_handle);
    while (rclcpp::ok()) {
      if (inspect_goal->is_canceling()) {
        cancelCurrentArmGoal();
        return false;
      }

      if (result_future.wait_for(250ms) == std::future_status::ready) {
        current_arm_goal_.reset();
        const auto result = result_future.get();
        return result.code == rclcpp_action::ResultCode::SUCCEEDED && result.result->success;
      }
    }

    return false;
  }

  bool sleepWithCancel(
    const std::shared_ptr<GoalHandleInspect> & inspect_goal,
    double seconds)
  {
    const auto end_time = std::chrono::steady_clock::now() +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(seconds));

    while (rclcpp::ok() && std::chrono::steady_clock::now() < end_time) {
      if (inspect_goal->is_canceling()) {
        cancelCurrentArmGoal();
        return false;
      }
      rclcpp::sleep_for(100ms);
    }
    return true;
  }

  void cancelCurrentArmGoal()
  {
    if (current_arm_goal_) {
      try {
        arm_client_->async_cancel_goal(current_arm_goal_);
      } catch (const std::exception & ex) {
        RCLCPP_WARN(get_logger(), "Unable to cancel arm view goal: %s", ex.what());
      }
      current_arm_goal_.reset();
    }
  }

  /// Main inspection loop (runs in its own thread): for each pose, navigate
  /// there and then run the arm sequence; stop on cancel or failure.
  void execute(const std::shared_ptr<GoalHandleInspect> goal_handle)
  {
    const auto goal = goal_handle->get_goal();
    auto result = std::make_shared<InspectBox::Result>();
    result->box_id = goal->box.detection_id;

    if (!waitForServers(goal_handle)) {
      finishCancelled(goal_handle, result, "cancelled");
      return;
    }

    const auto poses = inspectionPoses(goal);
    const double timeout = goal->goal_timeout > 0.0 ? goal->goal_timeout : goal_timeout_;
    int completed = 0;

    for (std::size_t i = 0; i < poses.size(); ++i) {
      if (goal_handle->is_canceling()) {
        finishCancelled(goal_handle, result, "cancelled");
        return;
      }

      publishFeedback(
        goal_handle, "NAVIGATE", "Navigating to inspection pose",
        static_cast<int>(i), poses[i]);
      if (!navigateTo(poses[i], goal_handle, timeout)) {
        result->completed_poses = completed;
        finish(goal_handle, result, false, "navigation_failed");
        return;
      }

      rclcpp::sleep_for(
        std::chrono::duration_cast<std::chrono::milliseconds>(
          std::chrono::duration<double>(pose_reached_settle_time_)));

      publishFeedback(
        goal_handle, "INSPECT", "Running arm named-view inspection sequence",
        static_cast<int>(i), poses[i]);
      if (!runArmInspection(goal_handle, goal->box.detection_id, static_cast<int>(i))) {
        result->completed_poses = completed;
        finish(goal_handle, result, false, "arm_inspection_failed");
        return;
      }

      completed += 1;
    }

    result->completed_poses = completed;
    finish(goal_handle, result, true, "inspection_complete");
  }

  void finish(
    const std::shared_ptr<GoalHandleInspect> & goal_handle,
    const std::shared_ptr<InspectBox::Result> & result,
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
    const std::shared_ptr<GoalHandleInspect> & goal_handle,
    const std::shared_ptr<InspectBox::Result> & result,
    const std::string & reason)
  {
    active_goal_ = false;
    result->success = false;
    result->completion_reason = reason;
    publishStatus("DONE", reason);
    goal_handle->canceled(result);
  }

  void publishFeedback(
    const std::shared_ptr<GoalHandleInspect> & goal_handle,
    const std::string & state,
    const std::string & message,
    int pose_index = -1,
    const geometry_msgs::msg::PoseStamped & current_goal = geometry_msgs::msg::PoseStamped())
  {
    auto feedback = std::make_shared<InspectBox::Feedback>();
    feedback->current_state = state;
    feedback->latest_status_message = message;
    feedback->box_id = goal_handle->get_goal()->box.detection_id;
    feedback->current_pose_index = pose_index;
    feedback->current_goal = current_goal;
    goal_handle->publish_feedback(feedback);
    publishStatus(state, message);
  }

  void publishStatus(const std::string & state, const std::string & message)
  {
    std_msgs::msg::String status;
    status.data = "Inspection state: " + state + " | " + message;
    status_pub_->publish(status);
  }

  std::string navigate_action_name_;
  std::string arm_view_action_name_;
  std::string global_frame_;
  double default_long_side_{1.10};
  double default_short_side_{0.25};
  double default_standoff_distance_{0.45};
  double goal_timeout_{90.0};
  double side_view_duration_{5.0};
  double inside_view_duration_{5.0};
  double arm_velocity_scale_{0.16};
  double arm_acceleration_scale_{0.12};
  double pose_reached_settle_time_{0.5};
  bool active_goal_{false};

  GoalHandleNavigate::SharedPtr current_nav_goal_;
  GoalHandleMoveArm::SharedPtr current_arm_goal_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  rclcpp_action::Client<MoveArmView>::SharedPtr arm_client_;
  rclcpp_action::Server<InspectBox>::SharedPtr action_server_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
};

}  // namespace greenhouse_exploration

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<greenhouse_exploration::InspectNode>());
  rclcpp::shutdown();
  return 0;
}
