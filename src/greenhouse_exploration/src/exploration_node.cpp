#include "greenhouse_exploration/exploration_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <future>
#include <limits>
#include <thread>

#include "greenhouse_exploration/geometry_utils.hpp"

using namespace std::chrono_literals;

namespace greenhouse_exploration
{

ExplorationNode::ExplorationNode()
: Node("exploration_node"),
  tf_buffer_(this->get_clock()),
  tf_listener_(tf_buffer_)
{
  map_topic_ = declare_parameter<std::string>("map_topic", "/map");
  box_topic_ = declare_parameter<std::string>("box_topic", "/tracked_greenhouse_boxes");
  navigate_action_name_ =
    declare_parameter<std::string>("navigate_action_name", "navigate_to_pose");
  global_frame_ = declare_parameter<std::string>("global_frame", "map");
  robot_base_frame_ = declare_parameter<std::string>("robot_base_frame", "base_link");
  goal_timeout_ = declare_parameter<double>("goal_timeout", 90.0);
  goal_reached_radius_ = declare_parameter<double>("goal_reached_radius", 0.25);
  nav_reject_retry_limit_ = declare_parameter<int>("nav_reject_retry_limit", 8);
  nav_reject_retry_delay_ = declare_parameter<double>("nav_reject_retry_delay", 2.0);
  visited_goal_radius_ = declare_parameter<double>("visited_goal_radius", 0.6);
  post_goal_settle_time_ = declare_parameter<double>("post_goal_settle_time", 2.0);
  map_update_wait_timeout_ = declare_parameter<double>("map_update_wait_timeout", 4.0);

  map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
    map_topic_, rclcpp::QoS(1).transient_local().reliable(),
    std::bind(&ExplorationNode::mapCallback, this, std::placeholders::_1));

  boxes_sub_ = create_subscription<greenhouse_box_detector::msg::GreenhouseBoxDetectionArray>(
    box_topic_, 10, std::bind(&ExplorationNode::boxesCallback, this, std::placeholders::_1));

  status_pub_ = create_publisher<std_msgs::msg::String>("/exploration/status", 10);
  frontier_markers_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
    "/exploration/frontier_markers", 10);
  current_goal_marker_pub_ = create_publisher<visualization_msgs::msg::Marker>(
    "/exploration/current_goal_marker", 10);
  confirmed_boxes_pub_ =
    create_publisher<greenhouse_box_detector::msg::GreenhouseBoxDetectionArray>(
    "/confirmed_boxes", 10);

  nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, navigate_action_name_);

  action_server_ = rclcpp_action::create_server<ExploreUntilBoxes>(
    this,
    "/explore_until_boxes",
    std::bind(&ExplorationNode::handleGoal, this, std::placeholders::_1, std::placeholders::_2),
    std::bind(&ExplorationNode::handleCancel, this, std::placeholders::_1),
    std::bind(&ExplorationNode::handleAccepted, this, std::placeholders::_1));

  RCLCPP_INFO(get_logger(), "Exploration action server ready on /explore_until_boxes");
  RCLCPP_INFO(
    get_logger(), "Map: %s, boxes: %s, Nav2 action: %s",
    map_topic_.c_str(), box_topic_.c_str(), navigate_action_name_.c_str());
}

rclcpp_action::GoalResponse ExplorationNode::handleGoal(
  const rclcpp_action::GoalUUID &,
  std::shared_ptr<const ExploreUntilBoxes::Goal> goal)
{
  if (goal->target_box_count <= 0) {
    RCLCPP_WARN(get_logger(), "Rejecting exploration goal with non-positive target_box_count");
    return rclcpp_action::GoalResponse::REJECT;
  }

  if (active_goal_) {
    RCLCPP_WARN(get_logger(), "Rejecting exploration goal because another mission is active");
    return rclcpp_action::GoalResponse::REJECT;
  }

  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse ExplorationNode::handleCancel(
  const std::shared_ptr<GoalHandleExplore>)
{
  RCLCPP_INFO(get_logger(), "Exploration cancel requested");
  return rclcpp_action::CancelResponse::ACCEPT;
}

void ExplorationNode::handleAccepted(const std::shared_ptr<GoalHandleExplore> goal_handle)
{
  active_goal_ = true;
  std::thread{std::bind(&ExplorationNode::execute, this, goal_handle)}.detach();
}

void ExplorationNode::mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  latest_map_ = msg;
  map_version_ += 1;
}

void ExplorationNode::boxesCallback(
  const greenhouse_box_detector::msg::GreenhouseBoxDetectionArray::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  tracked_boxes_ = msg->detections;
}

void ExplorationNode::execute(const std::shared_ptr<GoalHandleExplore> goal_handle)
{
  const auto goal = goal_handle->get_goal();
  current_confidence_threshold_ = goal->confidence_threshold;

  auto result = std::make_shared<ExploreUntilBoxes::Result>();
  publishStatus("UPDATE_WORLD_MODEL", "Exploration started");

  while (rclcpp::ok() && !goal_handle->is_canceling()) {
    if (nav_client_->wait_for_action_server(2s)) {
      break;
    }

    publishFeedback(
      goal_handle, goal, "WAIT_FOR_NAV2", 0,
      "Waiting for Nav2 NavigateToPose action server");
  }

  if (goal_handle->is_canceling()) {
    finishCancelled(goal_handle, result, "cancelled");
    return;
  }

  while (rclcpp::ok()) {
    if (goal_handle->is_canceling()) {
      cancelCurrentNavGoal();
      finishCancelled(goal_handle, result, "cancelled");
      return;
    }

    auto map = getLatestMap();
    if (!map) {
      publishFeedback(goal_handle, goal, "UPDATE_WORLD_MODEL", 0, "Waiting for /map");
      rclcpp::sleep_for(500ms);
      continue;
    }
    const auto planning_map_version = getMapVersion();

    const auto robot_pose = lookupRobotPose();
    if (!robot_pose) {
      publishFeedback(goal_handle, goal, "UPDATE_WORLD_MODEL", 0, "Waiting for robot TF");
      rclcpp::sleep_for(500ms);
      continue;
    }

    const auto confirmed = confirmedBoxes(goal->confidence_threshold);
    publishConfirmedBoxes(confirmed);

    if (static_cast<int>(confirmed.size()) >= goal->target_box_count) {
      finish(goal_handle, result, true, "target_box_count_reached");
      return;
    }

    auto frontiers = frontier_detector_.detectFrontiers(*map, goal->min_frontier_size);
    publishFrontierMarkers(frontiers, map->header.frame_id);

    if (frontiers.empty() && goal->stop_when_no_frontiers) {
      finish(goal_handle, result, !confirmed.empty(), "no_frontiers_remaining");
      return;
    }

    const auto next_goal = selectGoal(frontiers, *robot_pose, *map);
    if (!next_goal) {
      finish(goal_handle, result, !confirmed.empty(), "no_reachable_frontiers");
      return;
    }

    publishFeedback(
      goal_handle, goal, "NAVIGATE", static_cast<int>(frontiers.size()),
      "Sending frontier goal to Nav2", *next_goal);
    publishGoalMarker(*next_goal);

    const auto nav_outcome = navigateTo(*next_goal, goal_handle, goal, frontiers.size());
    if (nav_outcome == NavigationOutcome::REJECTED) {
      // Nav2 can expose the action server before bt_navigator is lifecycle-active.
      // Treat early rejections as "not ready yet" so we do not blacklist good frontiers.
      consecutive_nav_rejections_ += 1;
      if (consecutive_nav_rejections_ < nav_reject_retry_limit_) {
        publishFeedback(
          goal_handle, goal, "WAIT_FOR_NAV2", static_cast<int>(frontiers.size()),
          "Nav2 rejected the goal, waiting for lifecycle activation", *next_goal);
        rclcpp::sleep_for(
          std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::duration<double>(nav_reject_retry_delay_)));
        continue;
      }

      RCLCPP_WARN(
        get_logger(),
        "Nav2 rejected %d consecutive goals; treating the current frontier as failed",
        consecutive_nav_rejections_);
    }

    if (nav_outcome == NavigationOutcome::SUCCEEDED) {
      consecutive_nav_rejections_ = 0;
      rememberVisitedGoal(next_goal->pose.position.x, next_goal->pose.position.y);
      waitForWorldModelAfterGoal(goal_handle, goal, *next_goal, planning_map_version);
    } else {
      blacklistGoal(next_goal->pose.position.x, next_goal->pose.position.y);
    }
  }

  finish(goal_handle, result, false, "node_shutdown");
}

nav_msgs::msg::OccupancyGrid::SharedPtr ExplorationNode::getLatestMap()
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  return latest_map_;
}

uint64_t ExplorationNode::getMapVersion()
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  return map_version_;
}

std::optional<geometry_msgs::msg::PoseStamped> ExplorationNode::lookupRobotPose()
{
  try {
    const auto transform = tf_buffer_.lookupTransform(
      global_frame_, robot_base_frame_, tf2::TimePointZero, 200ms);

    geometry_msgs::msg::PoseStamped pose;
    pose.header = transform.header;
    pose.pose.position.x = transform.transform.translation.x;
    pose.pose.position.y = transform.transform.translation.y;
    pose.pose.position.z = transform.transform.translation.z;
    pose.pose.orientation = transform.transform.rotation;
    return pose;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_DEBUG(get_logger(), "TF lookup failed: %s", ex.what());
    return std::nullopt;
  }
}

std::optional<geometry_msgs::msg::PoseStamped> ExplorationNode::selectGoal(
  const std::vector<FrontierCluster> & frontiers,
  const geometry_msgs::msg::PoseStamped & robot_pose,
  const nav_msgs::msg::OccupancyGrid & map)
{
  std::optional<geometry_msgs::msg::PoseStamped> best_goal;
  double best_score = -std::numeric_limits<double>::infinity();

  for (const auto & frontier : frontiers) {
    if (isBlacklisted(frontier.centroid_x, frontier.centroid_y)) {
      continue;
    }

    if (isVisited(frontier.centroid_x, frontier.centroid_y)) {
      continue;
    }

    geometry_msgs::msg::PoseStamped goal;
    goal.header.frame_id = map.header.frame_id.empty() ? global_frame_ : map.header.frame_id;
    goal.header.stamp = now();
    goal.pose.position.x = frontier.centroid_x;
    goal.pose.position.y = frontier.centroid_y;
    goal.pose.position.z = 0.0;

    const double yaw = std::atan2(
      frontier.unknown_y - frontier.centroid_y,
      frontier.unknown_x - frontier.centroid_x);
    goal.pose.orientation = quaternionFromYaw(yaw);

    const double travel_cost = distance2d(
      robot_pose.pose.position.x, robot_pose.pose.position.y,
      goal.pose.position.x, goal.pose.position.y);
    const double information_gain = static_cast<double>(frontier.cells.size());
    const double box_gain = boxGainNear(goal.pose.position.x, goal.pose.position.y);
    const double score = 2.0 * information_gain + 3.0 * box_gain - travel_cost;

    if (score > best_score) {
      best_score = score;
      best_goal = goal;
    }
  }

  return best_goal;
}

NavigationOutcome ExplorationNode::navigateTo(
  const geometry_msgs::msg::PoseStamped & pose,
  const std::shared_ptr<GoalHandleExplore> & exploration_goal,
  const std::shared_ptr<const ExploreUntilBoxes::Goal> & explore_request,
  std::size_t frontier_count)
{
  NavigateToPose::Goal nav_goal;
  nav_goal.pose = pose;

  auto send_options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
  auto goal_future = nav_client_->async_send_goal(nav_goal, send_options);
  if (goal_future.wait_for(5s) != std::future_status::ready) {
    RCLCPP_WARN(get_logger(), "Timed out while sending NavigateToPose goal");
    return NavigationOutcome::FAILED;
  }

  auto nav_goal_handle = goal_future.get();
  if (!nav_goal_handle) {
    RCLCPP_WARN(get_logger(), "Nav2 rejected the frontier goal");
    return NavigationOutcome::REJECTED;
  }

  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    current_nav_goal_ = nav_goal_handle;
  }

  std::shared_future<GoalHandleNavigate::WrappedResult> result_future;
  try {
    result_future = nav_client_->async_get_result(nav_goal_handle);
  } catch (const std::exception & ex) {
    RCLCPP_WARN(get_logger(), "Unable to track NavigateToPose result: %s", ex.what());
    std::lock_guard<std::mutex> lock(data_mutex_);
    current_nav_goal_.reset();
    return NavigationOutcome::FAILED;
  }

  const auto start = now();

  while (rclcpp::ok()) {
    if (exploration_goal->is_canceling()) {
      cancelCurrentNavGoal();
      return NavigationOutcome::FAILED;
    }

    publishFeedback(
      exploration_goal, explore_request, "NAVIGATE", static_cast<int>(frontier_count),
      "Navigating to frontier", pose);

    if (static_cast<int>(confirmedBoxes(explore_request->confidence_threshold).size()) >=
      explore_request->target_box_count)
    {
      cancelCurrentNavGoal();
      return NavigationOutcome::SUCCEEDED;
    }

    const double elapsed = (now() - start).seconds();
    if (elapsed > goal_timeout_) {
      RCLCPP_WARN(get_logger(), "Navigation goal timed out after %.1f seconds", elapsed);
      cancelCurrentNavGoal();
      return NavigationOutcome::FAILED;
    }

    if (result_future.wait_for(500ms) == std::future_status::ready) {
      GoalHandleNavigate::WrappedResult result;
      try {
        result = result_future.get();
      } catch (const std::exception & ex) {
        RCLCPP_WARN(get_logger(), "NavigateToPose result became unavailable: %s", ex.what());
        std::lock_guard<std::mutex> lock(data_mutex_);
        current_nav_goal_.reset();
        return NavigationOutcome::FAILED;
      }

      std::lock_guard<std::mutex> lock(data_mutex_);
      current_nav_goal_.reset();
      return result.code == rclcpp_action::ResultCode::SUCCEEDED ?
             NavigationOutcome::SUCCEEDED : NavigationOutcome::FAILED;
    }
  }

  return NavigationOutcome::FAILED;
}

void ExplorationNode::cancelCurrentNavGoal()
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  if (current_nav_goal_) {
    try {
      nav_client_->async_cancel_goal(current_nav_goal_);
    } catch (const std::exception & ex) {
      RCLCPP_WARN(get_logger(), "Unable to cancel NavigateToPose goal: %s", ex.what());
    }
    current_nav_goal_.reset();
  }
}

std::vector<greenhouse_box_detector::msg::GreenhouseBoxDetection>
ExplorationNode::confirmedBoxes(double confidence_threshold)
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  std::vector<greenhouse_box_detector::msg::GreenhouseBoxDetection> confirmed;
  for (const auto & box : tracked_boxes_) {
    if (box.confidence_score >= confidence_threshold) {
      confirmed.push_back(box);
    }
  }
  return confirmed;
}

double ExplorationNode::boxGainNear(double x, double y)
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  double gain = 0.0;
  for (const auto & box : tracked_boxes_) {
    const double distance = distance2d(x, y, box.center.x, box.center.y);
    if (distance < 2.0 && box.confidence_score < current_confidence_threshold_) {
      gain += (2.0 - distance);
    }
  }
  return gain;
}

void ExplorationNode::finish(
  const std::shared_ptr<GoalHandleExplore> & goal_handle,
  const std::shared_ptr<ExploreUntilBoxes::Result> & result,
  bool success,
  const std::string & reason)
{
  result->success = success;
  result->completion_reason = reason;
  result->confirmed_boxes = confirmedBoxes(current_confidence_threshold_);
  result->confirmed_box_count = static_cast<int32_t>(result->confirmed_boxes.size());
  active_goal_ = false;
  publishStatus("DONE", reason);
  goal_handle->succeed(result);
}

void ExplorationNode::finishCancelled(
  const std::shared_ptr<GoalHandleExplore> & goal_handle,
  const std::shared_ptr<ExploreUntilBoxes::Result> & result,
  const std::string & reason)
{
  result->success = false;
  result->completion_reason = reason;
  result->confirmed_boxes = confirmedBoxes(current_confidence_threshold_);
  result->confirmed_box_count = static_cast<int32_t>(result->confirmed_boxes.size());
  active_goal_ = false;
  publishStatus("DONE", reason);
  goal_handle->canceled(result);
}

void ExplorationNode::publishFeedback(
  const std::shared_ptr<GoalHandleExplore> & goal_handle,
  const std::shared_ptr<const ExploreUntilBoxes::Goal> & goal,
  const std::string & state,
  int frontier_count,
  const std::string & message,
  const geometry_msgs::msg::PoseStamped & current_goal)
{
  const auto confirmed = confirmedBoxes(goal->confidence_threshold);
  auto feedback = std::make_shared<ExploreUntilBoxes::Feedback>();
  feedback->confirmed_box_count = static_cast<int32_t>(confirmed.size());
  feedback->total_candidate_boxes = static_cast<int32_t>(candidateBoxCount());
  feedback->remaining_frontiers = frontier_count;
  feedback->current_state = state;
  feedback->current_goal = current_goal;
  feedback->explored_area = exploredArea();
  feedback->travelled_distance = 0.0f;
  feedback->latest_status_message = message;
  goal_handle->publish_feedback(feedback);
  publishStatus(state, message);
}

std::size_t ExplorationNode::candidateBoxCount()
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  return tracked_boxes_.size();
}

float ExplorationNode::exploredArea()
{
  auto map = getLatestMap();
  if (!map) {
    return 0.0f;
  }

  std::size_t known_cells = 0;
  for (const auto value : map->data) {
    if (value != kUnknown) {
      known_cells += 1;
    }
  }
  return static_cast<float>(
    static_cast<double>(known_cells) * map->info.resolution * map->info.resolution);
}

void ExplorationNode::publishStatus(const std::string & state, const std::string & message)
{
  std_msgs::msg::String msg;
  msg.data = "Exploration state: " + state + " | " + message;
  status_pub_->publish(msg);
}

void ExplorationNode::publishConfirmedBoxes(
  const std::vector<greenhouse_box_detector::msg::GreenhouseBoxDetection> & boxes)
{
  greenhouse_box_detector::msg::GreenhouseBoxDetectionArray msg;
  msg.header.frame_id = global_frame_;
  msg.header.stamp = now();
  msg.detections = boxes;
  confirmed_boxes_pub_->publish(msg);
}

void ExplorationNode::publishFrontierMarkers(
  const std::vector<FrontierCluster> & frontiers,
  const std::string & frame_id)
{
  visualization_msgs::msg::MarkerArray markers;

  visualization_msgs::msg::Marker clear;
  clear.header.frame_id = frame_id.empty() ? global_frame_ : frame_id;
  clear.header.stamp = now();
  clear.ns = "frontiers";
  clear.action = visualization_msgs::msg::Marker::DELETEALL;
  markers.markers.push_back(clear);

  int id = 0;
  for (const auto & frontier : frontiers) {
    visualization_msgs::msg::Marker marker;
    marker.header = clear.header;
    marker.ns = "frontiers";
    marker.id = id++;
    marker.type = visualization_msgs::msg::Marker::SPHERE;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.position.x = frontier.centroid_x;
    marker.pose.position.y = frontier.centroid_y;
    marker.pose.position.z = 0.05;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 0.18;
    marker.scale.y = 0.18;
    marker.scale.z = 0.18;
    marker.color.r = 0.1f;
    marker.color.g = 0.8f;
    marker.color.b = 1.0f;
    marker.color.a = 0.85f;
    markers.markers.push_back(marker);
  }

  frontier_markers_pub_->publish(markers);
}

void ExplorationNode::publishGoalMarker(const geometry_msgs::msg::PoseStamped & goal)
{
  visualization_msgs::msg::Marker marker;
  marker.header = goal.header;
  marker.header.stamp = now();
  marker.ns = "current_goal";
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::ARROW;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose = goal.pose;
  marker.scale.x = 0.45;
  marker.scale.y = 0.08;
  marker.scale.z = 0.08;
  marker.color.r = 1.0f;
  marker.color.g = 0.6f;
  marker.color.b = 0.05f;
  marker.color.a = 1.0f;
  current_goal_marker_pub_->publish(marker);
}

bool ExplorationNode::isBlacklisted(double x, double y)
{
  const auto current_time = now();
  failed_goals_.erase(
    std::remove_if(
      failed_goals_.begin(), failed_goals_.end(),
      [&](const FailedGoal & failed) {
        return (current_time - failed.failure_time).seconds() > kBlacklistTimeoutSeconds;
      }),
    failed_goals_.end());

  return std::any_of(
    failed_goals_.begin(), failed_goals_.end(),
    [&](const FailedGoal & failed) {
      return distance2d(x, y, failed.x, failed.y) < kBlacklistRadius;
    });
}

bool ExplorationNode::isVisited(double x, double y)
{
  const auto current_time = now();
  visited_goals_.erase(
    std::remove_if(
      visited_goals_.begin(), visited_goals_.end(),
      [&](const VisitedGoal & visited) {
        return (current_time - visited.visited_time).seconds() > kVisitedGoalTimeoutSeconds;
      }),
    visited_goals_.end());

  return std::any_of(
    visited_goals_.begin(), visited_goals_.end(),
    [&](const VisitedGoal & visited) {
      return distance2d(x, y, visited.x, visited.y) < visited_goal_radius_;
    });
}

void ExplorationNode::blacklistGoal(double x, double y)
{
  FailedGoal failed;
  failed.x = x;
  failed.y = y;
  failed.failure_time = now();
  failed_goals_.push_back(failed);
  RCLCPP_WARN(get_logger(), "Blacklisted failed frontier goal at %.2f, %.2f", x, y);
}

void ExplorationNode::rememberVisitedGoal(double x, double y)
{
  VisitedGoal visited;
  visited.x = x;
  visited.y = y;
  visited.visited_time = now();
  visited_goals_.push_back(visited);
  RCLCPP_INFO(get_logger(), "Marked reached frontier goal at %.2f, %.2f as visited", x, y);
}

void ExplorationNode::waitForWorldModelAfterGoal(
  const std::shared_ptr<GoalHandleExplore> & goal_handle,
  const std::shared_ptr<const ExploreUntilBoxes::Goal> & goal,
  const geometry_msgs::msg::PoseStamped & reached_goal,
  uint64_t previous_map_version)
{
  const auto settle_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::duration<double>(post_goal_settle_time_));
  const auto wait_timeout = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::duration<double>(map_update_wait_timeout_));

  publishFeedback(
    goal_handle, goal, "UPDATE_WORLD_MODEL", 0,
    "Reached frontier, waiting for SLAM map update", reached_goal);

  rclcpp::sleep_for(settle_duration);

  const auto wait_start = std::chrono::steady_clock::now();
  while (rclcpp::ok() && !goal_handle->is_canceling()) {
    if (getMapVersion() > previous_map_version) {
      return;
    }

    if (std::chrono::steady_clock::now() - wait_start > wait_timeout) {
      RCLCPP_WARN(
        get_logger(),
        "No fresh /map message arrived %.1f seconds after reaching the frontier",
        map_update_wait_timeout_);
      return;
    }

    rclcpp::sleep_for(250ms);
  }
}

}  // namespace greenhouse_exploration
