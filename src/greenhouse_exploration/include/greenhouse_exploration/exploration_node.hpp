#ifndef GREENHOUSE_EXPLORATION__EXPLORATION_NODE_HPP_
#define GREENHOUSE_EXPLORATION__EXPLORATION_NODE_HPP_

#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "greenhouse_box_detector/msg/greenhouse_box_detection_array.hpp"
#include "greenhouse_exploration/action/explore_until_boxes.hpp"
#include "greenhouse_exploration/frontier_detector.hpp"
#include "greenhouse_exploration/types.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace greenhouse_exploration
{

/// Explores an unknown greenhouse until enough flower boxes are found or nothing is left to see.
///
/// It repeats the same round: find the borders of the known map, pick the best one, let Nav2
/// drive there and wait for SLAM to update the map.
class ExplorationNode : public rclcpp::Node
{
public:
  using ExploreUntilBoxes = greenhouse_exploration::action::ExploreUntilBoxes;
  using GoalHandleExplore = rclcpp_action::ServerGoalHandle<ExploreUntilBoxes>;
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandleNavigate = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  ExplorationNode();

// Action server callback

private:
  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const ExploreUntilBoxes::Goal> goal);
  rclcpp_action::CancelResponse handleCancel(const std::shared_ptr<GoalHandleExplore> goal);
  void handleAccepted(const std::shared_ptr<GoalHandleExplore> goal_handle);

  void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
  void boxesCallback(
    const greenhouse_box_detector::msg::GreenhouseBoxDetectionArray::SharedPtr msg);
  /// The exploration itself. Runs in its own thread until it is done or cancelled.
  void execute(const std::shared_ptr<GoalHandleExplore> goal_handle);

  nav_msgs::msg::OccupancyGrid::SharedPtr getLatestMap();
  uint64_t getMapVersion();
  std::optional<geometry_msgs::msg::PoseStamped> lookupRobotPose();

  /// Picks the border with the best score: large, close to the robot, and near a possible box
  /// that still needs a better look. The robot will face the unknown side.
  std::optional<geometry_msgs::msg::PoseStamped> selectGoal(
    const std::vector<FrontierCluster> & frontiers,
    const geometry_msgs::msg::PoseStamped & robot_pose,
    const nav_msgs::msg::OccupancyGrid & map);
  /// Sends one goal to Nav2 and waits for the result.
  NavigationOutcome navigateTo(
    const geometry_msgs::msg::PoseStamped & pose,
    const std::shared_ptr<GoalHandleExplore> & exploration_goal,
    const std::shared_ptr<const ExploreUntilBoxes::Goal> & explore_request,
    std::size_t frontier_count);
  void cancelCurrentNavGoal();

  std::vector<greenhouse_box_detector::msg::GreenhouseBoxDetection> confirmedBoxes(
    double confidence_threshold);
  /// Bonus for places within 2 m of boxes that are not confirmed yet.
  double boxGainNear(double x, double y);
  void finish(
    const std::shared_ptr<GoalHandleExplore> & goal_handle,
    const std::shared_ptr<ExploreUntilBoxes::Result> & result,
    bool success,
    const std::string & reason);
  void finishCancelled(
    const std::shared_ptr<GoalHandleExplore> & goal_handle,
    const std::shared_ptr<ExploreUntilBoxes::Result> & result,
    const std::string & reason);

  void publishFeedback(
    const std::shared_ptr<GoalHandleExplore> & goal_handle,
    const std::shared_ptr<const ExploreUntilBoxes::Goal> & goal,
    const std::string & state,
    int frontier_count,
    const std::string & message,
    const geometry_msgs::msg::PoseStamped & current_goal = geometry_msgs::msg::PoseStamped());
  std::size_t candidateBoxCount();
  float exploredArea();
  void publishStatus(const std::string & state, const std::string & message);
  void publishConfirmedBoxes(
    const std::vector<greenhouse_box_detector::msg::GreenhouseBoxDetection> & boxes);
  void publishFrontierMarkers(
    const std::vector<FrontierCluster> & frontiers,
    const std::string & frame_id);
  void publishGoalMarker(const geometry_msgs::msg::PoseStamped & goal);

  /// Places Nav2 could not reach are avoided for a while, and so are places just visited.
  bool isBlacklisted(double x, double y);
  bool isVisited(double x, double y);
  void blacklistGoal(double x, double y);
  void rememberVisitedGoal(double x, double y);
  /// Gives SLAM time to add what the robot sees from its new position.
  void waitForWorldModelAfterGoal(
    const std::shared_ptr<GoalHandleExplore> & goal_handle,
    const std::shared_ptr<const ExploreUntilBoxes::Goal> & goal,
    const geometry_msgs::msg::PoseStamped & reached_goal,
    uint64_t previous_map_version);

  std::string map_topic_;
  std::string box_topic_;
  std::string navigate_action_name_;
  std::string global_frame_;
  std::string robot_base_frame_;
  double goal_timeout_{90.0};
  double goal_reached_radius_{0.25};
  int nav_reject_retry_limit_{8};
  double nav_reject_retry_delay_{2.0};
  double visited_goal_radius_{0.6};
  double post_goal_settle_time_{2.0};
  double map_update_wait_timeout_{4.0};
  int consecutive_nav_rejections_{0};
  double current_confidence_threshold_{0.75};
  bool active_goal_{false};

  std::mutex data_mutex_;
  nav_msgs::msg::OccupancyGrid::SharedPtr latest_map_;
  uint64_t map_version_{0};
  std::vector<greenhouse_box_detector::msg::GreenhouseBoxDetection> tracked_boxes_;
  std::vector<FailedGoal> failed_goals_;
  std::vector<VisitedGoal> visited_goals_;
  GoalHandleNavigate::SharedPtr current_nav_goal_;

  FrontierDetector frontier_detector_;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<greenhouse_box_detector::msg::GreenhouseBoxDetectionArray>::SharedPtr
    boxes_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr frontier_markers_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr current_goal_marker_pub_;
  rclcpp::Publisher<greenhouse_box_detector::msg::GreenhouseBoxDetectionArray>::SharedPtr
    confirmed_boxes_pub_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  rclcpp_action::Server<ExploreUntilBoxes>::SharedPtr action_server_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
};

}  // namespace greenhouse_exploration

#endif  // GREENHOUSE_EXPLORATION__EXPLORATION_NODE_HPP_
