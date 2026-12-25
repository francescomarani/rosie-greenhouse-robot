// The state machine decides what the robot does.
//
//   IDLE -> MAPPING -> PATROLLING        the normal mission
//   TELEOP, INSPECT_ONE, ESTOP           a person takes over from the web page
//
// It does not drive or move the arm itself: it starts and cancels the exploration,
// patrol and inspection actions.

#include <algorithm>
#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "greenhouse_box_detector/msg/greenhouse_box_detection_array.hpp"
#include "greenhouse_exploration/action/explore_until_boxes.hpp"
#include "greenhouse_exploration/action/inspect_box.hpp"
#include "greenhouse_exploration/action/patrol_boxes.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

namespace greenhouse_state_machine
{
namespace
{
constexpr int kTargetBoxCount = 10;
constexpr float kConfidenceThreshold = 0.8F;
constexpr float kMinFrontierSize = 5.0F;
constexpr float kStandoffDistance = 0.45F;  // [m]
constexpr float kInspectTimeout = 90.0F;  // [s]
constexpr int kLogPeriod = 2000;  // [ms]
}  // namespace

class FSMNode : public rclcpp::Node
{
  using ExploreUntilBoxes = greenhouse_exploration::action::ExploreUntilBoxes;
  using PatrolBoxes = greenhouse_exploration::action::PatrolBoxes;
  using InspectBox = greenhouse_exploration::action::InspectBox;
  using ResultCode = rclcpp_action::ResultCode;

  // An action we can start and cancel.
  template<typename ActionT>
  struct Mission
  {
    using GoalHandle = rclcpp_action::ClientGoalHandle<ActionT>;

    std::string name;
    typename rclcpp_action::Client<ActionT>::SharedPtr client;
    typename GoalHandle::SharedPtr handle;
    bool active{false};  // goal sent and not finished or cancelled
    uint32_t goals_sent{0};  // tells the answers of an older goal from the current one
  };

public:
  FSMNode()
  : Node("fsm_node")
  {
    // The web page changes the mode with these parameters.
    declare_parameter("START", false);
    declare_parameter("teleop", false);
    declare_parameter("inspect_plant", false);

    mode_pub_ = create_publisher<std_msgs::msg::String>("/fsm/mode", 10);
    boxes_sub_ = create_subscription<greenhouse_box_detector::msg::GreenhouseBoxDetectionArray>(
      "/tracked_greenhouse_boxes", 10,
      [this](const greenhouse_box_detector::msg::GreenhouseBoxDetectionArray::SharedPtr msg) {
        boxes_ = msg->detections;
      });
    estop_sub_ = create_subscription<std_msgs::msg::Int32>(
      "/e_stop", 1,
      [this](const std_msgs::msg::Int32::SharedPtr msg) {estop_ = msg->data == 1;});
    inspect_id_sub_ = create_subscription<std_msgs::msg::Int32>(
      "/indicative_box_id", 2,
      [this](const std_msgs::msg::Int32::SharedPtr msg) {requested_box_id_ = msg->data;});

    exploration_.name = "Exploration";
    exploration_.client =
      rclcpp_action::create_client<ExploreUntilBoxes>(this, "/explore_until_boxes");
    patrol_.name = "Patrol";
    patrol_.client = rclcpp_action::create_client<PatrolBoxes>(this, "/patrol_boxes");
    inspection_.name = "Inspection";
    inspection_.client = rclcpp_action::create_client<InspectBox>(this, "/inspect_box");

    timer_ = create_wall_timer(200ms, [this]() {update();});
    RCLCPP_INFO(get_logger(), "State machine started.");
  }

private:
  enum class State
  {
    IDLE,
    MAPPING,
    PATROLLING,
    PATROL_DONE,
    TELEOP,
    INSPECT_ONE,
    ESTOP
  };

  void update()
  {
    applyRequests();

    switch (state_) {
      case State::IDLE:
        publishMode("Idle");
        if (get_parameter("START").as_bool()) {
          state_ = State::MAPPING;
        }
        break;
      case State::MAPPING:
        publishMode("Mapping");
        runMapping();
        break;
      case State::PATROLLING:
        publishMode("Patrolling; Box " + std::to_string(current_patrol_box_id_));
        runPatrol();
        break;
      case State::PATROL_DONE:
        break;  // wait for the person at the web page
      case State::TELEOP:
        publishMode("Manual Control");
        cancelEverything();
        break;
      case State::INSPECT_ONE:
        runInspectOne();
        break;
      case State::ESTOP:
        publishMode("EMERGENCY STOP");
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), kLogPeriod, "Emergency stop activated!");
        cancelEverything();
        set_parameter(rclcpp::Parameter("START", false));
        mapping_done_ = false;
        break;
    }
  }

  // Changes state when the person asks for it. Driving by hand wins over a single inspection,
  // and the emergency stop goes last, so it wins over everything.
  void applyRequests()
  {
    const bool teleop = get_parameter("teleop").as_bool();
    const bool inspect_one = get_parameter("inspect_plant").as_bool();

    if (teleop) {
      state_ = State::TELEOP;
    } else if (state_ == State::TELEOP) {
      set_parameter(rclcpp::Parameter("START", false));
      state_ = State::IDLE;
    }

    if (inspect_one && !teleop) {
      state_ = State::INSPECT_ONE;
    } else if (state_ == State::INSPECT_ONE) {
      cancel(inspection_);
      state_ = State::PATROLLING;
    }

    if (estop_) {
      state_ = State::ESTOP;
    } else if (state_ == State::ESTOP) {
      state_ = State::IDLE;
    }
  }

  void runMapping()
  {
    if (mapping_done_) {
      state_ = State::PATROLLING;
      return;
    }
    if (exploration_.active || !serverReady(exploration_, 5s)) {
      return;
    }

    ExploreUntilBoxes::Goal goal;
    goal.target_box_count = kTargetBoxCount;
    goal.confidence_threshold = kConfidenceThreshold;
    goal.min_frontier_size = kMinFrontierSize;
    goal.stop_when_no_frontiers = true;

    start(
      exploration_, goal,
      [this](const ExploreUntilBoxes::Feedback & feedback) {
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), kLogPeriod, "Exploration state: %s",
          feedback.current_state.c_str());
      },
      [this](ResultCode code) {
        // Without a single box there is nothing to patrol, so explore again.
        if (code == ResultCode::SUCCEEDED && !boxes_.empty()) {
          mapping_done_ = true;
        }
      });
  }

  void runPatrol()
  {
    if (boxes_.empty()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "No boxes detected yet.");
      return;
    }
    if (patrol_.active || !serverReady(patrol_, 2s)) {
      return;
    }

    PatrolBoxes::Goal goal;
    goal.target_box_count = static_cast<int>(boxes_.size());
    goal.confidence_threshold = kConfidenceThreshold;
    goal.max_cycles = 0;  // patrol until somebody stops it

    start(
      patrol_, goal,
      [this](const PatrolBoxes::Feedback & feedback) {
        current_patrol_box_id_ = feedback.current_box_id;
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), kLogPeriod, "Patrol: %s | box=%u | state=%s",
          feedback.latest_status_message.c_str(), feedback.current_box_id,
          feedback.current_state.c_str());
      },
      [this](ResultCode code) {
        if (state_ == State::PATROLLING) {
          state_ = code == ResultCode::SUCCEEDED ? State::PATROL_DONE : State::MAPPING;
        }
      });
  }

  // Inspects the one box that the person picked on the web page.
  void runInspectOne()
  {
    if (requested_box_id_ < 0) {
      RCLCPP_WARN(get_logger(), "No inspection ID received yet");
      return;
    }
    publishMode("Indicative Control: Inspecting Box " + std::to_string(requested_box_id_));
    cancel(patrol_);
    cancel(exploration_);

    if (inspection_.active || !serverReady(inspection_, 2s)) {
      return;
    }

    const auto box = std::find_if(
      boxes_.begin(), boxes_.end(), [this](const auto & candidate) {
        return static_cast<int>(candidate.detection_id) == requested_box_id_;
      });
    if (box == boxes_.end()) {
      RCLCPP_WARN(get_logger(), "Requested box ID %d not found", requested_box_id_);
      return;
    }

    InspectBox::Goal goal;
    goal.box = *box;
    goal.standoff_distance = kStandoffDistance;
    goal.goal_timeout = kInspectTimeout;

    start(
      inspection_, goal,
      [this](const InspectBox::Feedback & feedback) {
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), kLogPeriod, "Inspection state: %s | pose=%d",
          feedback.current_state.c_str(), feedback.current_pose_index);
      },
      [this](ResultCode code) {
        if (state_ == State::INSPECT_ONE) {
          state_ = code == ResultCode::SUCCEEDED ? State::PATROLLING : State::IDLE;
        }
        set_parameter(rclcpp::Parameter("inspect_plant", false));
      });
  }

  template<typename ActionT>
  bool serverReady(const Mission<ActionT> & mission, std::chrono::seconds timeout)
  {
    if (mission.client->wait_for_action_server(timeout)) {
      return true;
    }
    RCLCPP_WARN(get_logger(), "%s action server not available", mission.name.c_str());
    return false;
  }

  template<typename ActionT, typename FeedbackT, typename ResultT>
  void start(
    Mission<ActionT> & mission, const typename ActionT::Goal & goal,
    FeedbackT on_feedback, ResultT on_result)
  {
    using GoalHandle = typename Mission<ActionT>::GoalHandle;
    typename rclcpp_action::Client<ActionT>::SendGoalOptions options;

    const uint32_t goal_number = ++mission.goals_sent;

    options.goal_response_callback =
      [this, &mission, goal_number](typename GoalHandle::SharedPtr handle) {
        if (goal_number != mission.goals_sent) {
          return;
        }
        mission.handle = handle;
        mission.active = handle != nullptr;
        if (handle) {
          RCLCPP_INFO(get_logger(), "%s goal accepted", mission.name.c_str());
        } else {
          RCLCPP_ERROR(get_logger(), "%s goal rejected", mission.name.c_str());
        }
      };
    options.feedback_callback =
      [on_feedback](
      typename GoalHandle::SharedPtr, const std::shared_ptr<const typename ActionT::Feedback> msg) {
        on_feedback(*msg);
      };
    options.result_callback =
      [this, &mission, goal_number, on_result](const typename GoalHandle::WrappedResult & result) {
        if (goal_number != mission.goals_sent) {
          return;  // a newer goal replaced this one
        }
        mission.handle.reset();
        mission.active = false;
        logResult(mission.name, result.code);
        on_result(result.code);
      };

    mission.active = true;
    mission.client->async_send_goal(goal, options);
    RCLCPP_INFO(get_logger(), "%s goal sent", mission.name.c_str());
  }

  template<typename ActionT>
  void cancel(Mission<ActionT> & mission)
  {
    if (!mission.handle) {
      return;
    }
    try {
      mission.client->async_cancel_goal(mission.handle);
      RCLCPP_WARN(get_logger(), "%s goal canceled", mission.name.c_str());
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "Failed to cancel %s: %s", mission.name.c_str(), e.what());
    }
    mission.handle.reset();
    mission.active = false;
  }

  void cancelEverything()
  {
    cancel(patrol_);
    cancel(exploration_);
    cancel(inspection_);
  }

  void logResult(const std::string & name, ResultCode code)
  {
    switch (code) {
      case ResultCode::SUCCEEDED:
        RCLCPP_INFO(get_logger(), "%s succeeded", name.c_str());
        break;
      case ResultCode::CANCELED:
        RCLCPP_WARN(get_logger(), "%s canceled", name.c_str());
        break;
      default:
        RCLCPP_ERROR(get_logger(), "%s aborted", name.c_str());
        break;
    }
  }

  void publishMode(const std::string & mode)
  {
    std_msgs::msg::String msg;
    msg.data = mode;
    mode_pub_->publish(msg);
  }

  State state_{State::IDLE};
  bool estop_{false};
  bool mapping_done_{false};
  int requested_box_id_{-1};
  uint32_t current_patrol_box_id_{0};
  std::vector<greenhouse_box_detector::msg::GreenhouseBoxDetection> boxes_;

  Mission<ExploreUntilBoxes> exploration_;
  Mission<PatrolBoxes> patrol_;
  Mission<InspectBox> inspection_;

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mode_pub_;
  rclcpp::Subscription<greenhouse_box_detector::msg::GreenhouseBoxDetectionArray>::SharedPtr
    boxes_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr estop_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr inspect_id_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace greenhouse_state_machine

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<greenhouse_state_machine::FSMNode>());
  rclcpp::shutdown();
  return 0;
}
