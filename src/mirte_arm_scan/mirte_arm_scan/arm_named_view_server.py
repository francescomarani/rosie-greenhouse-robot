"""Arm named-view action server.

Serves /arm_scan/move_view: moves the MIRTE arm to a named pose
(safe_pose, side_view, inside_view) through MoveIt, then waits for it to
settle. Used by the inspect node during autonomous box inspection.
"""

from __future__ import annotations

import threading
import time

import rclpy
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState

from mirte_arm_scan_interfaces.action import MoveArmView

JOINT_NAMES = ("shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_joint")


class ArmNamedViewServer(Node):
    """Action server that drives the arm to one of three named poses."""

    def __init__(self) -> None:
        super().__init__("arm_named_view_server")
        self._callback_group = ReentrantCallbackGroup()

        self.declare_parameter("action_name", "/arm_scan/move_view")
        self.declare_parameter("move_action_name", "/move_action")
        self.declare_parameter("joint_state_topic", "/joint_states")
        self.declare_parameter("safe_pose", [0.0, 1.4, -1.2, -1.4])
        self.declare_parameter("side_view_pose", [0.0, -0.6, -1.2, 0.0])
        self.declare_parameter("inside_view_pose", [0.0, -0.6, -0.2, -1.4])
        self.declare_parameter("joint_tolerance", 0.03)
        self.declare_parameter("allowed_planning_time", 6.0)
        self.declare_parameter("planning_pipeline_id", "pilz_industrial_motion_planner")
        self.declare_parameter("planner_id", "PTP")
        self.declare_parameter("velocity_scale", 0.08)
        self.declare_parameter("acceleration_scale", 0.08)
        self.declare_parameter("min_velocity_scale", 0.02)
        self.declare_parameter("max_velocity_scale", 0.25)
        self.declare_parameter("min_acceleration_scale", 0.02)
        self.declare_parameter("max_acceleration_scale", 0.25)
        self.declare_parameter("settle_sec", 0.8)
        self.declare_parameter("stable_velocity_threshold", -1.0)
        self.declare_parameter("stable_position_delta", 0.004)
        self.declare_parameter("stable_hold_sec", 0.5)
        self.declare_parameter("max_stabilize_sec", 12.0)

        self._poses = {
            "safe_pose": self._pose_parameter("safe_pose"),
            "side_view": self._pose_parameter("side_view_pose"),
            "inside_view": self._pose_parameter("inside_view_pose"),
        }

        self._state_lock = threading.Lock()
        self._goal_lock = threading.Lock()
        self._last_joint_state: JointState | None = None
        self._active_move_goal = None

        self._move_group = ActionClient(
            self,
            MoveGroup,
            str(self.get_parameter("move_action_name").value),
            callback_group=self._callback_group,
        )

        self.create_subscription(
            JointState,
            str(self.get_parameter("joint_state_topic").value),
            self._joint_state_callback,
            10,
            callback_group=self._callback_group,
        )

        action_name = str(self.get_parameter("action_name").value)
        self._action_server = ActionServer(
            self,
            MoveArmView,
            action_name,
            execute_callback=self._execute_callback,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=self._callback_group,
        )
        self.get_logger().info(f"Arm named-view action server ready on {action_name}")

    def _pose_parameter(self, name: str) -> tuple[float, float, float, float]:
        values = tuple(float(v) for v in self.get_parameter(name).value)
        if len(values) != len(JOINT_NAMES):
            raise ValueError(f"{name} must contain four joint values")
        return values

    def _goal_callback(self, goal_request: MoveArmView.Goal) -> GoalResponse:
        """Reject goals whose view name is not one of the three known poses."""
        if goal_request.view_name not in self._poses:
            self.get_logger().error(f"Unknown view: {goal_request.view_name}")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _cancel_callback(self, _goal_handle) -> CancelResponse:
        self._cancel_active_move_goal()
        return CancelResponse.ACCEPT

    def _joint_state_callback(self, msg: JointState) -> None:
        with self._state_lock:
            self._last_joint_state = msg

    def _execute_callback(self, goal_handle) -> MoveArmView.Result:
        """Plan and run the move to the requested view, then wait for it to settle.

        Succeeds only after MoveIt succeeds and the arm has stabilized. Aborts
        if another move is already running (one goal at a time).
        """
        goal = goal_handle.request
        target_view = goal.view_name
        target_pose = self._poses[target_view]
        result = MoveArmView.Result()
        result.success = False
        result.reached_view = ""
        result.moveit_error_code = MoveItErrorCodes.FAILURE
        result.completion_reason = "not_started"

        if not self._goal_lock.acquire(blocking=False):
            result.completion_reason = "busy"
            goal_handle.abort()
            return result

        try:
            self._publish_feedback(
                goal_handle, "PLANNING", f"Planning path to {target_view}", target_view
            )
            velocity_scale = self._scale(
                float(goal.velocity_scale),
                default_name="velocity_scale",
                min_name="min_velocity_scale",
                max_name="max_velocity_scale",
            )
            acceleration_scale = self._scale(
                float(goal.acceleration_scale),
                default_name="acceleration_scale",
                min_name="min_acceleration_scale",
                max_name="max_acceleration_scale",
            )

            moveit_error_code = self._send_joint_goal(
                target_pose, velocity_scale, acceleration_scale
            )
            result.moveit_error_code = moveit_error_code
            if moveit_error_code != MoveItErrorCodes.SUCCESS:
                result.completion_reason = f"moveit_failed:{moveit_error_code}"
                goal_handle.abort()
                return result

            self._publish_feedback(
                goal_handle, "STABILIZING", f"Waiting for {target_view} to settle", target_view
            )
            self._wait_for_target_settle(target_pose)

            result.success = True
            result.reached_view = target_view
            result.completion_reason = "reached"
            self._publish_feedback(goal_handle, "DONE", f"{target_view} reached", target_view)
            goal_handle.succeed()
            return result
        except Exception as exc:
            result.success = False
            result.completion_reason = str(exc)
            self.get_logger().error(result.completion_reason)
            goal_handle.abort()
            return result
        finally:
            self._goal_lock.release()

    def _publish_feedback(self, goal_handle, state: str, message: str, target_view: str) -> None:
        feedback = MoveArmView.Feedback()
        feedback.current_state = state
        feedback.latest_status_message = message
        feedback.target_view = target_view
        goal_handle.publish_feedback(feedback)

    def _send_joint_goal(
        self,
        joints: tuple[float, float, float, float],
        velocity_scale: float,
        acceleration_scale: float,
    ) -> int:
        """Send a Pilz PTP joint goal for the four arm joints to MoveIt.

        Returns the MoveItErrorCodes value. Raises if MoveIt is unavailable.
        """
        if not self._move_group.wait_for_server(timeout_sec=30.0):
            raise RuntimeError("MoveIt /move_action server is not available")

        goal = MoveGroup.Goal()
        goal.request.group_name = "mirte_arm"
        pipeline_id = str(self.get_parameter("planning_pipeline_id").value).strip()
        planner_id = str(self.get_parameter("planner_id").value).strip()
        if pipeline_id:
            goal.request.pipeline_id = pipeline_id
        if planner_id:
            goal.request.planner_id = planner_id
        goal.request.allowed_planning_time = float(
            self.get_parameter("allowed_planning_time").value
        )
        goal.request.num_planning_attempts = 1
        goal.request.max_velocity_scaling_factor = velocity_scale
        goal.request.max_acceleration_scaling_factor = acceleration_scale
        goal.request.start_state.is_diff = True

        tolerance = float(self.get_parameter("joint_tolerance").value)
        constraints = Constraints()
        constraints.name = "arm_named_view_joint_goal"
        for name, value in zip(JOINT_NAMES, joints):
            joint_constraint = JointConstraint()
            joint_constraint.joint_name = name
            joint_constraint.position = value
            joint_constraint.tolerance_above = tolerance
            joint_constraint.tolerance_below = tolerance
            joint_constraint.weight = 1.0
            constraints.joint_constraints.append(joint_constraint)
        goal.request.goal_constraints.append(constraints)

        goal.planning_options.replan = True
        goal.planning_options.replan_attempts = 1
        goal.planning_options.replan_delay = 0.1

        send_future = self._move_group.send_goal_async(goal)
        move_goal_handle = self._wait_future(send_future, 35.0)
        if move_goal_handle is None or not move_goal_handle.accepted:
            raise RuntimeError("MoveIt rejected the named-view joint goal")

        with self._state_lock:
            self._active_move_goal = move_goal_handle

        try:
            result_future = move_goal_handle.get_result_async()
            return self._wait_future(result_future, 120.0).result.error_code.val
        finally:
            with self._state_lock:
                if self._active_move_goal is move_goal_handle:
                    self._active_move_goal = None

    def _cancel_active_move_goal(self) -> bool:
        """Cancel the in-flight MoveIt goal, if any."""
        with self._state_lock:
            move_goal_handle = self._active_move_goal
        if move_goal_handle is None:
            return False
        cancel_future = move_goal_handle.cancel_goal_async()
        self._wait_future(cancel_future, 5.0)
        return True

    def _wait_future(self, future, timeout_sec: float):
        """Block on a ROS future, raising on timeout."""
        event = threading.Event()
        future.add_done_callback(lambda _: event.set())
        if not event.wait(timeout_sec):
            raise RuntimeError("timed out waiting for ROS action response")
        return future.result()

    def _wait_for_target_settle(self, target_joints: tuple[float, float, float, float]) -> None:
        """Block until the joints stop moving near the target, or until timeout.

        Checks position deltas, not velocity: Gazebo can report nonzero joint
        velocities even when the arm has visually stopped.
        """
        settle_sec = float(self.get_parameter("settle_sec").value)
        velocity_threshold = float(self.get_parameter("stable_velocity_threshold").value)
        position_delta_threshold = float(self.get_parameter("stable_position_delta").value)
        stable_hold_sec = float(self.get_parameter("stable_hold_sec").value)
        max_stabilize_sec = float(self.get_parameter("max_stabilize_sec").value)
        target_tolerance = (
            float(self.get_parameter("joint_tolerance").value) + position_delta_threshold
        )

        start = time.monotonic()
        min_deadline = start + settle_sec
        deadline = start + max(settle_sec, max_stabilize_sec)
        last_positions: dict[str, float] | None = None
        stable_since: float | None = None

        while time.monotonic() < deadline and rclpy.ok():
            with self._state_lock:
                msg = self._last_joint_state

            if msg is None or not all(name in msg.name for name in JOINT_NAMES):
                time.sleep(0.05)
                continue

            positions = dict(zip(msg.name, msg.position))
            velocities = (
                dict(zip(msg.name, msg.velocity)) if len(msg.velocity) == len(msg.name) else {}
            )
            now = time.monotonic()

            if last_positions is None:
                last_positions = positions
                time.sleep(0.05)
                continue

            max_position_delta = max(
                abs(positions[name] - last_positions.get(name, positions[name]))
                for name in JOINT_NAMES
            )
            max_velocity = (
                max(abs(velocities.get(name, 0.0)) for name in JOINT_NAMES) if velocities else 0.0
            )
            target_error = max(
                abs(positions[name] - target_joints[index])
                for index, name in enumerate(JOINT_NAMES)
            )
            # A negative stable_velocity_threshold disables the velocity check.
            stable = (
                now >= min_deadline
                and max_position_delta <= position_delta_threshold
                and (velocity_threshold < 0.0 or max_velocity <= velocity_threshold)
                and target_error <= target_tolerance
            )

            if stable:
                if stable_since is None:
                    stable_since = now
                if now - stable_since >= stable_hold_sec:
                    return
            else:
                stable_since = None

            last_positions = positions
            time.sleep(0.05)

        self.get_logger().warn(
            "joint stability timeout reached; continuing after %.1f s" % (time.monotonic() - start)
        )

    def _scale(self, requested: float, *, default_name: str, min_name: str, max_name: str) -> float:
        """Clamp the requested scale into [min, max], using the default if <= 0."""
        default = float(self.get_parameter(default_name).value)
        lower = float(self.get_parameter(min_name).value)
        upper = float(self.get_parameter(max_name).value)
        value = default if requested <= 0.0 else requested
        return max(lower, min(upper, value))


def main() -> None:
    rclpy.init()
    node = ArmNamedViewServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
