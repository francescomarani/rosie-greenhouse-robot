"""Runs the state machine against stand-in action servers that take one goal at a time."""

import os
import subprocess
import threading
import time

import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from rcl_interfaces.srv import SetParameters
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Int32

from greenhouse_box_detector.msg import GreenhouseBoxDetection, GreenhouseBoxDetectionArray
from greenhouse_exploration.action import ExploreUntilBoxes, InspectBox, PatrolBoxes

TIMEOUT = 8.0  # [s]


class Server:
    """An action server whose goals run until the test finishes them or they are cancelled."""

    def __init__(self, node, action_type, name):
        self.goals = 0
        self.cancels = 0
        self.rejections_left = 0
        self.active = False
        self.succeed_now = False
        self.action_type = action_type
        ActionServer(
            node,
            action_type,
            name,
            self.execute,
            goal_callback=self.accept,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup(),
        )

    def accept(self, _goal):
        if self.rejections_left or self.active:
            self.rejections_left = max(0, self.rejections_left - 1)
            return GoalResponse.REJECT
        self.goals += 1
        self.active = True
        return GoalResponse.ACCEPT

    def execute(self, handle):
        while rclpy.ok():
            if handle.is_cancel_requested:
                self.cancels += 1
                self.active = False
                handle.canceled()
                break
            if self.succeed_now:
                self.succeed_now = False
                self.active = False
                handle.succeed()
                break
            time.sleep(0.02)
        return self.action_type.Result()


class Harness(Node):
    def __init__(self):
        super().__init__("state_machine_test")
        self.explore = Server(self, ExploreUntilBoxes, "/explore_until_boxes")
        self.patrol = Server(self, PatrolBoxes, "/patrol_boxes")
        self.inspect = Server(self, InspectBox, "/inspect_box")
        self.boxes = self.create_publisher(
            GreenhouseBoxDetectionArray, "/tracked_greenhouse_boxes", 10
        )
        self.estop = self.create_publisher(Int32, "/e_stop", 10)
        self.box_id = self.create_publisher(Int32, "/indicative_box_id", 10)
        self.parameters = self.create_client(SetParameters, "/fsm_node/set_parameters")

    def set_mode(self, name, value):
        request = SetParameters.Request(
            parameters=[Parameter(name, value=value).to_parameter_msg()]
        )
        future = self.parameters.call_async(request)
        wait_for(future.done)

    def start_patrol(self):
        self.boxes.publish(
            GreenhouseBoxDetectionArray(detections=[GreenhouseBoxDetection(detection_id=1)])
        )
        self.set_mode("START", True)
        wait_for(lambda: self.explore.goals == 1)
        self.explore.succeed_now = True
        wait_for(lambda: self.patrol.active)

    def inspect_box(self):
        self.box_id.publish(Int32(data=1))
        time.sleep(0.5)
        self.set_mode("inspect_plant", True)
        wait_for(lambda: self.inspect.active and not self.patrol.active)


def wait_for(condition):
    end = time.monotonic() + TIMEOUT
    while not condition():
        assert time.monotonic() < end, "timed out"
        time.sleep(0.02)


@pytest.fixture
def harness():
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    os.environ.setdefault("ROS_DOMAIN_ID", str(os.getpid() % 100 + 1))
    rclpy.init()
    node = Harness()
    executor = MultiThreadedExecutor(8)
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    binary = os.path.join(
        get_package_prefix("greenhouse_state_machine"),
        "lib",
        "greenhouse_state_machine",
        "fsm_node",
    )
    state_machine = subprocess.Popen([binary])
    assert node.parameters.wait_for_service(TIMEOUT)
    time.sleep(1.0)  # discovery of the topics and action servers
    yield node
    state_machine.kill()
    state_machine.wait()
    executor.shutdown()
    rclpy.shutdown()


def test_emergency_stop_cancels_patrol_after_a_cancelled_inspection(harness):
    harness.start_patrol()
    harness.inspect_box()
    harness.set_mode("inspect_plant", False)
    wait_for(lambda: harness.patrol.active and not harness.inspect.active)
    time.sleep(1.0)
    harness.estop.publish(Int32(data=1))
    wait_for(lambda: not harness.patrol.active)


def test_driving_by_hand_interrupts_an_inspection(harness):
    harness.start_patrol()
    harness.inspect_box()
    harness.set_mode("teleop", True)
    wait_for(lambda: not harness.inspect.active)
    assert not harness.patrol.active


def test_rejected_exploration_is_sent_again(harness):
    harness.explore.rejections_left = 1
    harness.set_mode("START", True)
    wait_for(lambda: harness.explore.goals == 1)


def test_exploration_that_found_no_box_is_repeated(harness):
    harness.set_mode("START", True)
    wait_for(lambda: harness.explore.goals == 1)
    harness.explore.succeed_now = True
    wait_for(lambda: harness.explore.goals == 2)
    assert harness.patrol.goals == 0
