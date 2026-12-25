#!/usr/bin/env python3
"""Publishes the climate readings at the AprilTag the arm camera is looking at."""

from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from greenhouse_sim.simulator import GreenhouseSimulator
from rclpy.node import Node
from std_msgs.msg import Int32, String

NO_TAG = -1
# AprilTags on each flower box.
BOX_TAGS = {
    "box_1": (6, 7, 21, 29),
    "box_2": (9, 25, 30),
    "box_3": (15, 22, 26, 27),
    "box_4": (11, 14, 23, 28),
    "box_5": (3, 24),
    "box_6": (10, 12, 18),
    "box_7": (4, 13, 20),
    "box_8": (5, 16),
    "box_9": (1, 17),
    "box_10": (2, 19),
}
TAG_TO_BOX = {tag: box for box, tags in BOX_TAGS.items() for tag in tags}


class GreenhouseBridgeNode(Node):
    """Turns a tag number into "box_N Data: {...}" for the web page."""

    def __init__(self) -> None:
        super().__init__("greenhouse_bridge_node")
        config = Path(get_package_share_directory("apriltag_detector_node")) / "config"
        self.greenhouse = GreenhouseSimulator(
            tag_file=config / "tag_locations.json",
            sim_config_file=config / "greenhouse_config.yaml",
        )
        self.create_subscription(Int32, "/current_AprilTag_id", self.on_tag, 10)
        self.data_pub = self.create_publisher(String, "/greenhouse_sensor_data", 10)

    def on_tag(self, msg: Int32) -> None:
        self.data_pub.publish(String(data=self.describe(msg.data)))

    def describe(self, tag: int) -> str:
        """The message for one tag: its readings, "-1" for no tag, or an error."""
        if tag == NO_TAG:
            return str(NO_TAG)
        box = TAG_TO_BOX.get(tag)
        if box is None:
            return f"Error: AprilTag ID {tag} is not mapped to any box."
        if str(tag) not in self.greenhouse.tags():
            return f"Error: Tag {tag} not found in simulation files."
        try:
            return f"{box} Data: {self.greenhouse.get_sensor_data(str(tag))}"
        except Exception as error:  # the message goes to the event log of the web page
            return f"Error querying simulation: {error}"


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GreenhouseBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
