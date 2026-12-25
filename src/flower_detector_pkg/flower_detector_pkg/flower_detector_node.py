#!/usr/bin/env python3
"""Counts flowers and insects in the arm camera image with YOLO."""

import os

import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray
from ultralytics import YOLO

from flower_detector_pkg.detections import count_and_draw

MIN_BOX_AREA = 3000.0  # [px^2] in the camera image


class FlowerDetectorNode(Node):
    """Publishes, per camera frame, the count per class and the annotated image."""

    def __init__(self) -> None:
        super().__init__("yolo_detector_node")
        share = get_package_share_directory("flower_detector_pkg")
        model_path = os.path.join(share, "models", "flower_detector.pt")
        self.get_logger().info(f"Loading YOLO model from {model_path}")
        self.model = YOLO(model_path)
        self.bridge = CvBridge()
        self.create_subscription(Image, "/mirte/arm_camera/image_raw", self.on_image, 10)
        self.image_pub = self.create_publisher(Image, "/yolo/image_with_bounding_boxes", 10)
        self.counts_pub = self.create_publisher(Float32MultiArray, "/yolo/bounding_boxes_data", 10)

    def on_image(self, msg: Image) -> None:
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            detections = [
                (int(box.cls[0]), *box.xyxy[0].tolist())
                for result in self.model(frame, verbose=False)
                for box in result.boxes
            ]
            counts, annotated = count_and_draw(frame, detections, MIN_BOX_AREA)
            self.image_pub.publish(self.bridge.cv2_to_imgmsg(annotated, encoding="bgr8"))
            self.counts_pub.publish(Float32MultiArray(data=counts))
        except Exception as error:  # one bad frame must not stop the node
            self.get_logger().error(f"Failed to process image: {error}")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FlowerDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
