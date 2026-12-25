#!/usr/bin/env python3
"""The flower detector on the neural processor (NPU) of the robot's Orange Pi."""

import os

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rclpy.node import Node
from rknnlite.api import RKNNLite
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray

from flower_detector_pkg.detections import count_and_draw

INPUT_SIZE = 640  # [px] side of the square model input
CONFIDENCE_THRESHOLD = 0.25
MIN_BOX_AREA = 1000.0  # [px^2] in the model input


class NpuFlowerDetectorNode(Node):
    """Same topics as FlowerDetectorNode, with the model run on the RK3566 NPU."""

    def __init__(self) -> None:
        super().__init__("yolo_detector_node")
        share = get_package_share_directory("flower_detector_pkg")
        model_path = os.path.join(
            share, "models", "flower_detector_rknn", "flower_detector-rk3566.rknn"
        )
        self.get_logger().info(f"Loading RKNN model from {model_path}")
        self.rknn = RKNNLite()
        if self.rknn.load_rknn(model_path) != 0:
            raise RuntimeError("Failed to load the RKNN model")
        if self.rknn.init_runtime(core_mask=RKNNLite.NPU_CORE_AUTO) != 0:
            raise RuntimeError("Failed to start the RKNN runtime")

        self.bridge = CvBridge()
        self.create_subscription(Image, "/mirte/arm_camera/image_raw", self.on_image, 10)
        self.image_pub = self.create_publisher(Image, "/yolo/image_with_bounding_boxes", 10)
        self.counts_pub = self.create_publisher(Float32MultiArray, "/yolo/bounding_boxes_data", 10)

    def detect(self, frame: np.ndarray) -> list[tuple]:
        """Run the model and return the confident boxes in model input pixels."""
        resized = cv2.resize(frame, (INPUT_SIZE, INPUT_SIZE))
        rgb = cv2.cvtColor(resized, cv2.COLOR_BGR2RGB)
        outputs = self.rknn.inference(inputs=[np.expand_dims(rgb, axis=0)])
        boxes = np.squeeze(outputs[0])  # (300, 4): x1, y1, x2, y2
        scores = np.squeeze(outputs[1])  # (300, classes), or (300,) for one class
        if scores.ndim == 1:
            scores = scores[:, None]
        return [
            (int(np.argmax(score)), *box)
            for box, score in zip(boxes, scores)
            if score.max() >= CONFIDENCE_THRESHOLD
        ]

    def on_image(self, msg: Image) -> None:
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            height, width = frame.shape[:2]
            resized = cv2.resize(frame, (INPUT_SIZE, INPUT_SIZE))
            counts, annotated = count_and_draw(resized, self.detect(frame), MIN_BOX_AREA)
            annotated = cv2.resize(annotated, (width, height))
            self.image_pub.publish(self.bridge.cv2_to_imgmsg(annotated, encoding="bgr8"))
            self.counts_pub.publish(Float32MultiArray(data=counts))
        except Exception as error:  # one bad frame must not stop the node
            self.get_logger().error(f"Failed to process image: {error}")

    def destroy_node(self) -> None:
        self.rknn.release()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = NpuFlowerDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
