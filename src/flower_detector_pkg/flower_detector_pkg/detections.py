"""Turns YOLO detections into what both detector nodes publish."""

from collections.abc import Iterable

import cv2
import numpy as np

CLASS_NAMES = ("insect", "redFlower", "whiteFlower", "pinkFlower")  # order of the model classes
CLASS_COLOURS = ((255, 255, 0), (0, 0, 255), (0, 255, 255), (203, 19, 252))  # BGR

Detection = tuple[int, float, float, float, float]  # class, x1, y1, x2, y2 [px]


def count_and_draw(
    frame: np.ndarray, detections: Iterable[Detection], min_area: float
) -> tuple[list[float], np.ndarray]:
    """Count the detections per class and draw them on a copy of `frame`.

    Boxes of `min_area` px^2 or less are too small to trust and are dropped.
    """
    counts = [0.0] * len(CLASS_NAMES)
    annotated = frame.copy()
    for class_id, x1, y1, x2, y2 in detections:
        if (x2 - x1) * (y2 - y1) <= min_area or not 0 <= class_id < len(CLASS_NAMES):
            continue
        counts[class_id] += 1.0
        cv2.rectangle(annotated, (int(x1), int(y1)), (int(x2), int(y2)), CLASS_COLOURS[class_id], 2)
    return counts, annotated
