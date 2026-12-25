import numpy as np
from flower_detector_pkg.detections import count_and_draw


def test_counts_per_class_and_drops_small_and_unknown_boxes():
    frame = np.zeros((200, 200, 3), dtype=np.uint8)
    detections = [
        (0, 0, 0, 50, 50),
        (2, 60, 60, 110, 110),
        (2, 120, 120, 170, 170),
        (3, 0, 0, 5, 5),  # too small
        (9, 0, 0, 50, 50),  # no such class
    ]

    counts, annotated = count_and_draw(frame, detections, min_area=100.0)

    assert counts == [1.0, 0.0, 2.0, 0.0]
    assert annotated.any() and not frame.any()
