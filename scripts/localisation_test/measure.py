#!/usr/bin/env python3
"""Compares the position of the robot from SLAM with the true one, five times a second."""

import argparse
import csv
import math
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


class Measure(Node):
    """Collects pairs of positions: the true one and the one from SLAM."""

    def __init__(self):
        super().__init__("measure")
        self.buffer = Buffer(cache_time=Duration(seconds=30))
        self.listener = TransformListener(self.buffer, self)
        self.waiting = []  # true poses that still need their transforms
        self.rows = []  # true x, y, yaw, then the same from SLAM
        self.last_message = time.time()
        self.create_subscription(Odometry, "/true/odom", self.on_truth, 50)

    def on_truth(self, msg: Odometry) -> None:
        self.last_message = time.time()
        stamp = Time.from_msg(msg.header.stamp)
        if not self.waiting or (stamp - self.waiting[-1][0]).nanoseconds >= 2e8:
            p = msg.pose.pose.position
            self.waiting.append((stamp, p.x, p.y, yaw_of(msg.pose.pose.orientation)))
        # Look one second back, so that all the transforms of that moment have arrived.
        while (stamp - self.waiting[0][0]).nanoseconds > 1e9:
            true = self.waiting.pop(0)
            try:
                slam = self.buffer.lookup_transform("map", "base_link", true[0]).transform
            except TransformException:
                continue
            position = slam.translation
            self.rows.append([*true[1:], position.x, position.y, yaw_of(slam.rotation)])


def error(true: np.ndarray, estimate: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Distance [m] and angle [deg] between two paths that share their first pose."""

    def from_start(path):
        x, y, yaw = (path - path[0]).T
        c, s = math.cos(path[0, 2]), math.sin(path[0, 2])
        return np.stack([c * x + s * y, -s * x + c * y]), yaw

    (p, a), (q, b) = from_start(true), from_start(estimate)
    return np.hypot(*(p - q)), np.degrees(np.abs((a - b + np.pi) % (2 * np.pi) - np.pi))


def summarise(path: str) -> None:
    with open(path) as file:
        rows = list(csv.reader(file))
    print("ekf     position error [cm]   heading error [deg]   (root mean square, largest)")
    for ekf in ("false", "true"):
        runs = np.array([row[2:] for row in rows if row[0] == ekf], dtype=float)
        position, position_max, heading, heading_max = runs.mean(axis=0)
        print(
            f"{ekf:6}  {position * 100:6.1f} {position_max * 100:8.1f}"
            f"       {heading:6.2f} {heading_max:8.2f}       {len(runs)} runs"
        )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", help="CSV file; one line is added")
    parser.add_argument("--label", nargs=2, metavar=("EKF", "SEED"), help="start of the line")
    parser.add_argument("--summary", metavar="CSV", help="only print the averages of this file")
    args = parser.parse_args()
    if args.summary:
        summarise(args.summary)
        return

    rclpy.init()
    node = Measure()
    while not node.rows or time.time() - node.last_message < 4:
        rclpy.spin_once(node, timeout_sec=0.5)
    distance, angle = error(*np.split(np.array(node.rows), 2, axis=1))
    values = []
    for e in (distance, angle):
        values += [math.sqrt((e**2).mean()), e.max()]
    with open(args.out, "a", newline="") as file:
        csv.writer(file).writerow([*args.label, *(f"{v:.4f}" for v in values)])


if __name__ == "__main__":
    main()
