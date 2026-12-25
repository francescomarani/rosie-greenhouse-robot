#!/usr/bin/env python3
"""Drives the robot along the aisles of the small greenhouse, always on the same route."""

import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

ROUTE = [(4.4, 0.5), (4.4, 3.2), (0.6, 3.2), (0.6, 6.7), (4.4, 6.7), (4.4, 9.2)]  # [m]
REACHED = 0.18  # [m]


def clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


class RouteDriver(Node):
    """Drives the robot along the fixed route, one waypoint after the other."""

    def __init__(self):
        super().__init__("route_driver")
        self.route = list(ROUTE)
        self.pub = self.create_publisher(Twist, "/mirte_base_controller/cmd_vel_unstamped", 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)

    def on_odom(self, msg: Odometry) -> None:
        command = Twist()
        if self.route:
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
            dx, dy = self.route[0][0] - p.x, self.route[0][1] - p.y
            distance = math.hypot(dx, dy)
            turn = math.remainder(math.atan2(dy, dx) - yaw, math.tau)
            if distance <= REACHED:
                self.route.pop(0)
            elif abs(turn) > 0.35:  # [rad] turn on the spot first
                command.angular.z = clamp(1.2 * turn, 0.55)
            else:
                command.linear.x = max(0.06, clamp(0.45 * distance, 0.20))
                command.angular.z = clamp(1.1 * turn, 0.45)
        self.pub.publish(command)


def main() -> None:
    rclpy.init()
    driver = RouteDriver()
    while driver.route:
        rclpy.spin_once(driver)
    for _ in range(10):  # the last commands stop the robot
        rclpy.spin_once(driver)


if __name__ == "__main__":
    main()
