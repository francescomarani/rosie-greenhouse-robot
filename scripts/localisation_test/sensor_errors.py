#!/usr/bin/env python3
"""Turns the perfect sensors of the simulator into realistic ones.

Gazebo moves the robot directly, so its odometry is the true position. Here the wheels
report too much motion, as they do when they slip, and the IMU gets noise and an offset.
"""

import argparse
import math

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster

# MPU-9250 datasheet: 0.1 deg/s rms. The driver of the robot reports a sigma of 5 deg/s.
GYRO_NOISE = math.radians(0.1)  # [rad/s]
WHEEL_NOISE = 0.02  # random part of every wheel measurement, relative


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


class SensorErrors(Node):
    """Turns perfect simulated sensors into realistic ones: slipping wheels and a gyro offset."""

    def __init__(self, slip: float, gyro_offset: float, publish_tf: bool, seed: int):
        super().__init__("sensor_errors")
        self.slip = slip
        self.publish_tf = publish_tf
        self.random = np.random.default_rng(seed)
        self.gyro_offset = gyro_offset * self.random.choice([-1, 1])
        self.last = None  # true time, x, y, yaw
        self.pose = np.zeros(3)  # what the wheels believe: x, y, yaw
        self.tf = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.imu_pub = self.create_publisher(Imu, "/imu_plugin/out", 10)
        self.create_subscription(Odometry, "/true/odom", self.on_odom, 50)
        self.create_subscription(Imu, "/true/imu", self.on_imu, qos_profile_sensor_data)

    def on_odom(self, msg: Odometry) -> None:
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = msg.pose.pose.position
        now = (stamp, p.x, p.y, yaw_of(msg.pose.pose.orientation))
        if self.last is None:
            self.last = now
        dt = now[0] - self.last[0]
        dx, dy = now[1] - self.last[1], now[2] - self.last[2]
        turn = math.remainder(now[3] - self.last[3], math.tau)
        heading = self.last[3] + turn / 2
        step = np.array(
            [
                math.cos(heading) * dx + math.sin(heading) * dy,
                -math.sin(heading) * dx + math.cos(heading) * dy,
                turn,
            ]
        )
        self.last = now
        step *= 1 + self.slip + WHEEL_NOISE * self.random.standard_normal(3)

        heading = self.pose[2] + step[2] / 2
        self.pose += [
            math.cos(heading) * step[0] - math.sin(heading) * step[1],
            math.sin(heading) * step[0] + math.cos(heading) * step[1],
            step[2],
        ]

        out = Odometry(header=msg.header, child_frame_id="base_link")
        out.header.frame_id = "odom"
        out.pose.pose.position.x, out.pose.pose.position.y = self.pose[:2]
        out.pose.pose.orientation.z = math.sin(self.pose[2] / 2)
        out.pose.pose.orientation.w = math.cos(self.pose[2] / 2)
        out.pose.covariance = msg.pose.covariance
        out.twist.covariance = msg.twist.covariance
        if dt > 0:
            out.twist.twist.linear.x, out.twist.twist.linear.y = step[:2] / dt
            out.twist.twist.angular.z = step[2] / dt
        self.odom_pub.publish(out)

        if self.publish_tf:
            t = TransformStamped(header=out.header, child_frame_id="base_link")
            t.transform.translation.x, t.transform.translation.y = self.pose[:2]
            t.transform.rotation = out.pose.pose.orientation
            self.tf.sendTransform(t)

    def on_imu(self, msg: Imu) -> None:
        msg.angular_velocity.z += self.gyro_offset + GYRO_NOISE * self.random.standard_normal()
        msg.angular_velocity_covariance[8] = math.radians(5.0) ** 2
        self.imu_pub.publish(msg)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--slip", type=float, default=0.1, help="extra motion the wheels report")
    parser.add_argument("--gyro-offset", type=float, default=0.05, help="[deg/s]")
    parser.add_argument("--publish-tf", action="store_true", help="for SLAM without the filter")
    parser.add_argument("--seed", type=int, default=0)
    args = parser.parse_args()
    rclpy.init()
    node = SensorErrors(args.slip, math.radians(args.gyro_offset), args.publish_tf, args.seed)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # run.sh stops this node with Ctrl+C


if __name__ == "__main__":
    main()
