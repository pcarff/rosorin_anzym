#!/usr/bin/env python3
# encoding: utf-8
"""
IMU bias relay: /ros_robot_controller/imu_raw -> /imu for the odometry EKF.

The STM32 board's gyro has a constant bias (measured at rest on corvus:
x 0.158, y 0.002, z 0.003 rad/s). Integrated by the EKF, 0.003 rad/s of z bias is
~10 degrees of heading drift per minute. This node learns the bias whenever the
robot is commanded to stand still and the gyro is quiet, subtracts it, and sets
the covariances the EKF needs. It publishes no orientation (orientation_covariance
[0] = -1), so the EKF fuses only yaw rate from this source.
"""

import math
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry


class BiasEstimator:
    """Learns a per-axis gyro bias from stationary windows. Pure Python for testing."""

    def __init__(self, window=40, still_std=0.01, alpha=0.05):
        self.window = window
        self.still_std = still_std
        self.alpha = alpha
        self.samples = deque(maxlen=window)
        self.bias = [0.0, 0.0, 0.0]
        self.initialised = False

    def add(self, g, stationary):
        """Add a gyro sample (x, y, z). Updates bias when the window is still."""
        if not stationary:
            self.samples.clear()
            return False
        self.samples.append(g)
        if len(self.samples) < self.window:
            return False
        n = len(self.samples)
        means = [sum(s[i] for s in self.samples) / n for i in range(3)]
        std_z = math.sqrt(sum((s[2] - means[2]) ** 2 for s in self.samples) / n)
        if std_z > self.still_std:
            return False
        if not self.initialised:
            self.bias = means
            self.initialised = True
        else:
            self.bias = [b + self.alpha * (m - b) for b, m in zip(self.bias, means)]
        return True

    def correct(self, g):
        return tuple(v - b for v, b in zip(g, self.bias))


class ImuBiasRelay(Node):
    def __init__(self):
        super().__init__('imu_bias_relay')
        self.declare_parameter('frame_id', 'imu_link')
        self.declare_parameter('gyro_variance', 0.0004)      # (0.02 rad/s)^2
        self.declare_parameter('accel_variance', 0.04)
        self.declare_parameter('still_cmd_hold_sec', 1.0)
        self.frame_id = self.get_parameter('frame_id').value
        self.gyro_var = float(self.get_parameter('gyro_variance').value)
        self.accel_var = float(self.get_parameter('accel_variance').value)
        self.hold = float(self.get_parameter('still_cmd_hold_sec').value)

        self.est = BiasEstimator()
        self.last_motion_cmd_time = 0.0
        self.warned_uninit = False

        self.pub = self.create_publisher(Imu, 'imu', qos_profile_sensor_data)
        self.create_subscription(Imu, 'imu_raw', self.imu_cb, qos_profile_sensor_data)
        # odom_raw carries the commanded body velocity from odom_publisher.
        self.create_subscription(Odometry, 'odom_raw', self.odom_cb, 10)
        self.get_logger().info('IMU bias relay started')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def odom_cb(self, msg: Odometry):
        t = msg.twist.twist
        if abs(t.linear.x) > 1e-3 or abs(t.linear.y) > 1e-3 or abs(t.angular.z) > 1e-3:
            self.last_motion_cmd_time = self.now()

    def imu_cb(self, msg: Imu):
        g = (msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z)
        stationary = (self.now() - self.last_motion_cmd_time) > self.hold
        self.est.add(g, stationary)
        if not self.est.initialised and not self.warned_uninit:
            self.get_logger().info('Waiting for a still period to learn gyro bias...')
            self.warned_uninit = True
        cx, cy, cz = self.est.correct(g)

        out = Imu()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.frame_id
        out.orientation_covariance[0] = -1.0
        out.angular_velocity.x = cx
        out.angular_velocity.y = cy
        out.angular_velocity.z = cz
        # Until the bias is learned, tell the EKF the gyro is untrustworthy.
        gv = self.gyro_var if self.est.initialised else 1.0
        out.angular_velocity_covariance = [gv, 0.0, 0.0, 0.0, gv, 0.0, 0.0, 0.0, gv]
        out.linear_acceleration = msg.linear_acceleration
        av = self.accel_var
        out.linear_acceleration_covariance = [av, 0.0, 0.0, 0.0, av, 0.0, 0.0, 0.0, av]
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ImuBiasRelay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
