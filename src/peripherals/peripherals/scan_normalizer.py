#!/usr/bin/env python3
# encoding: utf-8
"""
Scan normalizer: republishes LaserScan with a fixed number of evenly spaced bins.

Why: the LD19 driver emits a variable number of points per revolution (501-505).
slam_toolbox (Karto) rejects every scan whose point count differs from the first
scan it registered ("LaserRangeScan contains 503 range readings, expected 501"),
which silently discarded ~94 % of scans on this robot.

Each input point is placed in the bin covering its angle; when several points fall
in one bin the nearest valid return wins. Bins with no valid return are +inf
(Karto/slam_toolbox treat that as "no obstacle seen").
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def normalize_ranges(ranges, angle_min, angle_increment, range_min, range_max,
                     out_angle_min, num_bins, intensities=None):
    """Bin `ranges` into `num_bins` evenly spaced bins starting at `out_angle_min`.

    Pure function (no ROS types) so it can be unit tested.
    Returns (out_ranges, out_intensities).
    """
    two_pi = 2.0 * math.pi
    bin_width = two_pi / num_bins
    out_r = [math.inf] * num_bins
    out_i = [0.0] * num_bins
    for idx, r in enumerate(ranges):
        if not math.isfinite(r) or r < range_min or r > range_max:
            continue
        a = angle_min + idx * angle_increment
        k = int(math.floor(((a - out_angle_min) % two_pi) / bin_width + 0.5)) % num_bins
        if r < out_r[k]:
            out_r[k] = r
            if intensities is not None and idx < len(intensities):
                out_i[k] = intensities[idx]
    return out_r, out_i


class ScanNormalizer(Node):
    def __init__(self):
        super().__init__('scan_normalizer')
        self.declare_parameter('num_bins', 500)
        self.declare_parameter('angle_min', 0.0)
        self.num_bins = int(self.get_parameter('num_bins').value)
        self.out_angle_min = float(self.get_parameter('angle_min').value)
        self.pub = self.create_publisher(LaserScan, 'scan_out', qos_profile_sensor_data)
        self.sub = self.create_subscription(LaserScan, 'scan_in', self.callback, qos_profile_sensor_data)
        self.get_logger().info(f'Scan normalizer: {self.num_bins} bins from {self.out_angle_min:.3f} rad')

    def callback(self, msg: LaserScan):
        ranges, intens = normalize_ranges(
            msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max,
            self.out_angle_min, self.num_bins, msg.intensities if msg.intensities else None)
        out = LaserScan()
        out.header = msg.header
        inc = 2.0 * math.pi / self.num_bins
        out.angle_min = self.out_angle_min
        out.angle_increment = inc
        out.angle_max = self.out_angle_min + inc * (self.num_bins - 1)
        out.scan_time = msg.scan_time
        out.time_increment = msg.scan_time / self.num_bins if msg.scan_time > 0 else 0.0
        out.range_min = msg.range_min
        out.range_max = msg.range_max
        out.ranges = ranges
        out.intensities = intens if msg.intensities else []
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ScanNormalizer()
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
