#!/usr/bin/env python3
# encoding: utf-8
"""
Depth obstacle filter: turns the Aurora 930 depth image into a small obstacle cloud for Nav2.

Why: the lidar sees one flat slice at 0.164 m, so anything lower (chair bases, boxes, cable
trays, bags) is invisible to navigation. The depth camera sees it.

Input is the 640x400 mono16 depth image (0.5 MB) plus camera_info, not the driver's point
cloud: unpacking that 3.2 MB cloud in Python 9x a second took ~90 % of a core (2026-11-21).
Every `stride`-th pixel is back-projected with precomputed rays, transformed into
`target_frame` (base_link, at floor level), cropped to a height band above the floor and a
horizontal range, and reduced to one point per `voxel_size` cube (a few hundred points).
"""

import math

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from tf2_ros import Buffer, TransformException, TransformListener


def quat_to_matrix(x, y, z, w):
    """Rotation matrix for a unit quaternion (x, y, z, w)."""
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float32)


def filter_points(xyz, rot, trans, min_height, max_height, min_range, max_range, voxel_size,
                  min_points=1):
    """Transform, crop and voxel-downsample an (N, 3) float array.

    Pure function (numpy only) so it can be unit tested.
    `rot` (3x3) and `trans` (3,) map sensor-frame points into the target frame.
    Heights are target-frame z; ranges are horizontal distance from the target-frame origin.
    Returns an (M, 3) float32 array, one point per voxel holding at least `min_points` points
    (the voxel's first point); `min_points` > 1 drops isolated specks.
    """
    xyz = np.asarray(xyz, dtype=np.float32).reshape(-1, 3)
    xyz = xyz[np.isfinite(xyz).all(axis=1)]
    if xyz.size == 0:
        return np.empty((0, 3), dtype=np.float32)
    pts = xyz @ np.asarray(rot, dtype=np.float32).T + np.asarray(trans, dtype=np.float32)
    rng = np.hypot(pts[:, 0], pts[:, 1])
    keep = ((pts[:, 2] >= min_height) & (pts[:, 2] <= max_height)
            & (rng >= min_range) & (rng <= max_range))
    pts = pts[keep]
    if pts.shape[0] == 0 or voxel_size <= 0:
        return pts.astype(np.float32)
    keys = np.floor(pts / voxel_size).astype(np.int32)
    _, first, counts = np.unique(keys, axis=0, return_index=True, return_counts=True)
    return pts[np.sort(first[counts >= min_points])].astype(np.float32)


def pixel_rays(width, height, fx, fy, cx, cy, stride):
    """Per-pixel (x/z, y/z) factors for every `stride`-th pixel, optical frame."""
    us = np.arange(stride // 2, width, stride, dtype=np.float32)
    vs = np.arange(stride // 2, height, stride, dtype=np.float32)
    uu, vv = np.meshgrid(us, vs)
    return (uu - cx) / fx, (vv - cy) / fy, us.astype(np.int64), vs.astype(np.int64)


def depth_to_points(depth, rays, scale, min_depth=0.0):
    """(N, 3) optical-frame points from a depth image sampled at the ray pixels.

    `depth` is a 2-D integer array (0 = no return), `scale` converts its units to metres.
    Depths below `min_depth` (m) are dropped as unreliable.
    """
    rx, ry, us, vs = rays
    z = depth[np.ix_(vs, us)].astype(np.float32) * scale
    valid = (z > 0) & (z >= min_depth)
    z = z[valid]
    return np.stack([rx[valid] * z, ry[valid] * z, z], axis=1)


def cloud_xyz(msg):
    """(N, 3) float32 view of x, y, z from a PointCloud2 with float32 x/y/z fields."""
    offs = {f.name: f.offset for f in msg.fields}
    n = msg.width * msg.height
    if n == 0 or not all(k in offs for k in ('x', 'y', 'z')):
        return np.empty((0, 3), dtype=np.float32)
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(n, msg.point_step)
    cols = [raw[:, offs[k]:offs[k] + 4].copy().view(np.float32).reshape(n) for k in ('x', 'y', 'z')]
    return np.stack(cols, axis=1)


def make_cloud(header, pts):
    msg = PointCloud2()
    msg.header = header
    msg.height = 1
    msg.width = int(pts.shape[0])
    msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                  for i, n in enumerate('xyz')]
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = 12 * msg.width
    msg.is_dense = True
    msg.data = np.ascontiguousarray(pts, dtype=np.float32).tobytes()
    return msg


class DepthObstacleFilter(Node):
    def __init__(self):
        super().__init__('depth_obstacle_filter')
        p = {
            'target_frame': 'base_link',
            'min_height': 0.04,   # above the floor; below this is floor noise
            'max_height': 0.40,   # robot is ~0.18 m tall; higher things cannot be hit
            'min_range': 0.10,
            'max_range': 2.5,     # depth noise grows quickly beyond ~2.5 m
            'voxel_size': 0.05,   # matches the costmap resolution
            'max_rate': 10.0,     # Hz cap; the depth image comes at ~5.4, so normally every frame
            'stride': 4,          # every 4th pixel: 160 x 100 samples
            'depth_scale': 0.001, # mono16 depth in millimetres
            # 2026-11-21, glossy floor mat: almost no floor returns, plus single-pixel specks
            # at ~0.18 m that the costmap could never clear (the camera never sees past them).
            'min_depth': 0.25,    # m from the lens; nearer readings are unreliable
            'min_points': 3,      # samples per 5 cm voxel; isolated specks are dropped
        }
        for k, v in p.items():
            self.declare_parameter(k, v)
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        self.target = str(g('target_frame'))
        self.args = tuple(float(g(k)) for k in
                          ('min_height', 'max_height', 'min_range', 'max_range', 'voxel_size'))
        self.min_period = 1.0 / float(g('max_rate')) if float(g('max_rate')) > 0 else 0.0
        self.stride = max(1, int(g('stride')))
        self.scale = float(g('depth_scale'))
        self.min_depth = float(g('min_depth'))
        self.min_points = max(1, int(g('min_points')))
        self.rays = None
        self.rays_key = None
        self.last = None
        self.tf_cache = {}
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(PointCloud2, 'cloud_out', qos_profile_sensor_data)
        self.info_sub = self.create_subscription(CameraInfo, 'camera_info', self.on_info,
                                                 qos_profile_sensor_data)
        self.sub = self.create_subscription(Image, 'depth_in', self.callback,
                                            qos_profile_sensor_data)
        self.get_logger().info(
            'Depth obstacle filter: z %.2f-%.2f m, range %.2f-%.2f m, voxel %.2f m, '
            'stride %d, min depth %.2f m, min %d pts/voxel, %.1f Hz -> %s'
            % (*self.args, self.stride, self.min_depth, self.min_points, float(g('max_rate')),
               self.target))

    def on_info(self, msg):
        key = (msg.width, msg.height, msg.k[0], msg.k[4], msg.k[2], msg.k[5])
        if key != self.rays_key and msg.k[0] > 0 and msg.k[4] > 0:
            self.rays = pixel_rays(msg.width, msg.height, msg.k[0], msg.k[4], msg.k[2],
                                   msg.k[5], self.stride)
            self.rays_key = key
            self.get_logger().info('Intrinsics %dx%d fx %.1f fy %.1f cx %.1f cy %.1f' % key)

    def sensor_tf(self, frame):
        # Camera mount is static: look it up once per source frame.
        if frame not in self.tf_cache:
            t = self.tf_buffer.lookup_transform(self.target, frame, Time(),
                                                timeout=Duration(seconds=0.2))
            q, v = t.transform.rotation, t.transform.translation
            self.tf_cache[frame] = (quat_to_matrix(q.x, q.y, q.z, q.w),
                                    np.array([v.x, v.y, v.z], dtype=np.float32))
            self.get_logger().info('Camera %s -> %s: xyz (%.3f, %.3f, %.3f)'
                                   % (frame, self.target, v.x, v.y, v.z))
        return self.tf_cache[frame]

    def callback(self, msg):
        if self.rays is None:
            return
        now = self.get_clock().now()
        if self.last is not None and (now - self.last).nanoseconds * 1e-9 < self.min_period:
            return
        self.last = now
        if msg.encoding not in ('mono16', '16UC1') or self.rays_key[:2] != (msg.width, msg.height):
            self.get_logger().warn('Unexpected depth image %s %dx%d'
                                   % (msg.encoding, msg.width, msg.height),
                                   throttle_duration_sec=10.0)
            return
        try:
            rot, trans = self.sensor_tf(msg.header.frame_id)
        except TransformException as e:
            self.get_logger().warn('No transform %s -> %s yet: %s'
                                   % (msg.header.frame_id, self.target, e),
                                   throttle_duration_sec=10.0)
            return
        dtype = '>u2' if msg.is_bigendian else '<u2'
        depth = np.frombuffer(msg.data, dtype=dtype).reshape(msg.height, msg.step // 2)
        pts = filter_points(depth_to_points(depth, self.rays, self.scale, self.min_depth),
                            rot, trans, *self.args, min_points=self.min_points)
        header = msg.header
        header.frame_id = self.target
        self.pub.publish(make_cloud(header, pts))


def main(args=None):
    rclpy.init(args=args)
    node = DepthObstacleFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
