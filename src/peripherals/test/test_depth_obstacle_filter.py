import math

import numpy as np

from peripherals.depth_obstacle_filter import (depth_to_points, filter_points, pixel_rays,
                                                quat_to_matrix)

# Optical frame (x right, y down, z forward) -> base_link (x forward, y left, z up),
# camera 0.057 m ahead of base_link and 0.120 m above the floor.
OPT_TO_BASE = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=np.float32)
CAM = np.array([0.057, 0.0, 0.120], dtype=np.float32)
ARGS = (0.04, 0.40, 0.10, 2.5, 0.05)  # min_h, max_h, min_range, max_range, voxel


def opt(x_right, y_down, z_fwd):
    return [x_right, y_down, z_fwd]


def run(points):
    return filter_points(np.array(points, dtype=np.float32), OPT_TO_BASE, CAM, *ARGS)


def test_floor_is_dropped_low_obstacle_is_kept():
    floor = opt(0.0, 0.120, 1.0)     # 1 m ahead, on the floor (z = 0)
    box = opt(0.0, 0.020, 1.0)       # 1 m ahead, 0.10 m above the floor
    out = run([floor, box])
    assert out.shape == (1, 3)
    assert abs(out[0, 0] - 1.057) < 1e-4 and abs(out[0, 2] - 0.10) < 1e-4


def test_above_robot_and_out_of_range_dropped():
    table_top = opt(0.0, -0.60, 1.0)  # 0.72 m up
    far = opt(0.0, 0.0, 3.0)          # beyond 2.5 m
    assert run([table_top, far]).shape == (0, 3)


def test_left_is_positive_y():
    left = opt(-0.30, 0.0, 1.0)       # optical -x is robot left
    out = run([left])
    assert out[0, 1] > 0.29


def test_voxel_downsampling_and_nan():
    pts = [opt(-0.005 - 0.001 * i, 0.0, 1.0) for i in range(20)]  # y 0.005-0.024: one voxel
    pts.append([math.nan, 0.0, 1.0])
    assert run(pts).shape == (1, 3)


def test_quat_to_matrix():
    assert np.allclose(quat_to_matrix(0, 0, 0, 1), np.eye(3))
    s = math.sqrt(0.5)
    assert np.allclose(quat_to_matrix(0, 0, s, s) @ [1, 0, 0], [0, 1, 0], atol=1e-6)


def test_depth_image_back_projection():
    fx = fy = 400.0
    cx, cy = 320.0, 200.0
    depth = np.zeros((400, 640), dtype=np.uint16)
    depth[200, 320] = 1000        # centre pixel, 1.000 m
    depth[200, 720 // 2 + 40] = 2000  # u = 400 -> x = (400-320)/400 * 2 m = 0.4 m right
    rays = pixel_rays(640, 400, fx, fy, cx, cy, 1)
    pts = depth_to_points(depth, rays, 0.001)
    assert pts.shape == (2, 3)
    assert np.allclose(sorted(map(tuple, pts.round(4))), [(0.0, 0.0, 1.0), (0.4, 0.0, 2.0)])


def test_stride_samples_subset():
    rays = pixel_rays(640, 400, 400.0, 400.0, 320.0, 200.0, 4)
    assert rays[0].shape == (100, 160)
    depth = np.full((400, 640), 1500, dtype=np.uint16)
    assert depth_to_points(depth, rays, 0.001).shape == (16000, 3)


def test_isolated_speck_dropped_with_min_points():
    speck = [opt(-0.10, 0.02, 1.0)]                                  # one sample in its voxel
    solid = [opt(0.10 + 0.005 * i, 0.02, 1.0) for i in range(5)]     # five in one voxel
    out = filter_points(np.array(speck + solid, dtype=np.float32), OPT_TO_BASE, CAM, *ARGS,
                        min_points=3)
    assert out.shape == (1, 3) and out[0, 1] < 0                     # only the solid one (right)


def test_min_depth_drops_near_readings():
    depth = np.zeros((400, 640), dtype=np.uint16)
    depth[200, 320] = 180     # 0.18 m: too close
    depth[200, 330] = 1200
    rays = pixel_rays(640, 400, 400.0, 400.0, 320.0, 200.0, 1)
    pts = depth_to_points(depth, rays, 0.001, min_depth=0.25)
    assert pts.shape == (1, 3) and abs(pts[0, 2] - 1.2) < 1e-6
