#!/usr/bin/env python3
"""Depth-camera floor-plane calibration for corvus.

Robot on a flat floor with ~1.5 m clear ahead. Run on corvus after sourcing install/setup.bash:
    python3 ~/anzym_robot_ws/scripts/camera_floor_fit.py
Prints the camera height above the floor and its pitch/roll; put height and pitch into
base_to_camera_tf in src/bringup/launch/joystick_teleop.launch.py (legacy order x y z yaw pitch roll).
"""
import numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from peripherals.depth_obstacle_filter import cloud_xyz
rclpy.init(); n = Node('floor_fit'); frames = []
n.create_subscription(PointCloud2, '/depth_cam/depth0/points', lambda m: frames.append(cloud_xyz(m)), qos_profile_sensor_data)
while len(frames) < 10: rclpy.spin_once(n, timeout_sec=1)
R = np.array([[0,0,1],[-1,0,0],[0,-1,0]], np.float32)   # optical -> camera body (level)
P = np.vstack([f[np.isfinite(f).all(1)] for f in frames]) @ R.T  # camera-body frame, origin at lens
P = P[(P[:,0] > 0.2) & (P[:,0] < 1.5) & (np.abs(P[:,1]) < 0.6)]
# floor patch straight ahead, then least squares with iterative 2-sigma rejection
C = P[(P[:,0] > 0.3) & (P[:,0] < 1.2) & (np.abs(P[:,1]) < 0.3) & (P[:,2] < -0.02) & (P[:,2] > -0.30)]
print('patch points', len(C), ' z percentiles 5/50/95: %.3f %.3f %.3f' % tuple(np.percentile(C[:,2], [5,50,95])))
F = C
for it in range(6):
    A = np.c_[F[:,0], F[:,1], np.ones(len(F))]; a,b,c = np.linalg.lstsq(A, F[:,2], rcond=None)[0]
    r = C[:,2] - np.c_[C[:,0], C[:,1], np.ones(len(C))] @ [a,b,c]
    F = C[np.abs(r) < max(2*r[np.abs(r)<0.1].std(), 0.005)]
res = F[:,2] - np.c_[F[:,0], F[:,1], np.ones(len(F))] @ [a,b,c]
print('floor inliers %d of %d, residual std %.4f m' % (len(F), len(C), res.std()))
print('camera height above floor: %.3f m' % (-c / np.sqrt(1 + a*a + b*b)))
print('floor slope forward a=%.4f, sideways b=%.4f -> camera pitch %+.2f deg (positive = nose down), roll %+.2f deg (positive = right side down)' % (a, b, np.degrees(np.arctan(a)), np.degrees(np.arctan(-b))))
# floor height vs distance, to see scale/curvature
for x0 in (0.3,0.5,0.7,0.9,1.1):
    m = (F[:,0]>=x0)&(F[:,0]<x0+0.2)
    if m.any(): print('  x %.1f-%.1f m: floor at z %.3f (n=%d)' % (x0, x0+0.2, np.median(F[m,2]), m.sum()))
