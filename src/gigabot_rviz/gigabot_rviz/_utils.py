#!/usr/bin/env python3
"""Shared utilities for gigabot_rviz nodes."""

import struct

import cv2
import numpy as np
import rclpy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header


def read_cloud_xyz(cloud_msg: PointCloud2) -> np.ndarray:
    """Extract XYZ from a PointCloud2 message as Nx3 float32 array."""
    point_step = cloud_msg.point_step
    data = np.frombuffer(cloud_msg.data, dtype=np.uint8)
    n = cloud_msg.width * cloud_msg.height
    if n == 0:
        return np.empty((0, 3), dtype=np.float32)

    offsets = {}
    for field in cloud_msg.fields:
        if field.name in ('x', 'y', 'z'):
            offsets[field.name] = field.offset

    if len(offsets) < 3:
        return np.empty((0, 3), dtype=np.float32)

    rows = data.reshape(n, point_step)
    x = rows[:, offsets['x']:offsets['x'] + 4].view(np.float32).reshape(-1)
    y = rows[:, offsets['y']:offsets['y'] + 4].view(np.float32).reshape(-1)
    z = rows[:, offsets['z']:offsets['z'] + 4].view(np.float32).reshape(-1)
    xyz = np.column_stack([x, y, z])
    valid = np.isfinite(xyz).all(axis=1)
    return xyz[valid].astype(np.float32)


def build_pointcloud2_xyz(xyz: np.ndarray, stamp, frame_id: str) -> PointCloud2:
    """Build a PointCloud2 message from an Nx3 float32 xyz array."""
    msg = PointCloud2()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height = 1
    msg.width = len(xyz)
    msg.fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = 12 * len(xyz)
    msg.is_dense = True
    msg.data = xyz.astype(np.float32).tobytes()
    return msg


def build_pointcloud2_xyzrgb(
    xyz: np.ndarray,
    rgb: np.ndarray,
    stamp,
    frame_id: str,
) -> PointCloud2:
    """Build a PointCloud2 with XYZ + RGB from Nx3 float32 + Nx3 uint8."""
    n = len(xyz)
    msg = PointCloud2()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height = 1
    msg.width = n
    msg.fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name='rgb', offset=12, datatype=PointField.FLOAT32, count=1),
    ]
    msg.is_bigendian = False
    msg.point_step = 16
    msg.row_step = 16 * n
    msg.is_dense = True

    data = np.zeros((n, 16), dtype=np.uint8)
    data[:, 0:12] = xyz.astype(np.float32).view(np.uint8).reshape(n, 12)
    if rgb is not None and len(rgb) == n:
        r = rgb[:, 0].astype(np.uint32)
        g = rgb[:, 1].astype(np.uint32)
        b = rgb[:, 2].astype(np.uint32)
        packed = ((r << 16) | (g << 8) | b).astype(np.uint32)
        data[:, 12:16] = packed.view(np.uint8).reshape(n, 4)
    msg.data = data.tobytes()
    return msg


def build_depth_colored_pointcloud2(
    xyz: np.ndarray,
    depth: np.ndarray,
    max_depth: float,
    stamp,
    frame_id: str,
) -> PointCloud2:
    """Build a PointCloud2 colored by depth value (blue=far, red=close)."""
    n = len(xyz)
    norm = np.clip(depth / max_depth, 0.0, 1.0)
    r = np.clip(norm * 2.0 - 1.0, 0.0, 1.0)
    g = np.clip(norm * 2.0, 0.0, 1.0) * np.clip(2.0 - norm * 2.0, 0.0, 1.0)
    b = np.clip(1.0 - norm * 2.0, 0.0, 1.0)
    rgb = np.column_stack([
        (r * 255).astype(np.uint8),
        (g * 255).astype(np.uint8),
        (b * 255).astype(np.uint8),
    ])
    return build_pointcloud2_xyzrgb(xyz, rgb, stamp, frame_id)


def depth_to_colormap(
    depth_m: np.ndarray,
    valid: np.ndarray,
    max_depth: float,
    danger_zone: float,
) -> np.ndarray:
    """Convert a float depth map to a BGR colormap image for display."""
    h, w = depth_m.shape
    vis = np.zeros((h, w), dtype=np.uint8)
    if valid.any():
        d = np.clip(depth_m, 0.0, max_depth)
        vis = (d / max_depth * 255).astype(np.uint8)
    colored = cv2.applyColorMap(vis, cv2.COLORMAP_HOT)
    colored[~valid] = 0
    if valid.any():
        danger = valid & (depth_m < danger_zone)
        colored[danger, 0] = np.clip(colored[danger, 0].astype(int) + 60, 0, 255)
    return colored


def draw_stats(
    img: np.ndarray,
    valid_pct: float,
    d_min: float,
    d_mean: float,
    d_max: float,
    max_depth: float,
    baseline: float,
    danger_zone: float,
) -> None:
    """Draw HUD stats onto a depth colormap image in-place."""
    lines = [
        f'valid:{valid_pct:.0f}%  min:{d_min:.2f}m  mean:{d_mean:.2f}m  max:{d_max:.2f}m',
        f'max_depth:{max_depth:.1f}m  baseline:{baseline*100:.0f}mm  danger:<{danger_zone:.2f}m',
    ]
    y = 18
    for line in lines:
        cv2.putText(
            img,
            line,
            (6, y),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (0, 0, 0),
            2,
            cv2.LINE_AA,
        )
        cv2.putText(
            img,
            line,
            (6, y),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (220, 220, 220),
            1,
            cv2.LINE_AA,
        )
        y += 16


def ros_main(node_class, args=None):
    """Standard ROS 2 spin entry point for a single node."""
    rclpy.init(args=args)
    node = node_class()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
