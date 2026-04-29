#!/usr/bin/env python3
"""
lidar_scan_processor.py
Filters each LiDAR's LaserScan:
  - Range clamp (min/max)
  - Median spike filter
  - Publishes filtered LaserScan per LiDAR for scan_merger
  - Publishes XYZ PointCloud2 per LiDAR for RViz visualization
"""

import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import LaserScan, PointCloud2

from ._utils import build_pointcloud2_xyz, ros_main

_SUB_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=5,
)
_PUB_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.RELIABLE,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=5,
)

LIDAR_TOPICS = [
    '/lidar/front/scan',
    '/lidar/front_right/scan',
    '/lidar/rear/scan',
]
LIDAR_NAMES = ['front', 'front_right', 'rear']


class LidarScanProcessor(Node):

    def __init__(self):
        super().__init__('lidar_scan_processor')

        self.declare_parameter('slam_mode', False)
        self.declare_parameter('min_range', 0.15)
        self.declare_parameter('max_range', 8.0)
        self.declare_parameter('min_height', -0.5)
        self.declare_parameter('max_height', 2.0)

        self.declare_parameter('visualize', False)

        self._slam_mode = self.get_parameter('slam_mode').value
        self.min_range = self.get_parameter('min_range').value
        self.max_range = self.get_parameter('max_range').value
        self._visualize = self.get_parameter('visualize').value

        self._pubs_filtered_scan: dict = {}
        self._pubs_obstacles: dict = {}

        for name in LIDAR_NAMES:
            self._pubs_obstacles[name] = self.create_publisher(
                PointCloud2, f'/lidar/{name}/obstacles', _PUB_QOS
            )

        self.pub_lidar_combined = self.create_publisher(
            PointCloud2, '/lidar/combined_obstacles', _PUB_QOS
        )

        for topic, name in zip(LIDAR_TOPICS, LIDAR_NAMES):
            self.create_subscription(
                LaserScan,
                topic,
                lambda msg, n=name: self._on_scan(n, msg),
                _SUB_QOS,
            )

        self._latest_obstacles: dict = {}
        self.get_logger().info(
            f'LidarScanProcessor ready - slam_mode={self._slam_mode}'
        )

    def _on_scan(self, name: str, msg: LaserScan) -> None:
        t0 = time.monotonic()
        ranges_np = np.array(msg.ranges, dtype=np.float32)

        mask = (ranges_np < self.min_range) | (ranges_np > self.max_range)
        ranges_np[mask] = float('inf')

        if len(ranges_np) > 2:
            left = ranges_np[:-2]
            mid = ranges_np[1:-1]
            right = ranges_np[2:]
            
            # Vectorized spike detection
            # Vectorized spike detection (ignoring infinite values)
            finite_mask = np.isfinite(left) & np.isfinite(mid) & np.isfinite(right)
            spike = np.zeros_like(mid, dtype=bool)
            spike[finite_mask] = (np.abs(mid[finite_mask] - left[finite_mask]) > 0.5) & \
                                 (np.abs(mid[finite_mask] - right[finite_mask]) > 0.5)
            
            avg = (left + right) / 2.0
            
            # Vectorized replacement
            inf_mask = np.isinf(left) | np.isinf(right)
            mid = np.where(spike & ~inf_mask, avg, mid)
            mid = np.where(spike & inf_mask, np.inf, mid)
            ranges_np[1:-1] = mid

        if name not in self._pubs_filtered_scan:
            self._pubs_filtered_scan[name] = self.create_publisher(
                LaserScan, f'/lidar/{name}/filtered_scan', _PUB_QOS
            )

        out = LaserScan()
        out.header = msg.header
        out.angle_min = msg.angle_min
        out.angle_max = msg.angle_max
        out.angle_increment = msg.angle_increment
        out.time_increment = msg.time_increment
        out.scan_time = msg.scan_time
        out.range_min = self.min_range
        out.range_max = self.max_range
        # Only convert to list once
        out.ranges = ranges_np.tolist()
        out.intensities = msg.intensities if msg.intensities else []
        self._pubs_filtered_scan[name].publish(out)

        if self._visualize:
            angles = np.linspace(msg.angle_min, msg.angle_max, len(ranges_np))
            valid = np.isfinite(ranges_np)
            if np.sum(valid) > 0:
                r = ranges_np[valid]
                a = angles[valid]
                x = r * np.cos(a)
                y = r * np.sin(a)
                z = np.zeros_like(x)
                xyz = np.column_stack([x, y, z])

                stamp = msg.header.stamp
                frame_id = msg.header.frame_id or f'laser_{name}_link'
                self._pubs_obstacles[name].publish(build_pointcloud2_xyz(xyz, stamp, frame_id))
                self._latest_obstacles[name] = xyz
                self._publish_combined(stamp, frame_id)

        elapsed = time.monotonic() - t0
        if elapsed > 0.05:
            self.get_logger().warn(
                f'[{name}] slow: {elapsed*1000:.0f}ms',
                throttle_duration_sec=5.0,
            )

    def _publish_combined(self, stamp, frame_id: str) -> None:
        if not self._latest_obstacles:
            return
        combined = np.vstack(list(self._latest_obstacles.values()))
        self.pub_lidar_combined.publish(build_pointcloud2_xyz(combined, stamp, frame_id))


def main(args=None):
    ros_main(LidarScanProcessor, args)


if __name__ == '__main__':
    main()
