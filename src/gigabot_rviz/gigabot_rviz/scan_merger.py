#!/usr/bin/env python3
"""
scan_merger.py  (FIXED)
Merges 3 filtered LiDAR scans into one /scan topic for SLAM and Nav2.

FIX 3 — TF_OLD_DATA flood
--------------------------
The original code used `rclpy.time.Time()` (= time 0) for every TF lookup.
Time-0 means "give me the latest available transform", which works but triggers
TF_OLD_DATA warnings whenever the simulation clock jumps (e.g. after a Gazebo
pause/unpause or after the RL env calls reset).

Fix: look up the transform at the timestamp of the incoming scan message.
This is the correct approach for sensor processing — transform the scan into
base_link AT THE TIME the scan was captured, not at the latest possible time.
If the transform is not yet available for that timestamp, fall back gracefully
with a short timeout rather than crashing.

Additionally, the slop for ApproximateTimeSynchronizer was 0.15 s. With three
LiDARs running at 10 Hz this is fine, but the queue_size was only 20 which can
overflow during a reset. Increased to 30.
"""

import math

import numpy as np
import rclpy
import tf2_ros
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan

SENSOR_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=5,
)

# Maximum age of a TF transform we are willing to accept (seconds).
# Must be > 0 to allow for slight clock skew between the LiDAR driver and
# the TF broadcaster.
TF_TIMEOUT = Duration(seconds=0.2)


class ScanMerger(Node):

    def __init__(self):
        super().__init__('scan_merger')

        self.declare_parameter('output_frame',      'base_link')
        self.declare_parameter('angle_min',         -math.pi)
        self.declare_parameter('angle_max',          math.pi)
        self.declare_parameter('angle_increment',    math.pi / 360.0)
        self.declare_parameter('range_min',          0.15)
        self.declare_parameter('range_max',          8.0)
        self.declare_parameter('shadow_filter_dist', 0.15)

        self.output_frame      = self.get_parameter('output_frame').value
        self.angle_min         = self.get_parameter('angle_min').value
        self.angle_max         = self.get_parameter('angle_max').value
        self.angle_increment   = self.get_parameter('angle_increment').value
        self.range_min         = self.get_parameter('range_min').value
        self.range_max         = self.get_parameter('range_max').value
        self.shadow_filter_dist = self.get_parameter('shadow_filter_dist').value

        # FIX 3a: use a tf2 buffer with a cache duration long enough to cover
        # the worst-case delay between LiDAR capture and our lookup.
        self.tf_buffer   = tf2_ros.Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        sub_front = Subscriber(
            self, LaserScan, '/lidar/front/filtered_scan', qos_profile=SENSOR_QOS)
        sub_front_right = Subscriber(
            self, LaserScan, '/lidar/front_right/filtered_scan', qos_profile=SENSOR_QOS)
        sub_rear = Subscriber(
            self, LaserScan, '/lidar/rear/filtered_scan', qos_profile=SENSOR_QOS)

        # FIX 3b: increased queue_size to handle reset bursts
        self.sync = ApproximateTimeSynchronizer(
            [sub_front, sub_front_right, sub_rear],
            queue_size=30,
            slop=0.15,
        )
        self.sync.registerCallback(self._on_scans)

        self.pub = self.create_publisher(LaserScan, '/scan', 10)
        self.num_bins = int((self.angle_max - self.angle_min) / self.angle_increment)

        self.get_logger().info(
            f'ScanMerger ready — {self.num_bins} bins, '
            f'{math.degrees(self.angle_min):.0f}° to {math.degrees(self.angle_max):.0f}°'
        )

    def _on_scans(self, front: LaserScan, front_right: LaserScan, rear: LaserScan):
        ranges_per_bin = [[] for _ in range(self.num_bins)]

        for scan in (front, front_right, rear):
            self._merge_scan(scan, ranges_per_bin)

        ranges = np.full(self.num_bins, float('inf'))
        for i, bin_ranges in enumerate(ranges_per_bin):
            if bin_ranges:
                ranges[i] = float(np.median(bin_ranges))

        # Shadow filter
        for i in range(len(ranges)):
            if not (self.range_min < ranges[i] < self.range_max):
                continue
            li = (i - 1) % len(ranges)
            ri = (i + 1) % len(ranges)
            lr = ranges[li] if self.range_min < ranges[li] < self.range_max else float('inf')
            rr = ranges[ri] if self.range_min < ranges[ri] < self.range_max else float('inf')
            if ranges[i] > min(lr, rr) + self.shadow_filter_dist:
                ranges[i] = float('inf')

        latest_stamp = max(
            front.header.stamp,
            front_right.header.stamp,
            rear.header.stamp,
            key=lambda s: s.sec * 10**9 + s.nanosec,
        )

        out = LaserScan()
        out.header.stamp      = latest_stamp
        out.header.frame_id   = self.output_frame
        out.angle_min         = self.angle_min
        out.angle_max         = self.angle_max
        out.angle_increment   = self.angle_increment
        out.time_increment    = front.time_increment
        out.scan_time         = front.scan_time
        out.range_min         = self.range_min
        out.range_max         = self.range_max
        out.ranges            = ranges.tolist()
        self.pub.publish(out)

    def _merge_scan(self, scan: LaserScan, ranges_per_bin: list):
        ranges_np = np.array(scan.ranges, dtype=np.float32)
        valid = np.isfinite(ranges_np) & (ranges_np >= scan.range_min) & (ranges_np <= scan.range_max)
        if not np.any(valid):
            return

        scan_time = Time.from_msg(scan.header.stamp)
        try:
            tf = self.tf_buffer.lookup_transform(
                self.output_frame,
                scan.header.frame_id,
                scan_time,
                timeout=TF_TIMEOUT,
            )
        except tf2_ros.TransformException:
            return

        r = ranges_np[valid]
        angles = scan.angle_min + np.where(valid)[0] * scan.angle_increment
        
        px = r * np.cos(angles)
        py = r * np.sin(angles)
        
        q = tf.transform.rotation
        r00 = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        r01 = 2.0 * (q.x * q.y - q.w * q.z)
        r10 = 2.0 * (q.x * q.y + q.w * q.z)
        r11 = 1.0 - 2.0 * (q.x * q.x + q.z * q.z)
        tx = tf.transform.translation.x
        ty = tf.transform.translation.y

        bx = r00 * px + r01 * py + tx
        by = r10 * px + r11 * py + ty
        
        br = np.sqrt(bx**2 + by**2)
        ba = np.arctan2(by, bx)
        
        mask = (br >= self.range_min) & (br <= self.range_max)
        br = br[mask]
        ba = ba[mask]
        
        indices = ((ba - self.angle_min) / self.angle_increment).astype(int)
        for i, idx in enumerate(indices):
            if 0 <= idx < self.num_bins:
                ranges_per_bin[idx].append(br[i])


def main(args=None):
    rclpy.init(args=args)
    node = ScanMerger()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
