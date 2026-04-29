#!/usr/bin/env python3
"""
depth_viewer.py
Opens a single OpenCV window showing a 2x2 grid of depth colormaps.
Subscribes to /{prefix}/depth/image_raw (32FC1 float depth from Gazebo).
Press Q or Esc to close.
"""

import threading

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import Image

PREFIXES = ['front_left', 'front_right', 'back_left', 'back_right']
LABELS = ['front left', 'front right', 'back left', 'back right']

_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
)


def _blank(label: str, w: int, h: int) -> np.ndarray:
    img = np.full((h, w, 3), 30, dtype=np.uint8)
    cv2.putText(
        img,
        f'waiting: {label}',
        (10, h // 2),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.55,
        (100, 100, 100),
        1,
        cv2.LINE_AA,
    )
    return img


class DepthViewer(Node):

    def __init__(self):
        super().__init__('depth_viewer')
        self.declare_parameter('cell_width', 320)
        self.declare_parameter('cell_height', 240)
        self.declare_parameter('fps_cap', 15)
        self.declare_parameter('max_range', 8.0)

        self._cw = int(self.get_parameter('cell_width').value)
        self._ch = int(self.get_parameter('cell_height').value)
        self._fps = int(self.get_parameter('fps_cap').value)
        self._max_range = float(self.get_parameter('max_range').value)

        self._bridge = CvBridge()
        self._lock = threading.Lock()
        self._frames = {p: None for p in PREFIXES}

        for prefix in PREFIXES:
            topic = f'/{prefix}/depth/image_raw'
            self.create_subscription(
                Image,
                topic,
                lambda msg, p=prefix: self._on_depth(p, msg),
                _QOS,
            )
            self.get_logger().info(f'Subscribed -> {topic}')

        self.create_timer(1.0 / self._fps, self._display_tick)
        self.get_logger().info(
            f'DepthViewer ready - {self._cw * 2 + 4}x{self._ch * 2 + 4} @ {self._fps} FPS'
        )

    def _on_depth(self, prefix: str, msg: Image) -> None:
        try:
            depth = self._bridge.imgmsg_to_cv2(msg, desired_encoding='32FC1')
            depth_clipped = np.clip(depth, 0.0, self._max_range)
            norm = ((1.0 - depth_clipped / self._max_range) * 255).astype(np.uint8)
            bgr = cv2.applyColorMap(norm, cv2.COLORMAP_HOT)
            invalid = ~np.isfinite(depth) | (depth <= 0.0)
            bgr[invalid] = 0
            if bgr.shape[1] != self._cw or bgr.shape[0] != self._ch:
                bgr = cv2.resize(bgr, (self._cw, self._ch), interpolation=cv2.INTER_LINEAR)
        except Exception as exc:
            self.get_logger().warn(f'[{prefix}] {exc}', throttle_duration_sec=5.0)
            return
        with self._lock:
            self._frames[prefix] = bgr

    def _draw_label(self, img: np.ndarray, label: str) -> np.ndarray:
        out = img.copy()
        font = cv2.FONT_HERSHEY_SIMPLEX
        scale = 0.55
        (tw, th), bl = cv2.getTextSize(label, font, scale, 1)
        cv2.rectangle(out, (4, 4), (12 + tw, 14 + th + bl), (0, 0, 0), cv2.FILLED)
        cv2.putText(
            out,
            label,
            (8, 10 + th),
            font,
            scale,
            (255, 255, 255),
            1,
            cv2.LINE_AA,
        )
        return out

    def _display_tick(self) -> None:
        with self._lock:
            frames = {
                p: (f.copy() if f is not None else None)
                for p, f in self._frames.items()
            }

        cells = []
        for i, prefix in enumerate(PREFIXES):
            cell = frames[prefix] if frames[prefix] is not None else _blank(LABELS[i], self._cw, self._ch)
            cells.append(self._draw_label(cell, LABELS[i]))

        gap = 4
        row0 = np.concatenate(
            [cells[0], np.zeros((self._ch, gap, 3), dtype=np.uint8), cells[1]],
            axis=1,
        )
        row1 = np.concatenate(
            [cells[2], np.zeros((self._ch, gap, 3), dtype=np.uint8), cells[3]],
            axis=1,
        )
        divider = np.zeros((gap, row0.shape[1], 3), dtype=np.uint8)
        grid = np.concatenate([row0, divider, row1], axis=0)

        cv2.imshow('Gigabot Depth View', grid)
        key = cv2.waitKey(1) & 0xFF
        if key in (ord('q'), ord('Q'), 27):
            self.get_logger().info('Depth viewer closed.')
            cv2.destroyAllWindows()
            raise SystemExit(0)


def main(args=None):
    rclpy.init(args=args)
    node = DepthViewer()
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
