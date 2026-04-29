#!/usr/bin/env python3
"""
cmd_vel_passthrough.py - Priority velocity muxer.
Avoidance (/cmd_vel_auto) overrides teleop (/cmd_vel_input).
Outputs to /cmd_vel.
"""

import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy

from ._utils import ros_main

_CMD_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.RELIABLE,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
)


class CmdVelMuxer(Node):

    def __init__(self):
        super().__init__('cmd_vel_passthrough')

        self.declare_parameter('avoidance_enabled', True)
        self.declare_parameter('danger_timeout', 1.0)
        self.declare_parameter('danger_threshold', 0.05)

        self._avoidance_enabled = self.get_parameter('avoidance_enabled').value
        self._timeout = self.get_parameter('danger_timeout').value
        self._threshold = self.get_parameter('danger_threshold').value

        if isinstance(self._avoidance_enabled, str):
            self._avoidance_enabled = self._avoidance_enabled.lower() == 'true'

        self._avoidance_active = False
        self._last_avoidance_time = 0.0

        self.pub = self.create_publisher(Twist, '/cmd_vel', _CMD_QOS)
        self.create_subscription(Twist, '/cmd_vel_nav2', self._on_teleop, _CMD_QOS)
        self.create_subscription(Twist, '/cmd_vel_auto', self._on_auto, _CMD_QOS)
        self.create_timer(0.1, self._mux_tick)

        self.get_logger().info(
            f'CmdVelMuxer ready - avoidance_enabled={self._avoidance_enabled}'
        )

    def _on_teleop(self, msg: Twist):
        if not self._avoidance_active:
            self.pub.publish(msg)

    def _on_auto(self, msg: Twist):
        if not self._avoidance_enabled:
            return
        magnitude = abs(msg.linear.x) + abs(msg.linear.y) + abs(msg.angular.z)
        if magnitude > self._threshold:
            self._avoidance_active = True
            self._last_avoidance_time = time.monotonic()
            self.pub.publish(msg)

    def _mux_tick(self):
        if self._avoidance_active:
            if time.monotonic() - self._last_avoidance_time > self._timeout:
                self._avoidance_active = False


def main(args=None):
    ros_main(CmdVelMuxer, args)


if __name__ == '__main__':
    main()
