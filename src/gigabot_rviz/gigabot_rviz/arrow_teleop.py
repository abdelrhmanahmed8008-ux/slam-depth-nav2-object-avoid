#!/usr/bin/env python3
"""
arrow_teleop.py - Keyboard teleop using arrow keys.
Publishes to /cmd_vel_input at 10 Hz.
Works in WSL2 terminals.
"""

import os
import sys

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

if os.name == 'nt':
    import msvcrt

    def _getch():
        if msvcrt.kbhit():
            ch = msvcrt.getch()
            if ch in (b'\x00', b'\xe0'):
                ch2 = msvcrt.getch()
                return ch + ch2
            return ch
        return None
else:
    import select

    def _getch():
        dr, _, _ = select.select([sys.stdin], [], [], 0)
        if dr:
            return os.read(sys.stdin.fileno(), 3)
        return None


def _decode_key(raw):
    if raw is None:
        return None
    if os.name != 'nt':
        if len(raw) >= 3 and raw[0] == 27 and raw[1] == 91:
            code = raw[2]
            if code == 65:
                return 'UP'
            if code == 66:
                return 'DOWN'
            if code == 67:
                return 'RIGHT'
            if code == 68:
                return 'LEFT'
        if len(raw) >= 1:
            ch = chr(raw[0])
            if ch in ('+', '-', '=', '_', ' ', 'q', 'Q'):
                return ch
    else:
        if len(raw) == 2:
            if raw == b'\xe0H':
                return 'UP'
            if raw == b'\xe0P':
                return 'DOWN'
            if raw == b'\xe0M':
                return 'RIGHT'
            if raw == b'\xe0K':
                return 'LEFT'
        if len(raw) >= 1:
            ch = chr(raw[0])
            if ch in ('+', '-', '=', '_', ' ', 'q', 'Q'):
                return ch
    return None


class ArrowTeleop(Node):

    def __init__(self):
        super().__init__('arrow_teleop')
        self.declare_parameter('linear_speed', 0.3)
        self.declare_parameter('angular_speed', 0.8)
        self.declare_parameter('output_topic', '/cmd_vel_input')

        self._lin = self.get_parameter('linear_speed').value
        self._ang = self.get_parameter('angular_speed').value
        topic = self.get_parameter('output_topic').value

        self._pub = self.create_publisher(Twist, topic, 10)
        self.create_timer(0.1, self._tick)

        if os.name != 'nt':
            import termios
            import tty

            self._fd = sys.stdin.fileno()
            self._old = termios.tcgetattr(self._fd)
            tty.setcbreak(self._fd)

        self.get_logger().info(
            f'ArrowTeleop ready - UP/DOWN=drive LEFT/RIGHT=turn Q=quit '
            f'publishing to {topic}'
        )

    def _tick(self):
        raw = _getch()
        key = _decode_key(raw)
        cmd = Twist()

        if key == 'UP':
            cmd.linear.x = self._lin
        elif key == 'DOWN':
            cmd.linear.x = -self._lin
        elif key == 'LEFT':
            cmd.angular.z = self._ang
        elif key == 'RIGHT':
            cmd.angular.z = -self._ang
        elif key in ('q', 'Q'):
            self.get_logger().info('ArrowTeleop: quit')
            raise SystemExit(0)

        self._pub.publish(cmd)

    def destroy_node(self):
        if os.name != 'nt':
            try:
                import termios

                termios.tcsetattr(self._fd, termios.TCSADRAIN, self._old)
            except Exception:
                pass
        super().destroy_node()


def entry_point(args=None):
    rclpy.init(args=args)
    node = ArrowTeleop()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main(args=None):
    entry_point(args)


if __name__ == '__main__':
    main()
