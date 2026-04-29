#!/usr/bin/env python3
"""
rl_avoidance_node.py  —  Phase 4
Loads a trained PPO policy and publishes velocity commands to /cmd_vel_auto.
The existing CmdVelMuxer gives /cmd_vel_auto priority over Nav2 teleop,
so Nav2 handles global planning while this node handles local avoidance.

Drop this file into:
    src/gigabot_rviz/gigabot_rviz/rl_avoidance_node.py

Then add the entry point in setup.py (see README section) and rebuild.
"""

import math
import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import LaserScan



try:
    from stable_baselines3 import PPO
except ImportError:
    raise ImportError(
        'stable-baselines3 not installed.\n'
        'Run:  pip install stable-baselines3 --break-system-packages'
    )

# ── must match gym_gigabot_env.py constants exactly ───────────────────────────
NUM_SECTORS = 36
MAX_RANGE = 8.0
MIN_RANGE = 0.15
COLLISION_DIST = 0.35

# Discrete actions (0=forward, 1=left, 2=right)
_ACTIONS: list[Twist] = []
for _lin, _ang in [(0.3, 0.0), (0.0, 0.8), (0.0, -0.8)]:
    _t = Twist()
    _t.linear.x = _lin
    _t.angular.z = _ang
    _ACTIONS.append(_t)

_SENSOR_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
)


class RLAvoidanceNode(Node):
    """
    Runs the trained RL policy at 10 Hz.

    Parameters
    ----------
    model_path : str
        Absolute path to the .zip file saved by train_rl.py.
        Default: ~/rl_models/gigabot_ppo_final.zip

    goal_x, goal_y : float
        Current navigation goal (can be updated by republishing to /rl_goal).
        Defaults to the same position used during training.

    activation_dist : float
        RL agent takes over when ANY LiDAR sector is closer than this (metres).
        When all sectors are clear, /cmd_vel_auto is silent and Nav2 drives.

    enabled : bool
        Master on/off switch. Can be set as a ROS parameter.
    """

    def __init__(self):
        super().__init__('rl_avoidance_node')

        # ── declare parameters ────────────────────────────────────────────────
        self.declare_parameter(
            'model_path',
            os.path.expanduser('~/rl_models/gigabot_ppo_final.zip'),
        )
        self.declare_parameter('goal_x', 30.84)
        self.declare_parameter('goal_y', -21.38)
        self.declare_parameter('activation_dist', 1.5)   # metres
        self.declare_parameter('enabled', True)
        self.declare_parameter('control_freq', 10.0)     # Hz

        model_path = self.get_parameter('model_path').value
        self._goal_x: float = self.get_parameter('goal_x').value
        self._goal_y: float = self.get_parameter('goal_y').value
        self._activation_dist: float = self.get_parameter('activation_dist').value
        self._enabled: bool = self.get_parameter('enabled').value
        freq: float = self.get_parameter('control_freq').value

        # ── load model ────────────────────────────────────────────────────────
        if not os.path.isfile(model_path):
            self.get_logger().error(
                f'Model file not found: {model_path}\n'
                f'Run train_rl.py first to generate it.'
            )
            raise FileNotFoundError(model_path)

        self.get_logger().info(f'Loading RL model from {model_path}')
        self._model = PPO.load(model_path)
        self.get_logger().info('RL model loaded successfully')

        # ── state ─────────────────────────────────────────────────────────────
        self._latest_scan: LaserScan | None = None
        self._robot_x: float = 21.36
        self._robot_y: float = -29.81
        self._robot_yaw: float = 0.0
        self._rl_active: bool = False
        self._last_action_time: float = 0.0

        # ── pub / sub ─────────────────────────────────────────────────────────
        self._cmd_pub = self.create_publisher(Twist, '/cmd_vel_auto', 1)

        self.create_subscription(
            LaserScan, '/scan', self._on_scan, _SENSOR_QOS)
        self.create_subscription(
            Odometry, '/odom', self._on_odom, _SENSOR_QOS)

        # Allow goal to be updated at runtime via:
        #   ros2 topic pub /rl_goal geometry_msgs/msg/Point "{x: 30.0, y: -21.0}"
        from geometry_msgs.msg import Point
        self.create_subscription(
            Point, '/rl_goal', self._on_goal, 10)

        # ── control timer ─────────────────────────────────────────────────────
        self.create_timer(1.0 / freq, self._control_tick)

        self.get_logger().info(
            f'RLAvoidanceNode ready  |  activation_dist={self._activation_dist}m  '
            f'|  goal=({self._goal_x:.1f}, {self._goal_y:.1f})  '
            f'|  enabled={self._enabled}'
        )

    # ── callbacks ─────────────────────────────────────────────────────────────
    def _on_scan(self, msg: LaserScan):
        self._latest_scan = msg

    def _on_odom(self, msg: Odometry):
        self._robot_x = msg.pose.pose.position.x
        self._robot_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self._robot_yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def _on_goal(self, msg):
        self._goal_x = msg.x
        self._goal_y = msg.y
        self.get_logger().info(
            f'RL goal updated → ({self._goal_x:.2f}, {self._goal_y:.2f})')

    # ── main control loop ─────────────────────────────────────────────────────
    def _control_tick(self):
        if not self._enabled or self._latest_scan is None:
            return

        obs, sectors = self._build_obs()
        min_sector = sectors.min()

        # ── decide whether RL should be active ────────────────────────────────
        if min_sector < self._activation_dist:
            if not self._rl_active:
                self.get_logger().info(
                    f'RL active: nearest obstacle {min_sector:.2f}m')
            self._rl_active = True
        else:
            if self._rl_active:
                self.get_logger().info('RL inactive: path clear')
                self._cmd_pub.publish(Twist())  # release cmd_vel_auto
            self._rl_active = False
            return

        # ── run policy ────────────────────────────────────────────────────────
        action, _ = self._model.predict(obs, deterministic=True)
        cmd = _ACTIONS[int(action)]
        self._cmd_pub.publish(cmd)
        self._last_action_time = time.monotonic()

        self.get_logger().debug(
            f'RL action={int(action)}  '
            f'lin={cmd.linear.x:.2f}  ang={cmd.angular.z:.2f}  '
            f'min_lidar={min_sector:.2f}m'
        )

    # ── observation builder (must match gym_gigabot_env.py) ───────────────────
    def _build_obs(self) -> tuple[np.ndarray, np.ndarray]:
        scan = self._latest_scan
        ranges = np.array(scan.ranges, dtype=np.float32)
        ranges = np.clip(ranges, MIN_RANGE, MAX_RANGE)
        ranges[~np.isfinite(ranges)] = MAX_RANGE

        n = len(ranges)
        sector_size = n / NUM_SECTORS
        sectors = np.array([
            ranges[int(i * sector_size):int((i + 1) * sector_size)].min()
            for i in range(NUM_SECTORS)
        ], dtype=np.float32)
        sectors_norm = sectors / MAX_RANGE

        dx = self._goal_x - self._robot_x
        dy = self._goal_y - self._robot_y
        dist = math.hypot(dx, dy)
        dist_norm = min(dist / 50.0, 1.0)
        
        global_angle = math.atan2(dy, dx)
        rel_angle = global_angle - self._robot_yaw
        rel_angle = (rel_angle + math.pi) % (2 * math.pi) - math.pi
        
        cos_a = (math.cos(rel_angle) + 1.0) / 2.0
        sin_a = (math.sin(rel_angle) + 1.0) / 2.0

        obs = np.concatenate([
            sectors_norm,
            [dist_norm, cos_a, sin_a],
        ]).astype(np.float32)
        return obs, sectors


def main(args=None):
    rclpy.init(args=args)
    node = RLAvoidanceNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
