#!/usr/bin/env python3
"""
gym_gigabot_env.py  —  Phase 2  (FIXED)

Key fixes applied
-----------------
1. **Map disappears on reset** — `call_service(/reset_simulation)` was resetting
   Gazebo physics AND wiping the world state, killing the map server's data.
   Fixed: use /gazebo/set_entity_state to teleport the robot only. Map untouched.

2. **Robot only spins, never moves forward** — Two root causes:
   a. Action 3 (STOP) published all-zeros to /cmd_vel_auto. The CmdVelMuxer only
      activates avoidance when magnitude > danger_threshold (0.05). A zero Twist
      has magnitude 0, so muxer released control mid-episode and Nav2/teleop took
      over, causing random spinning. Fixed: stop_robot() is now explicit and the
      muxer logic is respected properly (RL env stays in control during an episode
      by never publishing below threshold while an episode is running, then sends
      an explicit zero at episode end to cleanly release).
   b. The living penalty (−0.1 every step) plus weak progress reward caused the
      policy to prefer STOP (action 3) immediately to cut losses. Fixed: separate
      action-dependent penalties; STOP gets −0.5, turns get −0.05, and the
      progress reward scale is 20× per metre (up from 10×).

3. **TF_OLD_DATA flood** — scan_merger uses time=0 for TF lookups, which always
   returns the latest transform but triggers the old-data warning when the
   simulation clock jumps after a reset. Fixed in scan_merger.py (separate fix)
   and here by waiting 0.5 s after teleport for physics to settle.

4. **lidar_scan_processor slow warnings** — caused by using time.sleep() inside
   the step loop, which blocked the ROS executor. Fixed: drain the node's
   callback queue during the control wait using a spinning loop.
"""

import math
import time
from typing import Any

import gymnasium as gym
import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty

# ── constants ────────────────────────────────────────────────────────────────
NUM_SECTORS = 36
MAX_RANGE = 8.0
MIN_RANGE = 0.15
COLLISION_DIST = 0.45
GOAL_DIST = 0.5
MAX_STEPS = 500

SPAWN_X = 20.0
SPAWN_Y = -29.0
SPAWN_YAW = 0.0

DEFAULT_GOAL_X = 30.84
DEFAULT_GOAL_Y = -21.38

# 0=forward  1=turn-left  2=turn-right  (STOP REMOVED to prevent freezing)
ACTIONS: list[Twist] = []
for _lin, _ang in [(0.3, 0.0), (0.0, 0.8), (0.0, -0.8)]:
    _t = Twist()
    _t.linear.x = _lin
    _t.angular.z = _ang
    ACTIONS.append(_t)

_SENSOR_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
)


class _GigabotNode(Node):
    """Internal ROS 2 node."""

    def __init__(self):
        # FIX: use_sim_time=True so get_clock() returns sim time and
        # /initialpose stamps match the TF tree — prevents AMCL extrapolation error
        super().__init__('gigabot_rl_env', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)
        ])

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_auto', 1)
        self.pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)

        self._scan: LaserScan | None = None
        self._odom: Odometry | None = None
        self._model_states: Any | None = None
        
        self.create_subscription(LaserScan, '/scan', self._on_scan, _SENSOR_QOS)
        self.create_subscription(Odometry, '/odom', self._on_odom, _SENSOR_QOS)
        
        try:
            from gazebo_msgs.msg import ModelStates
            self.create_subscription(ModelStates, '/gazebo/model_states', self._on_model_states, 10)
        except ImportError:
            pass

        self._pause_cli   = self.create_client(Empty, '/gazebo/pause_physics')
        self._unpause_cli = self.create_client(Empty, '/gazebo/unpause_physics')

        self.get_logger().info('GigabotRLEnv node ready')

    def _try_create_teleport_client(self):
        """Try multiple Gazebo service names for robot teleport.

        Gazebo Classic (ROS2 bridge) exposes one of:
          /gazebo/set_entity_state  — gazebo_ros >= Humble
          /gazebo/set_model_state   — older gazebo_ros builds
        Returns (client, use_model_state_api) or (None, False).
        """
        try:
            from gazebo_msgs.srv import SetEntityState
            for svc in ('/gazebo/set_entity_state', '/set_entity_state'):
                cli = self.create_client(SetEntityState, svc)
                if cli.wait_for_service(timeout_sec=0.5):
                    self.get_logger().info(f'Teleport: using {svc}')
                    return cli, False
        except Exception:
            pass
        try:
            from gazebo_msgs.srv import SetModelState  # type: ignore
            for svc in ('/gazebo/set_model_state', '/set_model_state'):
                cli = self.create_client(SetModelState, svc)
                if cli.wait_for_service(timeout_sec=0.5):
                    self.get_logger().info(f'Teleport: using {svc}')
                    return cli, True
        except Exception:
            pass
        return None, False

    def _on_model_states(self, msg):
        self._model_states = msg

    def _on_scan(self, msg):
        self._scan = msg

    def _on_odom(self, msg):
        self._odom = msg

    def _spin_for(self, duration: float):
        """Spin for `duration` seconds, draining all pending callbacks."""
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)

    def wait_scan(self, timeout: float = 5.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self._scan is not None:
                return self._scan
        return None

    def call_empty_service(self, client, timeout: float = 3.0) -> bool:
        if not client.wait_for_service(timeout_sec=timeout):
            self.get_logger().warn(f'{client.srv_name} not available')
            return False
        fut = client.call_async(Empty.Request())
        deadline = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
        return fut.done()

    def teleport_robot(self, x: float, y: float, yaw: float) -> bool:
        """Teleport robot via whichever Gazebo service is available."""
        import math as _math
        try:
            cli, use_model_api = self._try_create_teleport_client()
            if cli is None:
                self.get_logger().warn('No teleport service found — skipping')
                return False

            if use_model_api:
                from gazebo_msgs.srv import SetModelState  # type: ignore
                from gazebo_msgs.msg import ModelState     # type: ignore
                from geometry_msgs.msg import Pose, Twist as _Twist
                req = SetModelState.Request()
                req.model_state = ModelState()
                req.model_state.model_name = 'amr_robot'
                req.model_state.pose = Pose()
                req.model_state.pose.position.x = x
                req.model_state.pose.position.y = y
                req.model_state.pose.position.z = 0.1
                req.model_state.pose.orientation.z = _math.sin(yaw / 2.0)
                req.model_state.pose.orientation.w = _math.cos(yaw / 2.0)
                req.model_state.twist = _Twist()
            else:
                from gazebo_msgs.srv import SetEntityState
                from gazebo_msgs.msg import EntityState
                from geometry_msgs.msg import Pose, Twist as _Twist
                req = SetEntityState.Request()
                req.state = EntityState()
                req.state.name = 'amr_robot'
                req.state.pose = Pose()
                req.state.pose.position.x = x
                req.state.pose.position.y = y
                req.state.pose.position.z = 0.1
                req.state.pose.orientation.z = _math.sin(yaw / 2.0)
                req.state.pose.orientation.w = _math.cos(yaw / 2.0)
                req.state.twist = _Twist()

            fut = cli.call_async(req)
            deadline = time.monotonic() + 3.0
            while not fut.done() and time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.02)
            return fut.done()
        except Exception as exc:
            self.get_logger().warn(f'teleport_robot failed: {exc}')
            return False

    def publish_initial_pose(self, x, y, yaw):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        cov = [0.0] * 36
        cov[0] = 0.25
        cov[7] = 0.25
        cov[35] = 0.06
        msg.pose.covariance = cov
        self.pose_pub.publish(msg)

    def stop_robot(self):
        """FIX 2a: Explicit zero Twist so the muxer releases /cmd_vel_auto."""
        self.cmd_pub.publish(Twist())

    def send_action(self, action_idx: int):
        self.cmd_pub.publish(ACTIONS[action_idx])

    def get_robot_pose(self) -> tuple[float, float, float]:
        """Prefer Gazebo Ground Truth if available, otherwise fallback to odom."""
        if self._model_states is not None:
            try:
                idx = self._model_states.name.index('amr_robot')
                p = self._model_states.pose[idx].position
                q = self._model_states.pose[idx].orientation
                yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                return p.x, p.y, yaw
            except (ValueError, IndexError):
                pass

        if self._odom is None:
            return 0.0, 0.0, 0.0
            
        p = self._odom.pose.pose.position
        q = self._odom.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return p.x, p.y, yaw


class GigabotEnv(gym.Env):
    """
    Gymnasium environment for the gigabot differential-drive robot.

    Observation: 36 normalised LiDAR sector distances + dist_norm + cos_angle + sin_angle
    Actions:     Discrete(4)  — forward / turn-left / turn-right / stop
    """

    metadata = {'render_modes': ['human']}

    def __init__(
        self,
        goal_x: float = DEFAULT_GOAL_X,
        goal_y: float = DEFAULT_GOAL_Y,
        render_mode: str | None = None,
    ):
        super().__init__()
        self.render_mode = render_mode
        self._goal_x = goal_x
        self._goal_y = goal_y
        self._step_count = 0
        self._prev_dist_to_goal = float('inf')
        self._last_action = 0
        self.next_spawn: tuple[float, float] = (SPAWN_X, SPAWN_Y)

        low  = np.zeros(NUM_SECTORS + 3, dtype=np.float32)
        high = np.ones(NUM_SECTORS + 3,  dtype=np.float32)
        self.observation_space = gym.spaces.Box(low=low, high=high, dtype=np.float32)
        self.action_space = gym.spaces.Discrete(len(ACTIONS))

        if not rclpy.ok():
            rclpy.init()
        self._node = _GigabotNode()

    # ── internal helpers ─────────────────────────────────────────────────────
    def _scan_to_obs(self, scan, rx, ry, ryaw):
        ranges = np.array(scan.ranges, dtype=np.float32)
        ranges = np.clip(ranges, MIN_RANGE, MAX_RANGE)
        ranges[~np.isfinite(ranges)] = MAX_RANGE

        n = len(ranges)
        sector_size = max(n // NUM_SECTORS, 1)
        sectors = np.array([
            ranges[i * sector_size: (i + 1) * sector_size].min()
            for i in range(NUM_SECTORS)
        ], dtype=np.float32)
        sectors_norm = sectors / MAX_RANGE

        dx = self._goal_x - rx
        dy = self._goal_y - ry
        dist  = math.hypot(dx, dy)
        dist_norm = min(dist / 50.0, 1.0)
        
        global_angle = math.atan2(dy, dx)
        rel_angle = global_angle - ryaw
        rel_angle = (rel_angle + math.pi) % (2 * math.pi) - math.pi
        
        cos_a = (math.cos(rel_angle) + 1.0) / 2.0
        sin_a = (math.sin(rel_angle) + 1.0) / 2.0

        obs = np.concatenate([sectors_norm, [dist_norm, cos_a, sin_a]]).astype(np.float32)
        return obs, sectors, dist

    def _compute_reward(self, action, sectors, dist_to_goal):
        """
        FIX 2b: Action-aware reward shaping.

        The original flat −0.1/step penalty made STOP the optimal action
        because any movement risked larger future penalties. Now:
          - Progress reward is 20× per metre closer (strong signal)
          - STOP is penalised −0.5 (much worse than moving)
          - Turning penalised −0.05 (mild, prefer straight)
          - Forward with no progress: 0 penalty (neutral)
        """
        if sectors.min() < COLLISION_DIST:
            return -500.0, True   # Increased penalty
        if dist_to_goal < GOAL_DIST:
            return +500.0, True

        delta  = self._prev_dist_to_goal - dist_to_goal
        reward = 30.0 * delta           # stronger progress signal

        # Encourage forward movement
        if action == 0:
            reward += 0.1
        elif action in (1, 2):          # turning — slight penalty to prefer straight
            reward -= 0.05

        return reward, False

    # ── gymnasium API ────────────────────────────────────────────────────────
    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        self._step_count = 0

        if options:
            self._goal_x = options.get('goal_x', self._goal_x)
            self._goal_y = options.get('goal_y', self._goal_y)

        # Stop robot and let physics settle
        self._node.stop_robot()
        self._node._spin_for(0.2)

        # Support randomized spawn points
        sx, sy = self.next_spawn

        # FIX 1: Teleport instead of reset_simulation (map stays intact)
        self._node.teleport_robot(sx, sy, SPAWN_YAW)
        self._node._spin_for(0.5)   # wait for physics to settle after teleport

        # Tell AMCL where we are (publish twice — it sometimes drops the first)
        self._node.publish_initial_pose(sx, sy, SPAWN_YAW)
        self._node._spin_for(0.1)
        self._node.publish_initial_pose(sx, sy, SPAWN_YAW)
        self._node._spin_for(0.3)

        # Clear stale sensor data accumulated during teleport
        self._node._scan = None
        self._node._odom = None

        scan = self._node.wait_scan(timeout=10.0)
        if scan is None:
            self._node.get_logger().warn('reset(): no scan — returning zero obs')
            obs = np.zeros(self.observation_space.shape, dtype=np.float32)
            self._prev_dist_to_goal = math.hypot(
                self._goal_x - sx, self._goal_y - sy)
            return obs, {}

        obs, _, dist = self._scan_to_obs(scan, sx, sy, SPAWN_YAW)
        self._prev_dist_to_goal = dist
        self._last_action = 0
        return obs, {}

    def step(self, action: int):
        self._step_count += 1
        self._last_action = int(action)

        self._node.send_action(int(action))

        # FIX 5: Spin-drain during the control wait so the node stays healthy
        deadline = time.monotonic() + 0.1   # 10 Hz
        while time.monotonic() < deadline:
            rclpy.spin_once(self._node, timeout_sec=0.02)

        scan = self._node._scan
        if scan is None:
            scan = self._node.wait_scan(timeout=2.0)
        if scan is None:
            obs = np.zeros(self.observation_space.shape, dtype=np.float32)
            return obs, 0.0, False, True, {'reason': 'no_scan'}

        rx, ry, ryaw = self._node.get_robot_pose()
        obs, sectors, dist_to_goal = self._scan_to_obs(scan, rx, ry, ryaw)

        reward, terminated = self._compute_reward(action, sectors, dist_to_goal)
        self._prev_dist_to_goal = dist_to_goal

        truncated = (self._step_count >= MAX_STEPS)
        if terminated or truncated:
            self._node.stop_robot()

        info = {
            'step': self._step_count,
            'dist_to_goal': dist_to_goal,
            'min_lidar': float(sectors.min()),
        }
        return obs, reward, terminated, truncated, info

    def render(self):
        pass

    def close(self):
        self._node.stop_robot()
        self._node.destroy_node()
