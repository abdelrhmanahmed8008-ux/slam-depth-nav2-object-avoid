#!/usr/bin/env python3
"""
train_rl.py  —  Phase 3
Trains a PPO policy for gigabot obstacle avoidance using stable-baselines3.

Place this file at:
    src/gigabot_rviz/scripts/train_rl.py

Run (after colcon build + sourcing):
    python3 ~/gigabot_rviz/src/gigabot_rviz/scripts/train_rl.py

Requirements (install once):
    pip install stable-baselines3[extra] gymnasium --break-system-packages

The script saves checkpoints every SAVE_FREQ steps to ~/rl_models/
and a final policy to ~/rl_models/gigabot_ppo_final.zip
"""

import os
import sys
import time

import rclpy

# ── make sure the gigabot_rviz package is importable ─────────────────────────
# This is needed when running the script directly (not via ros2 run).
_pkg_src = os.path.expanduser('~/gigabot_rviz/install/gigabot_rviz/lib/python3.10/site-packages')
if os.path.isdir(_pkg_src) and _pkg_src not in sys.path:
    sys.path.insert(0, _pkg_src)

from gigabot_rviz.gym_gigabot_env import GigabotEnv  # noqa: E402

try:
    from stable_baselines3 import PPO
    from stable_baselines3.common.callbacks import (
        BaseCallback,
        CheckpointCallback,
        EvalCallback,
    )
    from stable_baselines3.common.monitor import Monitor
except ImportError:
    print('ERROR: stable-baselines3 not found.')
    print('Install with:  pip install stable-baselines3[extra] --break-system-packages')
    sys.exit(1)

# ── configuration ─────────────────────────────────────────────────────────────
TOTAL_TIMESTEPS = 1_000_000   # increase to 3M for a polished policy
SAVE_FREQ = 50_000             # save checkpoint every N steps
MODEL_DIR = os.path.expanduser('~/rl_models')
LOG_DIR = os.path.expanduser('~/rl_logs')

# Goal positions to cycle through during training (more variety = better generalisation)
TRAINING_GOALS = [
    (30.84, -21.38), (25.0, -22.0), (28.0, -26.0), (35.0, -24.0), (22.0, -20.0),
    (15.0, -35.0), (45.0, -15.0), (10.0, -10.0), (50.0, -40.0), (30.0, -45.0)
]

# Random start positions to prevent the robot from only learning one area
TRAINING_SPAWNS = [
    (20.0, -29.0), (25.0, -35.0), (35.0, -20.0), (15.0, -25.0), (40.0, -30.0)
]


class GoalCycleCallback(BaseCallback):
    """Switch to a new random goal at the start of each episode."""

    def __init__(self, env: GigabotEnv, goals: list, verbose: int = 0):
        super().__init__(verbose)
        self._env = env
        self._goals = goals
        self._rng = __import__('random').Random()

    def _on_step(self) -> bool:
        # The Monitor wrapper exposes episode info via self.locals['infos']
        for info in self.locals.get('infos', []):
            if info.get('episode'):
                # Pick new random Goal AND new random Spawn
                gx, gy = self._rng.choice(TRAINING_GOALS)
                sx, sy = self._rng.choice(TRAINING_SPAWNS)
                
                self._env._goal_x = gx
                self._env._goal_y = gy
                
                # We need to tell the Gym environment where to spawn next time it resets
                # I will add a 'next_spawn' attribute to the env
                self._env.next_spawn = (sx, sy)
                
                if self.verbose:
                    print(f'[GoalCycle] New Episode: Spawn({sx:.1f}, {sy:.1f}) -> Goal({gx:.1f}, {gy:.1f})')
        return True


class LoggingCallback(BaseCallback):
    """Print episode stats to console."""

    def __init__(self, verbose: int = 1):
        super().__init__(verbose)
        self._ep_rewards: list[float] = []
        self._ep_lengths: list[int] = []

    def _on_step(self) -> bool:
        for info in self.locals.get('infos', []):
            ep = info.get('episode')
            if ep:
                self._ep_rewards.append(ep['r'])
                self._ep_lengths.append(ep['l'])
                if len(self._ep_rewards) % 10 == 0:
                    n = min(10, len(self._ep_rewards))
                    mean_r = sum(self._ep_rewards[-n:]) / n
                    mean_l = sum(self._ep_lengths[-n:]) / n
                    print(
                        f'[Episode {len(self._ep_rewards):4d}] '
                        f'mean_reward(10ep)={mean_r:7.1f}  '
                        f'mean_len(10ep)={mean_l:5.0f}  '
                        f'timestep={self.num_timesteps:,}'
                    )
        return True


def main():
    os.makedirs(MODEL_DIR, exist_ok=True)
    os.makedirs(LOG_DIR, exist_ok=True)

    print('Initialising ROS 2...')
    rclpy.init()

    print('Creating GigabotEnv...')
    env = GigabotEnv(
        goal_x=TRAINING_GOALS[0][0],
        goal_y=TRAINING_GOALS[0][1],
    )
    # Wrap with Monitor for episode statistics
    env = Monitor(env, filename=os.path.join(LOG_DIR, 'monitor.csv'))

    # ── model ─────────────────────────────────────────────────────────────────
    # Check for existing checkpoint to resume training
    resume_path = os.path.join(MODEL_DIR, 'gigabot_ppo_latest.zip')
    if os.path.exists(resume_path):
        print(f'Resuming from {resume_path}')
        try:
            print(f"Attempting to resume from {resume_path}...")
            model = PPO.load(resume_path, env=env, tensorboard_log=LOG_DIR)
            # Update the learning rate in case we changed it
            model.learning_rate = 1e-3
        except ValueError as e:
            print(f"Model mismatch ({e}). Starting fresh PPO model instead.")
            model = PPO(
                policy='MlpPolicy',
                env=env,
                verbose=0,
                learning_rate=1e-3,
                n_steps=2048,
                batch_size=64,
                n_epochs=10,
                gamma=0.99,
                gae_lambda=0.95,
                clip_range=0.2,
                ent_coef=0.05,
                tensorboard_log=LOG_DIR,
                policy_kwargs={'net_arch': [256, 256]}
            )
        except Exception as e:
            print(f"Could not load model: {e}. Starting fresh.")
            model = PPO(policy='MlpPolicy', env=env, verbose=0, learning_rate=1e-3, tensorboard_log=LOG_DIR)
    else:
        print("Starting fresh PPO model")
        model = PPO(
            policy='MlpPolicy',
            env=env,
            verbose=0,
            learning_rate=1e-3,
            n_steps=2048,
            batch_size=64,
            n_epochs=10,
            gamma=0.99,
            gae_lambda=0.95,
            clip_range=0.2,
            ent_coef=0.05,
            tensorboard_log=LOG_DIR,
            policy_kwargs={'net_arch': [256, 256]}
        )

    # ── callbacks ─────────────────────────────────────────────────────────────────
    checkpoint_cb = CheckpointCallback(
        save_freq=SAVE_FREQ,
        save_path=MODEL_DIR,
        name_prefix='gigabot_ppo',
        verbose=1,
    )
    goal_cb = GoalCycleCallback(env.env, TRAINING_GOALS, verbose=1)  # env.env = unwrapped
    log_cb = LoggingCallback(verbose=1)

    # ── train ─────────────────────────────────────────────────────────────────
    print(f'Training for {TOTAL_TIMESTEPS:,} timesteps...')
    print(f'Checkpoints → {MODEL_DIR}')
    print(f'TensorBoard → tensorboard --logdir {LOG_DIR}')
    print()
    t0 = time.monotonic()
    try:
        model.learn(
            total_timesteps=TOTAL_TIMESTEPS,
            callback=[checkpoint_cb, goal_cb, log_cb],
            reset_num_timesteps=not os.path.exists(resume_path),
            tb_log_name='PPO_gigabot',
        )
    except KeyboardInterrupt:
        print('\nTraining interrupted — saving current model...')

    # ── save final model ───────────────────────────────────────────────────────
    final_path = os.path.join(MODEL_DIR, 'gigabot_ppo_final.zip')
    latest_path = os.path.join(MODEL_DIR, 'gigabot_ppo_latest.zip')
    model.save(final_path)
    model.save(latest_path)
    elapsed = time.monotonic() - t0
    print(f'\nDone in {elapsed/60:.1f} min.  Model saved to: {final_path}')
    env.close()


if __name__ == '__main__':
    main()
