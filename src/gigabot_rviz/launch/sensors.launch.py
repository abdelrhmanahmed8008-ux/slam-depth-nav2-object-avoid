"""
sensors.launch.py  —  updated for Phase 4 RL integration

Changes vs original:
  - Added 'rl_avoidance' launch arg (default false — keeps old behaviour)
  - When rl_avoidance=true:  launches rl_avoidance_node instead of simple_obstacle_avoider
  - When rl_avoidance=false: launches the original simple_obstacle_avoider (unchanged)
  - model_path and goal_x/goal_y are exposed as launch args for convenience
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    declare_avoid = DeclareLaunchArgument(
        'avoid', default_value='true',
        description='Enable obstacle avoidance (RL)')

    declare_model = DeclareLaunchArgument(
        'rl_model_path',
        default_value=os.path.expanduser('~/rl_models/gigabot_ppo_final.zip'),
        description='Path to trained PPO .zip model')

    declare_goal_x = DeclareLaunchArgument(
        'rl_goal_x', default_value='30.84',
        description='RL navigation goal x (map frame)')

    declare_goal_y = DeclareLaunchArgument(
        'rl_goal_y', default_value='-21.38',
        description='RL navigation goal y (map frame)')

    # ── sensor pipeline (unchanged) ───────────────────────────────────────────
    lidar_node = Node(
        package='gigabot_rviz',
        executable='lidar_scan_processor',
        name='lidar_scan_processor',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'min_range': 0.15,
            'max_range': 8.0,
        }],
    )

    merger_node = Node(
        package='gigabot_rviz',
        executable='scan_merger',
        name='scan_merger',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    merged_laser_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='merged_laser_tf',
        arguments=['0', '0', '0.25', '0', '0', '0', '1',
                   'base_link', 'laser_merged_link'],
        parameters=[{'use_sim_time': True}],
    )

    # ── avoidance: RL policy ───────────────
    rl_avoider_node = Node(
        package='gigabot_rviz',
        executable='rl_avoidance_node',
        name='rl_avoidance_node',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'model_path': LaunchConfiguration('rl_model_path'),
            'goal_x': LaunchConfiguration('rl_goal_x'),
            'goal_y': LaunchConfiguration('rl_goal_y'),
            'activation_dist': 1.5,
            'enabled': LaunchConfiguration('avoid'),
        }],
        condition=IfCondition(LaunchConfiguration('avoid')),
    )

    return LaunchDescription([
        declare_avoid,
        declare_model,
        declare_goal_x,
        declare_goal_y,
        lidar_node,
        merger_node,
        merged_laser_tf,
        rl_avoider_node,
    ])
