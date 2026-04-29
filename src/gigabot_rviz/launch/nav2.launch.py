import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, TimerAction, LogInfo
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression

SPAWN_X = -3.0
SPAWN_Y = 1.0
SPAWN_YAW = 1.57


def generate_launch_description():
    pkg = get_package_share_directory('gigabot_rviz')
    try:
        nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    except Exception:
        nav2_bringup_dir = '/opt/ros/humble/share/nav2_bringup'

    bringup_launch = os.path.join(nav2_bringup_dir, 'launch', 'bringup_launch.py')
    nav2_params = os.path.join(pkg, 'config', 'nav2_params.yaml')

    declare_map = DeclareLaunchArgument('map', default_value=os.path.join(
        os.path.expanduser('~'), 'gigabot_maps', 'gigabot_map.yaml'))
    declare_sim = DeclareLaunchArgument('use_sim_time', default_value='true')

    expanded_map = PythonExpression([
        "'",
        LaunchConfiguration('map'),
        "'.replace('~', '",
        os.path.expanduser('~'),
        "', 1) if '",
        LaunchConfiguration('map'),
        "'.startswith('~') else '",
        LaunchConfiguration('map'),
        "'",
    ])

    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(bringup_launch),
        launch_arguments={
            'map': expanded_map,
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'params_file': nav2_params,
            'autostart': 'True',
            'use_composition': 'False',
            'use_respawn': 'False',
            'use_namespace': 'False',
            'slam': 'False',
        }.items(),
    )

    delayed_nav2 = TimerAction(period=15.0, actions=[nav2_bringup])

    log_ready = TimerAction(
        period=18.0,
        actions=[LogInfo(
            msg='Nav2 active - use 2D Pose Estimate in RViz then send a Nav2 Goal'
        )],
    )

    return LaunchDescription([
        declare_map,
        declare_sim,
        delayed_nav2,
        log_ready,
    ])
