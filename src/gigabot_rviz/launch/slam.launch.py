import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg = get_package_share_directory('gigabot_rviz')

    try:
        slam_toolbox_dir = get_package_share_directory('slam_toolbox')
    except Exception:
        slam_toolbox_dir = '/opt/ros/humble/share/slam_toolbox'

    online_async_launch = os.path.join(
        slam_toolbox_dir, 'launch', 'online_async_launch.py'
    )

    declare_sim = DeclareLaunchArgument('use_sim_time', default_value='true')

    # ← FIXED: pkg was undefined before, and slam_params was never passed
    slam_params = os.path.join(pkg, 'config', 'mapper_params_online_sync.yaml')

    slam_toolbox = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(online_async_launch),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'slam_params_file': slam_params,
        }.items(),
    )

    return LaunchDescription([
        declare_sim,
        slam_toolbox,
    ])