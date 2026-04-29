import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('gigabot_rviz')

    declare_nav2 = DeclareLaunchArgument('nav2', default_value='false')
    declare_slam = DeclareLaunchArgument('slam', default_value='false')
    declare_teleop = DeclareLaunchArgument('teleop', default_value='false')
    declare_avoid = DeclareLaunchArgument(
        'avoid', default_value='true',
        description='Enable rl_avoidance_node')
    declare_depth = DeclareLaunchArgument(
        'depth', default_value='false',
        description='Open depth viewer window')
    declare_map = DeclareLaunchArgument(
        'map',
        default_value=os.path.join(
            os.path.expanduser('~'), 'gigabot_maps', 'gigabot_map_new1.yaml'),
        description='Map yaml for Nav2')
    # add this declaration
    declare_headless = DeclareLaunchArgument('headless', default_value='false')
    

   
    log_mode = LogInfo(
        msg=['Launching gigabot_rviz - nav2=', LaunchConfiguration('nav2'),
             ' slam=', LaunchConfiguration('slam'),
             ' depth=', LaunchConfiguration('depth')])

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg, 'launch', 'gazebo.launch.py')),
        launch_arguments={
            'use_sim_time': 'true',
            'teleop': LaunchConfiguration('teleop'),
            'headless': LaunchConfiguration('headless'),
        }.items(),
    )

    sensors_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg, 'launch', 'sensors.launch.py')),
        launch_arguments={
            'avoid': LaunchConfiguration('avoid'),
        }.items(),
    )

    cmd_vel_node = Node(
        package='gigabot_rviz',
        executable='cmd_vel_passthrough',
        name='cmd_vel_passthrough',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    rviz_node = Node(
        package='rviz2', executable='rviz2', name='rviz2',
        output='screen',
        arguments=['-d', os.path.join(pkg, 'rviz', 'nav.rviz')],
        parameters=[{'use_sim_time': True}],
    )

    depth_viewer_node = Node(
        package='gigabot_rviz',
        executable='depth_viewer',
        name='depth_viewer',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'cell_width': 320,
            'cell_height': 240,
            'fps_cap': 15,
        }],
        condition=IfCondition(LaunchConfiguration('depth')),
    )

    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg, 'launch', 'slam.launch.py')),
        launch_arguments={'use_sim_time': 'true'}.items(),
        condition=IfCondition(LaunchConfiguration('slam')),
    )

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg, 'launch', 'nav2.launch.py')),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'use_sim_time': 'true',
        }.items(),
        condition=IfCondition(LaunchConfiguration('nav2')),
    )

    return LaunchDescription([
        declare_nav2,
        declare_slam,
        declare_teleop,
        declare_avoid,
        declare_depth,
        declare_map,
        log_mode,
        gazebo_launch,
        sensors_launch,
        cmd_vel_node,
        rviz_node,
        depth_viewer_node,
        slam_launch,
        nav2_launch,
        declare_headless,
    ])
