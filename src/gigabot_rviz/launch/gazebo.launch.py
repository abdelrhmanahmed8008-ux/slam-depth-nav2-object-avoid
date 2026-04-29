import os

from ament_index_python import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription,
    SetEnvironmentVariable, TimerAction
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_name = 'gigabot_rviz'
    pkg_share = get_package_share_directory(pkg_name)

    declare_gazebo_engine_arg = DeclareLaunchArgument(
        'gazebo_engine', default_value='classic',
        description='Gazebo engine: classic or ignition'
    )

    declare_world_arg = DeclareLaunchArgument(
        'world_file',
        default_value=os.path.join(pkg_share, 'worlds', 'worldforGazebo.world'),
        description='World file (default uses .world for classic)'
    )

    declare_teleop_arg = DeclareLaunchArgument(
        'teleop', default_value='false',
        description='Launch arrow-key teleop'
    )

    declare_headless_arg = DeclareLaunchArgument(
        'headless', default_value='false',
        description='Run Gazebo headless (no GUI)'
    )

    declare_software_gl_arg = DeclareLaunchArgument(
        'software_gl', default_value='false',
        description='Force Mesa software OpenGL renderer (set true only if GPU not available in WSL2)'
    )

    world_file = os.path.join(pkg_share, 'worlds', 'worldforGazebo.world')

    set_classic_path = SetEnvironmentVariable(
        name='GAZEBO_MODEL_PATH',
        value=[
            pkg_share, ':',
            os.path.dirname(pkg_share), ':',
            os.environ.get('GAZEBO_MODEL_PATH', '')
        ]
    )

    set_qt_shm = SetEnvironmentVariable(
        name='QT_X11_NO_MITSHM', value='1'
    )

    set_gazebo_master = SetEnvironmentVariable(
        name='GAZEBO_MASTER_URI', value='http://localhost:11345'
    )

    set_software_gl = SetEnvironmentVariable(
        name='LIBGL_ALWAYS_SOFTWARE',
        value=LaunchConfiguration('software_gl'),
        condition=IfCondition(LaunchConfiguration('software_gl'))
    )

    set_cyclone_dds = SetEnvironmentVariable(
        name='RMW_IMPLEMENTATION', value='rmw_cyclonedds_cpp')

    set_log_buffered = SetEnvironmentVariable(
        name='RCUTILS_LOGGING_BUFFERED_STREAM', value='1')

    gazebo_classic_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('gazebo_ros'),
                'launch', 'gazebo.launch.py'
            )
        ),
        condition=IfCondition(
            PythonExpression(["'", LaunchConfiguration('gazebo_engine'), "' == 'classic'"])
        ),
        launch_arguments={
            'world': world_file,
            'gui': PythonExpression([
                "'false' if '", LaunchConfiguration('headless'), "' == 'true' else 'true'"
            ]),
            'headless': LaunchConfiguration('headless'),
            'extra_gazebo_args': '-s libgazebo_ros_state.so'
        }.items()
    )

    spawn_robot_classic = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', 'amr_robot',
            '-topic', 'robot_description',
            '-x', '20.0', '-y', '-29.0', '-z', '0.1',
            '-R', '0.0', '-P', '0.0', '-Y', '0.0'
        ],
        output='screen',
        condition=IfCondition(
            PythonExpression(["'", LaunchConfiguration('gazebo_engine'), "' == 'classic'"])
        )
    )

    delayed_spawn = TimerAction(
        period=10.0,
        actions=[spawn_robot_classic]
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'robot_description': ParameterValue(
                Command([
                    'xacro ',
                    '"', os.path.join(pkg_share, 'urdf', 'robot.urdf.xacro'), '" ',
                    'gazebo_engine:=', LaunchConfiguration('gazebo_engine')
                ]), value_type=str
            )
        }],
    )

    teleop_node = Node(
        package='gigabot_rviz',
        executable='arrow_teleop',
        name='arrow_teleop',
        output='screen',
        emulate_tty=True,
        condition=IfCondition(LaunchConfiguration('teleop')),
    )

    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([
        declare_gazebo_engine_arg,
        declare_world_arg,
        declare_teleop_arg,
        declare_headless_arg,
        declare_software_gl_arg,
        set_classic_path,
        set_qt_shm,
        set_gazebo_master,
        set_software_gl,
        set_cyclone_dds,
        set_log_buffered,
        gazebo_classic_launch,
        delayed_spawn,
        robot_state_publisher,
        joint_state_publisher,
        teleop_node,
    ])
