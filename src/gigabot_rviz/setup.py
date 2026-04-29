from setuptools import setup
import os
from glob import glob


package_name = 'gigabot_rviz'


def walk_directory(base_dir, extensions=None):
    entries = []
    if not os.path.isdir(base_dir):
        return entries
    for root, dirs, files in os.walk(base_dir):
        dirs[:] = [d for d in dirs if not d.startswith('.')]
        if not files:
            continue
        if extensions:
            source_files = [
                os.path.join(root, f) for f in files
                if os.path.splitext(f)[1] in extensions
            ]
        else:
            source_files = [os.path.join(root, f) for f in files]
        if source_files:
            entries.append((os.path.join('share', package_name, root), source_files))
    return entries


data_files = [
    ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
    ('share/' + package_name, ['package.xml']),
    (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    (os.path.join('share', package_name, 'config'), [
    'config/nav2_params.yaml',
    'config/mapper_params_online_sync.yaml'
]),
    (os.path.join('share', package_name), glob('*.yaml')),
    (os.path.join('share', package_name), glob('*.pgm')),
    (os.path.join('share', package_name, 'scripts'), glob('scripts/*')),
]
data_files += walk_directory('urdf', extensions=['.xacro', '.urdf'])
data_files += walk_directory('meshes')
data_files += walk_directory('worlds')

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=data_files,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Gigabot Team',
    maintainer_email='info@gigabot.local',
    description='Gigabot RViz - Gazebo + RViz2 + 3 LiDARs + 4 stereo cameras',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'lidar_scan_processor    = gigabot_rviz.lidar_scan_processor:main',
            'scan_merger             = gigabot_rviz.scan_merger:main',
            'simple_obstacle_avoider = gigabot_rviz.simple_obstacle_avoider:main',
            'cmd_vel_passthrough     = gigabot_rviz.cmd_vel_passthrough:main',
            'arrow_teleop            = gigabot_rviz.arrow_teleop:entry_point',
            'depth_viewer            = gigabot_rviz.depth_viewer:main',
            'rl_avoidance_node       = gigabot_rviz.rl_avoidance_node:main',
            'train_rl               = gigabot_rviz.train_rl:main',
        ],
    },
)
