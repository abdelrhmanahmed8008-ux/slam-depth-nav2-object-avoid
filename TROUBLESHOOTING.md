# Gigabot RViz Troubleshooting Guide

## Common Issues and Solutions

### 1. Robot Not Appearing in Gazebo
**Problem**: The robot model doesn't show up in the Gazebo simulation.

**Causes & Solutions**:
- **Mesh file paths incorrect**: ✅ FIXED - Changed `model://amr/` to `file://amr/` in robot.sdf
- **World file missing**: Ensure `world_2.sdf` exists in worlds/ directory
- **Spawn delay too short**: Robot spawns after 10 seconds - increase if needed

### 2. Robot Not Appearing in RViz
**Problem**: RViz shows no robot model or TF frames.

**Causes & Solutions**:
- **Missing TF frames**: Check that joint_state_publisher is running
- **Robot description not published**: Verify robot_state_publisher is working
- **Incorrect fixed frame**: Set RViz fixed frame to `odom` or `base_link`

### 3. Teleop Control Not Working
**Problem**: Arrow keys don't move the robot in Gazebo.

**Causes & Solutions**:
- **Topic mismatch**: ✅ FIXED - Changed teleop to publish to `/cmd_vel` instead of `/cmd_vel_input`
- **Bridge not running**: Verify cmd_vel_bridge is running in gazebo.launch.py
- **DiffDrive plugin**: Check that the DiffDrive plugin is configured correctly in robot.sdf

### 4. Sensor Data Not Visible
**Problem**: No LiDAR scans or camera images in RViz.

**Causes & Solutions**:
- **Bridge configuration**: Verify ros_gz_bridge topics match sensor topics
- **Sensor plugins**: Ensure sensor plugins are enabled in robot.sdf
- **RViz displays**: Add appropriate displays (LaserScan, Image, PointCloud2)

### 5. Build Errors
**Problem**: colcon build fails with errors.

**Causes & Solutions**:
- **Missing dependencies**: Install Python packages: opencv-python, numpy, scikit-learn
- **ROS 2 not sourced**: Source ROS 2 setup script before building
- **Python path issues**: Ensure Python is accessible in PATH

## Quick Start Commands

### Windows (PowerShell/CMD)
```bash
# 1. Run setup script
.\setup.bat

# 2. Source workspace (if not done by setup)
install\setup.bat

# 3. Launch simulation
ros2 launch gigabot_rviz master.launch.py

# 4. In separate terminal, run teleop
ros2 run gigabot_rviz arrow_teleop
```

### Manual Setup (if setup.bat fails)
```bash
# Install Python dependencies
pip install opencv-python numpy scikit-learn

# Build workspace
colcon build --packages-select gigabot_rviz

# Source and run
install\setup.bat
ros2 launch gigabot_rviz master.launch.py
```

## Environment Variables to Check
- `IGN_GAZEBO_RESOURCE_PATH` - Should include worlds and meshes directories
- `GZ_SIM_RESOURCE_PATH` - Should include meshes directory
- `ROS_DOMAIN_ID` - Should be consistent across all terminals

## Launch File Breakdown
- `master.launch.py` - Top-level launch (Gazebo + RViz)
- `gazebo.launch.py` - Gazebo simulation + bridges + robot spawn
- `sensors.launch.py` - Sensor processing pipeline
- `rviz.launch.py` - RViz2 standalone

## Key Topics to Monitor
- `/cmd_vel` - Robot velocity commands (teleop → Gazebo)
- `/odom` - Robot odometry (Gazebo → ROS)
- `/joint_states` - Robot joint states (Gazebo → ROS)
- `/tf` - Transform tree
- LiDAR topics: `/front_lidar/scan`, `/front_right_lidar/scan`, `/rear_lidar/scan`
- Camera topics: `/{prefix}/{left|right}/image_raw`

## Debug Commands
```bash
# Check running nodes
ros2 node list

# Check topics
ros2 topic list

# Check TF tree
ros2 run tf2_tools view_frames

# Monitor cmd_vel
ros2 topic echo /cmd_vel

# Check robot spawn
ros2 service call /spawn_entity gazebo_msgs/srv/SpawnEntity
```
