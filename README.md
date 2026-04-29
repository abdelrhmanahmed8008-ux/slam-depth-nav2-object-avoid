# Gigabot RViz - AMR Simulation Stack (Streamlined)

## Overview
Optimized ROS 2 Humble simulation of a differential-drive AMR for WSL2. The stack stays lean so navigation and optional depth processing remain practical on constrained setups.

## Software Architecture
```text
Gazebo Simulation
+-- /lidar/{name}/scan (LaserScan x 3)
|   `-- lidar_scan_processor -> /lidar/{name}/filtered_scan
|       `-- scan_merger -> /scan (merged 360 deg)
|
`-- Optional (gigabot_depth package):
    `-- /{prefix}/left+right/image_raw
        `-- multi_stereo_matcher -> /{prefix}/left/depth_colormap
```

## Package Structure
- `gigabot_rviz`: Core navigation stack (LiDAR, SLAM, Nav2, avoidance).
- `gigabot_depth`: Optional stereo depth processing and the OpenCV depth viewer.

## WSL2 Performance Optimization
To reduce overhead on WSL2, add these lines to `~/.bashrc`:

```bash
export RCUTILS_LOGGING_BUFFERED_STREAM=1
export RCUTILS_COLORIZED_OUTPUT=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

Install CycloneDDS if needed:

```bash
sudo apt update && sudo apt install ros-humble-rmw-cyclonedds-cpp
```

## Quick Start
Build the core stack:

```bash
colcon build --symlink-install --packages-select gigabot_rviz
source install/setup.bash
```

Launch navigation:

```bash
ros2 launch gigabot_rviz master.launch.py nav2:=true
```

Launch stereo depth with the viewer opening automatically:

```bash
colcon build --packages-select gigabot_depth
source install/setup.bash
ros2 launch gigabot_depth depth.launch.py
```

Use smaller viewer cells and lower FPS on slower WSL2 systems:

```bash
ros2 launch gigabot_depth depth.launch.py cell_width:=320 cell_height:=240 fps_cap:=10
```

Run stereo processing without the viewer window:

```bash
ros2 launch gigabot_depth depth.launch.py viewer:=false
```

Press `Q` or `Esc` in the OpenCV window to close the viewer node cleanly.

## Key Topics
- `/scan`: Merged 360 deg LiDAR data
- `/cmd_vel`: Final robot command via `cmd_vel_passthrough`
- `/map`: Occupancy grid
- `/{prefix}/left/depth_colormap`: Stereo depth colormap for each camera pair

## WSL2 Display Note
`gigabot_depth/depth_viewer.py` uses `cv2.imshow`, so it requires a working X display.

On Windows 11 with WSLg, the window should usually appear automatically. On Windows 10, use an X server such as VcXsrv or Xming and set:

```bash
export DISPLAY=:0
```

If the viewer window does not appear, run:

```bash
echo $DISPLAY
```

If that prints nothing, WSLg is not active and you need to set `DISPLAY` manually before launching the viewer.
# slam-depth-nav2-object-avoid
