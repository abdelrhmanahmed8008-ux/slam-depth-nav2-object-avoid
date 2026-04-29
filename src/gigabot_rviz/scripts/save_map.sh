#!/bin/bash
mkdir -p ~/gigabot_maps
ros2 run nav2_map_server map_saver_cli \
  --ros-args \
  -p map_topic:=/map \
  -p output_file_path:=$HOME/gigabot_maps/gigabot_map
echo "Map saved to ~/gigabot_maps/gigabot_map.yaml"
