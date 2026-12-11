#!/usr/bin/env bash
name=${1:-arena}
mkdir -p ~/maps
ros2 run nav2_map_server map_saver_cli -f ~/maps/"$name" --ros-args -p map_subscribe_transient_local:=true
ls -la ~/maps/"$name".*
