#!/usr/bin/env bash
# Phase 1: after driving the arena with slam_toolbox running, save the map.
#   ros2 run coop_mbot save_map.sh arena        -> ~/maps/arena.yaml + arena.pgm
# then copy it to the other robot:  scp ~/maps/arena.* mbot@<other-ip>:~/maps/
name=${1:-arena}
mkdir -p ~/maps
ros2 run nav2_map_server map_saver_cli -f ~/maps/"$name" --ros-args -p map_subscribe_transient_local:=true
ls -la ~/maps/"$name".*
