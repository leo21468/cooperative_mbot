#!/usr/bin/env bash
# Add a target on the robot that runs the auctioneer (coop.launch.py coordinator:=true):
#   ros2 run coop_control add_target.sh 0.6 0.4        # shared frame, metres
# Joins the shared domain only for this call; the auctioneer is on this machine, so LOCALHOST.
if [ $# -ne 2 ]; then echo "usage: add_target.sh <x> <y>   (metres)"; exit 1; fi
export ROS_DOMAIN_ID=${COOP_DOMAIN:-42} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS
exec ros2 service call /coop/add_target coop_interfaces/srv/AddTarget "{x: $1, y: $2}"
