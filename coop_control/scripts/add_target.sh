#!/usr/bin/env bash
if [ $# -ne 2 ]; then echo "usage: add_target.sh <x> <y>   (metres)"; exit 1; fi
export ROS_DOMAIN_ID=${COOP_DOMAIN:-42} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS
exec ros2 service call /coop/add_target coop_interfaces/srv/AddTarget "{x: $1, y: $2}"
