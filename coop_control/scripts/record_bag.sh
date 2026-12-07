#!/usr/bin/env bash
# Record every cross-robot topic for the write-up / evaluation.
#   ./record_bag.sh trial_01
name=${1:-coop_$(date +%Y%m%d_%H%M%S)}
exec ros2 bag record -o "$name" \
  /coop/targets /coop/bids /coop/assignments /coop/robot_status \
  /robot1/status /robot2/status /robot1/cmd_vel /robot2/cmd_vel \
  /coop/map /coop/markers /coop/robot1/plan /coop/robot2/plan   # for replay in Foxglove
