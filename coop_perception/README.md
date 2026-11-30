# coop_perception (empty until Day 6)
Detector node (AprilTag or LiDAR cluster) -> publishes coop_interfaces/TargetObservation
on /coop/targets with reporter_id = own robot_id, field-frame x/y.
Until then targets come from the operator: ros2 service call /coop/add_target ...
Delete this package before submission if it stays empty.
