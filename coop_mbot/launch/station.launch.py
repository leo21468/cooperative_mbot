"""station.launch.py (owner: A) - the operator station: click in Foxglove, watch the auction.

Everything here joins only the shared domain (42, SUBNET, ROS_STATIC_PEERS=peer), never a
robot's domain 0, so it can run on robot 1 (coop.launch.py station:=true does that) or on a
laptop with ROS 2 Jazzy and this repo built:

  ros2 launch coop_mbot station.launch.py peer:="<robot1-ip>;<robot2-ip>"

  auctioneer        decides which robot gets a clicked point (lowest A* bid)
  click_to_target   Foxglove "Publish point" on /clicked_point -> /coop/add_target
  coop_viz          /coop/markers: both robots, trails, targets, bids, winners
  foxglove_bridge   ws://<this-machine>:8766 (port:=), sees only the shared domain
  map_share         (save_map:=true) also saves robot 1's map from /coop/map to map_path

Foxglove: 3D panel, display frame "map", topics /coop/map, /coop/markers,
/coop/robot1/plan, /coop/robot2/plan; Publish tool -> Point (/clicked_point).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node


def generate_launch_description():
    env = {'ROS_DOMAIN_ID': LC('domain'), 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'SUBNET',
           'ROS_STATIC_PEERS': LC('peer')}
    return LaunchDescription([
        DeclareLaunchArgument('peer', description="robot IPs, ';'-separated"),
        DeclareLaunchArgument('domain', default_value='42'),
        DeclareLaunchArgument('auctioneer', default_value='true',
                              description='false when coop.launch.py coordinator:=true already runs it'),
        DeclareLaunchArgument('port', default_value='8766', description='Foxglove WebSocket port'),
        DeclareLaunchArgument('save_map', default_value='false', description='save /coop/map to map_path'),
        DeclareLaunchArgument('map_path', default_value='~/maps/arena'),

        Node(package='coop_control', executable='auctioneer', name='auctioneer', output='screen',
             additional_env=env, condition=IfCondition(LC('auctioneer'))),
        Node(package='coop_mbot', executable='click_to_target.py', name='click_to_target',
             output='screen', additional_env=env),
        Node(package='coop_mbot', executable='coop_viz.py', name='coop_viz', output='screen',
             additional_env=env),
        # Gives Foxglove a "map" frame even though no robot TF reaches the shared domain.
        Node(package='tf2_ros', executable='static_transform_publisher', name='station_map_frame',
             arguments=['--frame-id', 'map', '--child-frame-id', 'station'], additional_env=env),
        Node(package='foxglove_bridge', executable='foxglove_bridge', name='foxglove_station',
             output='screen', parameters=[{'port': LC('port')}], additional_env=env),
        Node(package='coop_mbot', executable='map_share.py', name='map_save', output='screen',
             parameters=[{'mode': 'receive', 'map_path': LC('map_path')}], additional_env=env,
             condition=IfCondition(LC('save_map'))),
    ])
