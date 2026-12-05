"""map_receive.launch.py (owner: A) - robot 2: receive robot 1's arena map and save it.

Joins the shared domain only for this one node and writes the map to `map_path`.yaml/.pgm
(default ~/maps/arena), the files localization.launch.py loads. Leave it running: it keeps
waiting, and a newer map from robot 1 overwrites the files.

  ros2 launch coop_mbot map_receive.launch.py peer:=<robot1-ip>

Robot 1 side: fast_explore.launch.py share_to:=<robot2-ip> (or, for an already saved map,
the same env + `ros2 run coop_mbot map_share.py --ros-args -p mode:=send`).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('peer', description="robot 1's IP (the map sender)"),
        DeclareLaunchArgument('map_path', default_value='~/maps/arena'),
        DeclareLaunchArgument('domain', default_value='42', description='shared ROS domain for /coop/*'),
        Node(package='coop_mbot', executable='map_share.py', name='map_share', output='screen',
             parameters=[{'mode': 'receive', 'map_path': LaunchConfiguration('map_path')}],
             additional_env={'ROS_DOMAIN_ID': LaunchConfiguration('domain'),
                             'ROS_AUTOMATIC_DISCOVERY_RANGE': 'SUBNET',
                             'ROS_STATIC_PEERS': LaunchConfiguration('peer')}),
    ])
