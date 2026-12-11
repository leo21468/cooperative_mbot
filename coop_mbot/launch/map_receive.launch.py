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
