"""coordinator.launch.py (owner: B) - the single auctioneer. Run on ONE machine."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('bid_timeout', default_value='1.0'),
        Node(package='coop_control', executable='auctioneer', name='auctioneer', output='screen',
             parameters=[{'bid_timeout': LaunchConfiguration('bid_timeout')}]),
    ])
