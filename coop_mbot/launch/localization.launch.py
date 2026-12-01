"""localization.launch.py (owner: A) - localize one robot on the SHARED arena map.

  ros2 launch coop_mbot localization.launch.py map:=/home/mbot/maps/arena.yaml \
       start_x:=0.0 start_y:=0.0 start_theta:=0.0

Starts nav2_map_server (publishes /map, latched) + nav2_amcl (publishes map->odom TF)
+ a lifecycle manager that activates both. The lidar launch must already be running.
Both robots run this with the SAME map file; their map frames are then the same
physical frame, which is what the auction uses.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = PathJoinSubstitution([FindPackageShare('coop_mbot'), 'config', 'amcl.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('map', description='absolute path to the arena .yaml'),
        DeclareLaunchArgument('start_x', default_value='0.0'),
        DeclareLaunchArgument('start_y', default_value='0.0'),
        DeclareLaunchArgument('start_theta', default_value='0.0'),

        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[{'yaml_filename': LaunchConfiguration('map'), 'use_sim_time': False}]),
        Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
             parameters=[params, {
                 'initial_pose.x': ParameterValue(LaunchConfiguration('start_x'), value_type=float),
                 'initial_pose.y': ParameterValue(LaunchConfiguration('start_y'), value_type=float),
                 'initial_pose.yaw': ParameterValue(LaunchConfiguration('start_theta'), value_type=float),
             }]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen',
             parameters=[{'autostart': True, 'node_names': ['map_server', 'amcl']}]),
    ])
