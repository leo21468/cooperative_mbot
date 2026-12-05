"""fast_explore.launch.py (owner: A) - Phase 1 automatic mapping without Nav2.

slam_toolbox (mbot_navigation's launch) + our waypoint_controller (robot<N>, pose_source:=map,
so it drives on SLAM's map->base_link) + fast_explorer.py (frontiers, A*-style planning).

  ros2 launch ~/mbot_launch/mbot_omni_bringup.launch.py     # lidar first; check /scan ~7 Hz
  ros2 launch coop_mbot fast_explore.launch.py              # robot on the taped origin
  ros2 run coop_mbot save_map.sh arena                      # when it says exploration complete

Stop: Ctrl+C here, then `ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"`.
Foxglove (display frame "map"): /map, /scan, /explore/path, /explore/goal.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    rid = LaunchConfiguration('robot_id')
    ns = ['robot', rid]
    return LaunchDescription([
        DeclareLaunchArgument('robot_id', default_value='1'),
        DeclareLaunchArgument('inflation', default_value='0.20',
                              description='m from robot centre to walls (robot radius 0.10 + 0.10)'),

        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('mbot_navigation'), 'launch', 'slam_toolbox_online_async_launch.py']))),

        Node(package='coop_mbot', executable='waypoint_controller', name='waypoint_controller',
             namespace=ns, output='screen',
             parameters=[PathJoinSubstitution([FindPackageShare('coop_mbot'), 'config', 'controller.yaml']),
                         {'robot_id': rid, 'pose_source': 'map'}],
             remappings=[('odom', '/odom'), ('cmd_vel', '/cmd_vel')]),

        Node(package='coop_mbot', executable='fast_explorer.py', name='fast_explorer', output='screen',
             parameters=[{'robot_id': rid, 'inflation': LaunchConfiguration('inflation')}]),
    ])
