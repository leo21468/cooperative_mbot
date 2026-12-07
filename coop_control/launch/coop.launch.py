"""coop.launch.py (owner: B) - everything for one real robot in one command.

  # robot 1 (also runs the auctioneer; bag:= records the auction to ~/bags/<name>)
  ros2 launch coop_control coop.launch.py robot_id:=1 peer:=<robot2-ip> coordinator:=true bag:=real_01
  # robot 2
  ros2 launch coop_control coop.launch.py robot_id:=2 peer:=<robot1-ip> start_y:=2.06 start_theta:=-1.57
  # then, on robot 1:
  ros2 run coop_control add_target.sh 0.6 0.4

Odom mode (default): start_x/y/theta is where the robot stands in the shared frame (m, rad);
/odom must read ~0 there. Map mode: add pose_source:=map cost_mode:=path map:=/home/mbot/maps/arena.yaml;
this also starts the lidar bringup and localization.launch.py, and start_* becomes AMCL's
initial pose.

The robot's own nodes stay in its local domain with LOCALHOST, so /odom and /cmd_vel never
cross robots. Only domain_bridge, the auctioneer and the bag recorder join the shared domain
(42, SUBNET, ROS_STATIC_PEERS=peer). local_domain/fake are for testing on one computer.
peer may list several IPs separated by ';' (the other robot and a laptop station).
station:=true adds Foxglove clicking + markers (ws://<robot>:8766); share_map:=true publishes
the map file on /coop/map for that view. coop_mbot's coop.sh runs all of this for you.
"""
import os

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackagePrefix, FindPackageShare


def is_(name, value):
    return PythonExpression(["'", LC(name), "' == '", value, "'"])


def generate_launch_description():
    bags = os.path.expanduser('~/bags')
    os.makedirs(bags, exist_ok=True)
    shared_env = {'ROS_DOMAIN_ID': LC('domain'), 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'SUBNET',
                  'ROS_STATIC_PEERS': LC('peer')}
    robot_launch = PathJoinSubstitution([FindPackageShare('coop_mbot'), 'launch', 'robot.launch.py'])
    common = {'robot_id': LC('robot_id'), 'cost_mode': LC('cost_mode'), 'fake': LC('fake')}
    start = {'start_x': LC('start_x'), 'start_y': LC('start_y'), 'start_theta': LC('start_theta')}
    map_mode = is_('pose_source', 'map')

    return LaunchDescription([
        DeclareLaunchArgument('robot_id', description='1 or 2'),
        DeclareLaunchArgument('peer', description="the other robot's IP"),
        DeclareLaunchArgument('start_x', default_value='0.0'),
        DeclareLaunchArgument('start_y', default_value='0.0'),
        DeclareLaunchArgument('start_theta', default_value='0.0', description='rad, CCW from +x'),
        DeclareLaunchArgument('pose_source', default_value='odom', description='odom | map'),
        DeclareLaunchArgument('cost_mode', default_value='euclid', description='euclid | path'),
        DeclareLaunchArgument('map', default_value='/home/mbot/maps/arena.yaml'),
        DeclareLaunchArgument('coordinator', default_value='false', description='true on robot 1'),
        DeclareLaunchArgument('bag', default_value='', description='record to ~/bags/<bag>; empty = no'),
        DeclareLaunchArgument('domain', default_value='42', description='shared domain'),
        DeclareLaunchArgument('local_domain', default_value='0'),
        DeclareLaunchArgument('fake', default_value='false'),
        DeclareLaunchArgument('bringup', default_value='true',
                              description='map mode: start the lidar bringup (false if it already runs)'),
        DeclareLaunchArgument('localization', default_value='true',
                              description='map mode: start map_server + AMCL (false if they already run)'),
        DeclareLaunchArgument('station', default_value='false',
                              description='also run the Foxglove click/markers station (coop_mbot station.launch.py)'),
        DeclareLaunchArgument('station_port', default_value='8766'),
        DeclareLaunchArgument('share_map', default_value='false',
                              description="publish this robot's map file on /coop/map (robot 1)"),

        # Robot-local nodes: never discover the other robot (same rule as fast_explore.launch.py).
        SetEnvironmentVariable('ROS_DOMAIN_ID', LC('local_domain')),
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
        SetEnvironmentVariable('ROS_STATIC_PEERS', ''),

        # Odom mode: the controller turns /odom into the shared frame with start_*.
        IncludeLaunchDescription(PythonLaunchDescriptionSource(robot_launch),
                                 launch_arguments={**common, **start, 'pose_source': 'odom'}.items(),
                                 condition=IfCondition(is_('pose_source', 'odom'))),
        # Map mode: lidar + map_server/AMCL (start_* = initial pose) + the robot on map->base_link.
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
                                     os.path.expanduser('~/mbot_launch/mbot_omni_bringup.launch.py')),
                                 condition=IfCondition(PythonExpression(
                                     ["'", LC('pose_source'), "' == 'map' and '", LC('fake'), "' != 'true' and '",
                                      LC('bringup'), "' == 'true'"]))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution(
                                     [FindPackageShare('coop_mbot'), 'launch', 'localization.launch.py'])),
                                 launch_arguments={'map': LC('map'), **start}.items(),
                                 condition=IfCondition(PythonExpression(
                                     ["'", LC('pose_source'), "' == 'map' and '", LC('localization'), "' == 'true'"]))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(robot_launch),
                                 launch_arguments={**common, 'pose_source': 'map'}.items(),
                                 condition=IfCondition(map_mode)),

        # Shared domain: only the four /coop/* topics (+ markers) cross robots.
        Node(package='domain_bridge', executable='domain_bridge', name='coop_bridge', output='screen',
             arguments=[PathJoinSubstitution([FindPackageShare('coop_control'), 'config', 'coop_bridge.yaml']),
                        '--from', LC('local_domain'), '--to', LC('domain')],
             additional_env=shared_env),
        Node(package='coop_control', executable='auctioneer', name='auctioneer', output='screen',
             additional_env=shared_env, condition=IfCondition(is_('coordinator', 'true'))),
        # Operator station (auctioneer stays with `coordinator`) and the map for its Foxglove view.
        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution(
                                     [FindPackageShare('coop_mbot'), 'launch', 'station.launch.py'])),
                                 launch_arguments={'peer': LC('peer'), 'domain': LC('domain'),
                                                   'auctioneer': 'false', 'port': LC('station_port')}.items(),
                                 condition=IfCondition(LC('station'))),
        Node(package='coop_mbot', executable='map_share.py', name='map_share', output='screen',
             parameters=[{'mode': 'send', 'map_path': PythonExpression(["'", LC('map'), "'.rsplit('.yaml', 1)[0]"])}],
             additional_env=shared_env, condition=IfCondition(LC('share_map'))),
        ExecuteProcess(cmd=[PathJoinSubstitution([FindPackagePrefix('coop_control'), 'lib', 'coop_control',
                                                  'record_bag.sh']), LC('bag')],
                       cwd=bags, output='screen', additional_env=shared_env,
                       condition=IfCondition(PythonExpression(
                           ["'", LC('coordinator'), "' == 'true' and '", LC('bag'), "' != ''"]))),
    ])
