from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    rid = LaunchConfiguration('robot_id')
    share_to = LaunchConfiguration('share_to')
    map_path = LaunchConfiguration('map_path')
    ns = ['robot', rid]
    return LaunchDescription([
        DeclareLaunchArgument('robot_id', default_value='1'),
        DeclareLaunchArgument('inflation', default_value='0.20',
                              description='m from robot centre to walls (robot radius 0.10 + 0.10)'),
        DeclareLaunchArgument('map_path', default_value='~/maps/arena',
                              description='where the finished map is saved (.yaml/.pgm)'),
        DeclareLaunchArgument('share_to', default_value='',
                              description="robot 2's IP: send the saved map there as a topic; '' = don't"),
        DeclareLaunchArgument('domain', default_value='42', description='shared ROS domain for /coop/*'),

        # Robot-local nodes must never see the other robot: a terminal with leftover
        # `export ROS_STATIC_PEERS=...` made robot 2's motors obey robot 1's /cmd_vel.
        SetEnvironmentVariable('ROS_DOMAIN_ID', '0'),
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
        SetEnvironmentVariable('ROS_STATIC_PEERS', ''),

        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('mbot_navigation'), 'launch', 'slam_toolbox_online_async_launch.py']))),

        Node(package='coop_mbot', executable='waypoint_controller', name='waypoint_controller',
             namespace=ns, output='screen',
             parameters=[PathJoinSubstitution([FindPackageShare('coop_mbot'), 'config', 'controller.yaml']),
                         {'robot_id': rid, 'pose_source': 'map'}],
             remappings=[('odom', '/odom'), ('cmd_vel', '/cmd_vel')]),

        Node(package='coop_mbot', executable='fast_explorer.py', name='fast_explorer', output='screen',
             parameters=[{'robot_id': rid, 'inflation': LaunchConfiguration('inflation'),
                          'map_path': map_path}]),

        # Only this process joins the shared domain; everything above stays local (domain 0).
        Node(package='coop_mbot', executable='map_share.py', name='map_share', output='screen',
             parameters=[{'mode': 'send', 'map_path': map_path}],
             additional_env={'ROS_DOMAIN_ID': LaunchConfiguration('domain'),
                             'ROS_AUTOMATIC_DISCOVERY_RANGE': 'SUBNET',
                             'ROS_STATIC_PEERS': share_to},
             condition=IfCondition(PythonExpression(["'", share_to, "' != ''"]))),
    ])
