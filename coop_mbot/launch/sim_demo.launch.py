"""sim_demo.launch.py (owner: A) - clickable GUI demo of the auction, no hardware.

Starts coop_control's sim.launch.py (two fake robots with A's real controller + auctioneer)
unchanged, plus coop_viz (markers), click_to_target and foxglove_bridge.

  export ROS_DOMAIN_ID=77          # keep the sim away from the real robot's topics
  ros2 launch coop_mbot sim_demo.launch.py
  # Foxglove: ws://<robot-ip>:8766, 3D panel, display frame "map", topic /coop/markers,
  # Publish tool -> Point on /clicked_point, click to add a target.

Args: r1_x r1_y r2_x r2_y (start poses), port (Foxglove bridge, default 8766 so it does not
clash with a bridge for the real robot on 8765).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    args = ['r1_x', 'r1_y', 'r2_x', 'r2_y']
    defaults = {'r1_x': '0.0', 'r1_y': '0.0', 'r2_x': '2.0', 'r2_y': '0.0'}
    return LaunchDescription([
        *[DeclareLaunchArgument(a, default_value=defaults[a]) for a in args],
        DeclareLaunchArgument('port', default_value='8766'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('coop_control'), 'launch', 'sim.launch.py'])),
            launch_arguments={a: LaunchConfiguration(a) for a in args}.items()),

        Node(package='coop_mbot', executable='coop_viz.py', name='coop_viz', output='screen'),
        Node(package='coop_mbot', executable='click_to_target.py', name='click_to_target',
             output='screen'),
        # The sim has no map or TF; this gives Foxglove a "map" frame to display in.
        Node(package='tf2_ros', executable='static_transform_publisher', name='sim_map_frame',
             arguments=['--frame-id', 'map', '--child-frame-id', 'sim_world']),

        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('foxglove_bridge'), 'launch', 'foxglove_bridge_launch.xml'])),
            launch_arguments={'port': LaunchConfiguration('port')}.items()),
    ])
