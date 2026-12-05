"""sim.launch.py (owner: B) - whole system on ONE computer, no hardware.

  ros2 launch coop_control sim.launch.py                   # two fake robots + auctioneer
  ros2 launch coop_control sim.launch.py controller:=mock  # B alone, before A's controller is ready
  ros2 launch coop_control sim.launch.py r2_x:=-3.0        # move robot 2's start -> winner changes
  ros2 launch coop_control sim.launch.py controller:=mock cost_mode:=path map:=/path/to/map.yaml
                                                           # A* bids on a map served by map_server

Then:   ros2 service call /coop/add_target coop_interfaces/srv/AddTarget "{x: 1.5, y: 0.0}"
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def mock_robot(rid, x, y, use_mock):
    """bidder + mock_controller in /robot<rid> (when controller:=mock)."""
    return GroupAction([
        PushRosNamespace(f'robot{rid}'),
        Node(package='coop_control', executable='mock_controller.py', name='mock_controller',
             output='screen', parameters=[{
                 'robot_id': rid, 'start_x': x, 'start_y': y,
                 'travel_time': ParameterValue(LaunchConfiguration('travel_time'), value_type=float)}]),
        Node(package='coop_control', executable='bidder', name='bidder', output='screen',
             parameters=[{
                 'robot_id': rid,
                 'cost_mode': LaunchConfiguration('cost_mode'),
                 'inflation_radius': ParameterValue(LaunchConfiguration('inflation_radius'), value_type=float),
                 'waypoint_stride': ParameterValue(LaunchConfiguration('waypoint_stride'), value_type=int),
             }],
             remappings=[('map', '/map')]),          # same shared map as on the real robots
    ], condition=IfCondition(use_mock))


def real_robot(rid, x, y, use_mock):
    """A's robot.launch.py with fake_base (when controller:=real)."""
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('coop_mbot'), 'launch', 'robot.launch.py'])),
        launch_arguments={'robot_id': str(rid), 'start_x': x, 'start_y': y, 'fake': 'true',
                          'cost_mode': LaunchConfiguration('cost_mode')}.items(),
        condition=UnlessCondition(use_mock))


def map_server():
    """nav2 map_server + lifecycle manager, only when map:=<yaml> is given."""
    has_map = PythonExpression(["'", LaunchConfiguration('map'), "' != ''"])
    return GroupAction([
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[{'yaml_filename': LaunchConfiguration('map')}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_map',
             output='screen', parameters=[{'autostart': True, 'node_names': ['map_server']}]),
    ], condition=IfCondition(has_map))


def generate_launch_description():
    use_mock = PythonExpression(["'", LaunchConfiguration('controller'), "' == 'mock'"])
    r1x, r1y = LaunchConfiguration('r1_x'), LaunchConfiguration('r1_y')
    r2x, r2y = LaunchConfiguration('r2_x'), LaunchConfiguration('r2_y')
    return LaunchDescription([
        DeclareLaunchArgument('controller', default_value='real', description='real | mock'),
        DeclareLaunchArgument('r1_x', default_value='0.0'),
        DeclareLaunchArgument('r1_y', default_value='0.0'),
        DeclareLaunchArgument('r2_x', default_value='2.0'),
        DeclareLaunchArgument('r2_y', default_value='0.0'),
        DeclareLaunchArgument('cost_mode', default_value='euclid', description='euclid | path (A* on /map)'),
        DeclareLaunchArgument('map', default_value='', description='map yaml for map_server; empty = no map'),
        DeclareLaunchArgument('inflation_radius', default_value='0.20', description='mock bidders only'),
        DeclareLaunchArgument('waypoint_stride', default_value='10', description='mock bidders only'),
        DeclareLaunchArgument('travel_time', default_value='3.0', description='mock: seconds per target'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('coop_control'), 'launch', 'coordinator.launch.py']))),
        map_server(),
        mock_robot(1, r1x, r1y, use_mock), mock_robot(2, r2x, r2y, use_mock),
        real_robot(1, r1x, r1y, use_mock), real_robot(2, r2x, r2y, use_mock),
    ])
