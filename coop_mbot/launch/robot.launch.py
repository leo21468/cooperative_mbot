"""robot.launch.py (owner: A) - everything that runs ON one robot.

  ros2 launch coop_mbot robot.launch.py robot_id:=1 start_x:=0.0 start_y:=0.0 start_theta:=0.0
  ros2 launch coop_mbot robot.launch.py robot_id:=2 pose_source:=map cost_mode:=path   # after localization.launch.py
  ros2 launch coop_mbot robot.launch.py robot_id:=2 start_x:=2.0 fake:=true     # no hardware

Nodes go under /robot<N>. On a real robot odom/cmd_vel are remapped to the global
/odom and /cmd_vel that the MBot micro-ROS driver already provides. With fake:=true a
fake_base is started in the namespace instead.
The bidder (coop_control) is launched here too so one command brings up a whole robot.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    robot_id = LaunchConfiguration('robot_id')
    fake = LaunchConfiguration('fake')
    use_slam = LaunchConfiguration('use_slam')
    pose_source = LaunchConfiguration('pose_source')
    ns = PythonExpression(["'robot' + str(", robot_id, ")"])

    common = {
        'robot_id': robot_id,
        'start_x': ParameterValue(LaunchConfiguration('start_x'), value_type=float),
        'start_y': ParameterValue(LaunchConfiguration('start_y'), value_type=float),
        'start_theta': ParameterValue(LaunchConfiguration('start_theta'), value_type=float),
        'pose_source': pose_source,
    }
    params_file = PathJoinSubstitution([FindPackageShare('coop_mbot'), 'config', 'controller.yaml'])
    real_remaps = [('odom', '/odom'), ('cmd_vel', '/cmd_vel')]

    controller_real = Node(package='coop_mbot', executable='waypoint_controller',
                           name='waypoint_controller', output='screen',
                           parameters=[params_file, common], remappings=real_remaps,
                           condition=UnlessCondition(fake))
    controller_fake = Node(package='coop_mbot', executable='waypoint_controller',
                           name='waypoint_controller', output='screen',
                           parameters=[params_file, common],
                           condition=IfCondition(fake))
    fake_base = Node(package='coop_mbot', executable='fake_base.py', name='fake_base',
                     output='screen', condition=IfCondition(fake))
    bidder = Node(package='coop_control', executable='bidder', name='bidder', output='screen',
                  parameters=[{'robot_id': robot_id, 'cost_mode': LaunchConfiguration('cost_mode')}],
                  remappings=[('map', '/map')])        # shared map from map_server / slam_toolbox

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('mbot_navigation'), 'launch', 'slam_toolbox_online_async_launch.py'])),
        condition=IfCondition(use_slam))

    return LaunchDescription([
        DeclareLaunchArgument('robot_id', default_value='1'),
        DeclareLaunchArgument('start_x', default_value='0.0'),
        DeclareLaunchArgument('start_y', default_value='0.0'),
        DeclareLaunchArgument('start_theta', default_value='0.0'),
        DeclareLaunchArgument('fake', default_value='false', description='use fake_base instead of hardware'),
        DeclareLaunchArgument('use_slam', default_value='false', description='also start slam_toolbox'),
        DeclareLaunchArgument('pose_source', default_value='odom', description='odom | map (map = AMCL/SLAM TF)'),
        DeclareLaunchArgument('cost_mode', default_value='euclid', description='euclid | path (A* on /map)'),
        GroupAction([PushRosNamespace(ns), controller_real, controller_fake, fake_base, bidder]),
        slam,   # slam_toolbox stays in the global namespace: it needs /scan, /odom, /tf as-is
    ])
