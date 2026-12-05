"""Nav2 in an unknown warehouse: slam_toolbox builds the map while Nav2 drives.

Start the simulator first (robot_bringup webots_bridge.launch.py), then:

    ros2 launch g18_nav2 nav2.launch.py              # SLAM + Nav2 (+ RViz)
    ros2 launch g18_nav2 nav2.launch.py rviz:=false
    ros2 launch g18_nav2 nav2.launch.py planner:=astar   # plan with Yi's A* instead of Smac
    ros2 launch g18_nav2 nav2.launch.py people:=false    # no pedestrian prediction

The map frame starts at the robot's pose when SLAM starts (its parking bay).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EqualsSubstitution, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    pkg = get_package_share_directory('g18_nav2')
    nav2 = get_package_share_directory('nav2_bringup')
    slam = get_package_share_directory('slam_toolbox')

    params = LaunchConfiguration('params_file')
    slam_params = LaunchConfiguration('slam_params_file')

    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(slam, 'launch', 'online_async_launch.py')),
        condition=IfCondition(LaunchConfiguration('slam')),
        launch_arguments={'use_sim_time': 'true', 'slam_params_file': slam_params,
                          'use_lifecycle_manager': 'true'}.items())

    # slam_toolbox's own launch activates the node from a launch event, which is
    # occasionally missed (the node then stays "inactive": no map->odom TF and Nav2
    # waits forever). A Nav2 lifecycle manager configures and activates it reliably.
    slam_lifecycle = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_slam', output='screen',
        condition=IfCondition(LaunchConfiguration('slam')),
        parameters=[{'use_sim_time': True, 'autostart': True,
                     'node_names': ['slam_toolbox'], 'bond_timeout': 0.0}])

    def navigation(context):
        if LaunchConfiguration('delivery').perform(context) == 'true':
            # Delivery issues FollowPath directly. A second navigator would own
            # an independent mission and is unnecessary for these action goals.
            servers = [('nav2_controller','controller_server'),
                       ('nav2_planner','planner_server'),
                       ('nav2_velocity_smoother','velocity_smoother'),
                       ('nav2_collision_monitor','collision_monitor')]
            nodes = [Node(package=package, executable=name, name=name,
                          parameters=[params, {'use_sim_time': True}], output='screen',
                          remappings=[('cmd_vel','cmd_vel_nav')] if name in
                                     ('controller_server','velocity_smoother') else [])
                     for package,name in servers]
            nodes.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                              name='delivery_lifecycle', parameters=[{'use_sim_time':True,
                              'autostart':True,'node_names':[name for _,name in servers]}]))
            return nodes
        # planner:=astar swaps the navigate_to_pose behaviour tree for one whose
        # ComputePathToPose calls astar_planner (Yi's A*) instead of planner_server.
        params_file = params
        if LaunchConfiguration('planner').perform(context) == 'astar':
            params_file = RewrittenYaml(
                source_file=params, root_key='', convert_types=True,
                param_rewrites={'default_nav_to_pose_bt_xml':
                                os.path.join(pkg, 'behavior_trees', 'navigate_to_pose_astar.xml')})
        # namespace must be explicit: nav2_bringup's rviz_launch.py declares
        # namespace:=navigation, which leaks into this (event-started) include
        # and nests every parameter under "navigation:" - controller_server then
        # falls back to DWB and fails with "No critics defined for FollowPath".
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'navigation_launch.py')),
            launch_arguments={'use_sim_time': 'true', 'params_file': params_file,
                              'autostart': 'true', 'namespace': ''}.items())]

    # The costmaps' KeepoutFilter waits for a mask; without this node they never
    # become current and no path is planned. It publishes an empty mask at start.
    spill_keepout = Node(package='g18_nav2', executable='spill_keepout', output='screen',
                         parameters=[{'use_sim_time': True}])

    astar = Node(package='g18_nav2', executable='astar_planner', output='screen',
                 condition=IfCondition(EqualsSubstitution(LaunchConfiguration('planner'), 'astar')),
                 parameters=[{'use_sim_time': True}])

    # Footprint-aware recovery for wedged robots / long pallets; the A* behaviour
    # tree calls it as <BackUp server_name="escape"/>.
    escape = Node(package='g18_nav2', executable='escape', output='screen',
                  condition=IfCondition(EqualsSubstitution(LaunchConfiguration('planner'), 'astar')),
                  parameters=[{'use_sim_time': True}])

    # Tracks walking people on /scan and publishes where they are about to be as a
    # second keepout mask (docs/system/ros2-and-nav2.md). Like spill_keepout, the costmaps
    # wait for its first mask, so it always runs; people:=false makes it publish
    # an empty mask only.
    people = Node(package='g18_nav2', executable='people_tracker', output='screen',
                  parameters=[{'use_sim_time': True,
                               'enabled': ParameterValue(LaunchConfiguration('people'),
                                                         value_type=bool)}])

    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'rviz_launch.py')),
        condition=IfCondition(LaunchConfiguration('rviz')),
        launch_arguments={'use_sim_time': 'true'}.items())

    first_map = ExecuteProcess(cmd=['ros2','topic','echo','/map','nav_msgs/msg/OccupancyGrid',
        '--once','--field','info.width','--qos-durability','transient_local'],output='screen')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=os.path.join(pkg, 'config', 'nav2_params.yaml')),
        DeclareLaunchArgument('slam_params_file', default_value=os.path.join(pkg, 'config', 'slam_mapping.yaml')),
        DeclareLaunchArgument('slam', default_value='true', description='Start slam_toolbox'),
        DeclareLaunchArgument('delivery', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('people', default_value='true',
                              description='Predict walking people and keep Nav2 out of their path'),
        DeclareLaunchArgument('planner', default_value='smac', choices=['smac', 'astar'],
                              description="Global planner: Smac Hybrid-A* or Yi's A*"),
        slam_launch,
        slam_lifecycle,
        RegisterEventHandler(OnProcessExit(target_action=first_map,on_exit=lambda event,context:
                             [OpaqueFunction(function=navigation)] if event.returncode==0 else [])),
        first_map,
        spill_keepout,
        astar,
        escape,
        people,
        rviz,
    ])
