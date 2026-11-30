"""Launch the final warehouse, onboard delivery controller, SLAM Toolbox and Nav2."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def include(package, file, arguments):
    path = os.path.join(get_package_share_directory(package),'launch',file)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),launch_arguments=arguments.items())


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode',default_value='realtime'),
        DeclareLaunchArgument('rviz',default_value='false'),
        DeclareLaunchArgument('trial',default_value='false'),
        include('robot_bringup','webots_bridge.launch.py',{'mission':'true','mode':LaunchConfiguration('mode'),
                                                          'trial':LaunchConfiguration('trial')}),
        include('g18_nav2','nav2.launch.py',{'planner':'astar','delivery':'true','rviz':LaunchConfiguration('rviz')}),
        Node(package='g18_nav2',executable='cargo_manager',output='screen',parameters=[{'use_sim_time':True}]),
    ])
