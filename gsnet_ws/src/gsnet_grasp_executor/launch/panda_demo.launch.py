"""Simulated Panda (mock hardware) + GSNet detector + MoveIt 2 grasp executor.

  # wiring test, no GPU: example depth image + fake grasps
  ros2 launch gsnet_grasp_executor panda_demo.launch.py backend:=mock
  ros2 service call /grasp_executor/pick std_srvs/srv/Trigger

  # real GSNet: start server/gsnet_server.py first, then
  ros2 launch gsnet_grasp_executor panda_demo.launch.py backend:=remote
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def _example_mask():
    from gsnet_grasp.paths import example_data
    try:
        return example_data("workspace_mask.png")
    except FileNotFoundError:
        return ""


def generate_launch_description():
    panda_share = get_package_share_directory("moveit_resources_panda_moveit_config")
    exec_share = get_package_share_directory("gsnet_grasp_executor")
    gsnet_share = get_package_share_directory("gsnet_grasp")

    mc = (MoveItConfigsBuilder("moveit_resources_panda")
          .robot_description(file_path="config/panda.urdf.xacro",
                             mappings={"ros2_control_hardware_type": "mock_components"})
          .robot_description_semantic(file_path="config/panda.srdf")
          .planning_scene_monitor(publish_robot_description=True,
                                  publish_robot_description_semantic=True)
          .trajectory_execution(file_path="config/gripper_moveit_controllers.yaml")
          .planning_pipelines(pipelines=["ompl", "pilz_industrial_motion_planner"])
          .to_moveit_configs())

    args = [
        DeclareLaunchArgument("backend", default_value="mock", description="mock | remote"),
        DeclareLaunchArgument("server_port", default_value="50051", description="gsnet_server.py port"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("replay", default_value="true",
                              description="replay GSNet's example depth instead of a camera"),
        # camera above the table looking straight down (optical Z down)
        DeclareLaunchArgument("camera_xyz", default_value="[0.25, 0.0, 0.65]"),
        DeclareLaunchArgument("camera_rpy", default_value="[3.14159265, 0.0, 0.0]"),
        DeclareLaunchArgument("camera_pose_file", default_value=""),
        DeclareLaunchArgument("execute", default_value="true"),
        DeclareLaunchArgument("target_frame", default_value="world",
                              description="frame the detector reports grasps in (must be MoveIt's planning frame)"),
        DeclareLaunchArgument("max_width", default_value="0.08", description="Panda hand opening [m]"),
        DeclareLaunchArgument("mask_image", default_value=_example_mask(),
            description="workspace mask for the replayed example scene; '' to disable"),
    ]

    robot = [
        Node(package="tf2_ros", executable="static_transform_publisher", output="log",
             arguments=["--frame-id", "world", "--child-frame-id", "panda_link0"]),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="log",
             parameters=[mc.robot_description]),
        Node(package="controller_manager", executable="ros2_control_node", output="log",
             parameters=[os.path.join(panda_share, "config", "ros2_controllers.yaml")],
             remappings=[("/controller_manager/robot_description", "/robot_description")]),
        Node(package="controller_manager", executable="spawner",
             arguments=["joint_state_broadcaster", "panda_arm_controller", "panda_hand_controller",
                        "-c", "/controller_manager"]),
        Node(package="moveit_ros_move_group", executable="move_group", output="screen",
             parameters=[mc.to_dict()]),
        Node(package="rviz2", executable="rviz2", output="log", condition=IfCondition(LC("rviz")),
             arguments=["-d", os.path.join(exec_share, "config", "grasp_demo.rviz")],
             parameters=[mc.robot_description, mc.robot_description_semantic,
                         mc.planning_pipelines, mc.robot_description_kinematics, mc.joint_limits]),
    ]

    detector = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gsnet_share, "launch", "detector.launch.py")),
        launch_arguments={
            "backend": LC("backend"), "server_port": LC("server_port"), "replay": LC("replay"), "target_frame": LC("target_frame"),
            "camera_xyz": LC("camera_xyz"), "camera_rpy": LC("camera_rpy"),
            "camera_pose_file": LC("camera_pose_file"), "mask_image": LC("mask_image"),
            "max_width": LC("max_width"),
        }.items())

    executor = Node(
        package="gsnet_grasp_executor", executable="grasp_executor", name="grasp_executor",
        output="screen",
        parameters=[mc.robot_description, mc.robot_description_semantic,
                    mc.robot_description_kinematics, mc.joint_limits,
                    os.path.join(exec_share, "config", "panda_executor.yaml"),
                    {"execute": LC("execute")}])

    return LaunchDescription(args + robot + [detector, executor])
