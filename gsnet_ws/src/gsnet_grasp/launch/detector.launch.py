"""GSNet grasp detector + camera TF (+ optional replay / RealSense).

Examples
  # no camera, no GPU: replay GSNet's example depth, fake grasps
  ros2 launch gsnet_grasp detector.launch.py backend:=mock replay:=true

  # real camera, real GSNet (start gsnet_server.py first), hand-eye from calibrate.py
  ros2 launch gsnet_grasp detector.launch.py realsense:=true \
      camera_pose_file:=/path/to/camera_pose.txt target_frame:=base_link
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node

from gsnet_grasp.paths import example_data


def _example(name):
    try:
        return example_data(name)
    except FileNotFoundError:
        return ""  # only needed for replay:=true


EXAMPLE_DEPTH = _example("depth.png")


def generate_launch_description():
    share = get_package_share_directory("gsnet_grasp")
    args = [
        DeclareLaunchArgument("backend", default_value="remote", description="remote | mock"),
        DeclareLaunchArgument("server_port", default_value="50051"),
        DeclareLaunchArgument("target_frame", default_value="base_link"),
        DeclareLaunchArgument("camera_frame", default_value="camera_color_optical_frame"),
        DeclareLaunchArgument("camera_pose_file", default_value="",
                              description="4x4 base_T_camera txt (calibrate.py output)"),
        DeclareLaunchArgument("camera_xyz", default_value="[0.0, 0.0, 0.0]"),
        DeclareLaunchArgument("camera_rpy", default_value="[0.0, 0.0, 0.0]"),
        DeclareLaunchArgument("publish_camera_tf", default_value="true"),
        DeclareLaunchArgument("replay", default_value="false"),
        DeclareLaunchArgument("max_width", default_value="0.0",
                              description="drop grasps wider than the gripper opening [m]"),
        DeclareLaunchArgument("mask_image", default_value="",
                              description="optional workspace mask png (white = keep)"),
        DeclareLaunchArgument("depth_png", default_value=EXAMPLE_DEPTH),
        DeclareLaunchArgument("realsense", default_value="false"),
        DeclareLaunchArgument("params", default_value=os.path.join(share, "config", "detector.yaml")),
    ]
    detector = Node(
        package="gsnet_grasp", executable="grasp_detector", name="grasp_detector", output="screen",
        parameters=[LC("params"), {"backend": LC("backend"), "target_frame": LC("target_frame"),
                                   "server_port": LC("server_port"),
                                   "mask_image": LC("mask_image"),
                                   "max_width": LC("max_width")}],
    )
    cam_tf = Node(
        package="gsnet_grasp", executable="camera_pose_tf", name="camera_pose_tf", output="screen",
        condition=IfCondition(LC("publish_camera_tf")),
        parameters=[{"camera_pose_file": LC("camera_pose_file"), "parent_frame": LC("target_frame"),
                     "camera_frame": LC("camera_frame"),
                     "xyz": LC("camera_xyz"), "rpy": LC("camera_rpy")}],
    )
    replay = Node(
        package="gsnet_grasp", executable="depth_replay", name="depth_replay", output="screen",
        condition=IfCondition(LC("replay")),
        parameters=[{"depth_png": LC("depth_png"), "frame_id": LC("camera_frame")}],
    )
    realsense = OpaqueFunction(function=_realsense, condition=IfCondition(LC("realsense")))
    return LaunchDescription(args + [detector, cam_tf, replay, realsense])


def _realsense(context):
    try:
        rs_share = get_package_share_directory("realsense2_camera")
    except Exception:
        raise RuntimeError("realsense:=true but realsense2_camera is not installed: "
                           "sudo apt install ros-jazzy-realsense2-camera")
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(rs_share, "launch", "rs_launch.py")),
        launch_arguments={"align_depth.enable": "true", "rgb_camera.color_profile": "1280,720,30",
                          "depth_module.depth_profile": "1280,720,30"}.items())]
