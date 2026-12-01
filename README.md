# GSNet → ROS 2 → MoveIt 2 抓取

把小五教程里的 GSNet（graspness，ICCV 2021）6-DoF 抓取检测包装成 ROS 2 Jazzy 节点，并用 MoveIt 2 执行抓取。

```
RealSense / 回放深度图                         gsnet_server.py（独立 Python 环境，GPU）
   │ depth + camera_info                         ▲  点云（15000 点）
   ▼                                             │  ▼ GraspNet 抓取 (Nx17)
grasp_detector ── 本地 socket ──────────────────┘
   │ TF: 相机 → 机器人基座（手眼标定）
   │ ~/detect_grasps 服务、~/grasps、~/grasp_markers
   ▼
grasp_executor（MoveIt 2）── ~/pick 服务：预抓取 → 直线接近 → 闭合 → 抬起 → 回 home
```

推理放在独立进程里，是因为 ROS 2 Jazzy 用 Python 3.12，而 GSNet 依赖的
MinkowskiEngine / pointnet2 / knn CUDA 扩展对 PyTorch、CUDA、gcc 版本很挑，两个环境互不干扰。

## 包

| 包 | 内容 |
|---|---|
| `gsnet_grasp_interfaces` | `Grasp.msg`、`DetectGrasps.srv` |
| `gsnet_grasp` | `grasp_detector` 节点、`depth_replay`（无相机测试）、`camera_pose_tf`（手眼标定 → 静态 TF）、`server/gsnet_server.py` |
| `gsnet_grasp_executor` | `grasp_executor`（C++，MoveGroupInterface）、Panda 仿真演示 launch |

GSNet 原始代码放在 `third_party/graspness`（不进 git）。

## 编译

```bash
sudo apt install ros-jazzy-moveit ros-jazzy-moveit-resources-panda-moveit-config
cd ~/gsnet_ros2_ws && source /opt/ros/jazzy/setup.bash
colcon build --symlink-install && source install/setup.bash
```

## 1. 先跑通链路（不需要 GPU）

`backend:=mock` 用"离相机最近的点 + 竖直向下"生成假抓取，**只用来验证 ROS/MoveIt 链路，不是 GSNet**。

```bash
ros2 launch gsnet_grasp_executor panda_demo.launch.py backend:=mock        # rviz:=false 可无界面
ros2 service call /grasp_executor/pick std_srvs/srv/Trigger
```

## 2. 接真正的 GSNet

终端 1（GSNet 环境，非 ROS 环境）：

```bash
python ~/gsnet_ros2_ws/src/gsnet_grasp/server/gsnet_server.py \
    --gsnet-root ~/gsnet_ros2_ws/third_party/graspness
```

终端 2：

```bash
ros2 launch gsnet_grasp_executor panda_demo.launch.py backend:=remote
```

### GSNet 环境注意事项

- 需要：PyTorch + CUDA、MinkowskiEngine、`pointnet2`、`knn`（都在 `third_party/graspness` 里用 `python setup.py install` 编译）、`graspnetAPI`、open3d。
- **RTX 50 系（Blackwell，sm_120）至少要 CUDA 12.8 + 支持 cu128 的 PyTorch**。原作者用的是 Python 3.8 + PyTorch 1.8，
  这个组合在 50 系显卡上跑不了；MinkowskiEngine 官方版本在 CUDA 12.x 下需要打补丁才能编译。
- `pointnet2` 的 `furthest_point_sample` 只有 CUDA 实现，所以没有 GPU 无法直接跑 GSNet。
- 建议用 conda 单独建环境，不要装进系统 Python（ROS 用的那个）。

## 3. 接真实相机和机械臂

```bash
sudo apt install ros-jazzy-realsense2-camera
ros2 launch gsnet_grasp detector.launch.py realsense:=true \
    camera_pose_file:=/path/to/camera_pose.txt target_frame:=base_link
```

- `camera_pose_file`：原教程 `calibrate.py` 输出的 4×4 `real/cam_pose/camera_pose.txt`（基座 → 相机，眼在手外），直接能用。
  也可以用 `camera_xyz` / `camera_rpy` 手动给。
- 深度话题默认是 realsense2_camera 的对齐深度 `/camera/camera/aligned_depth_to_color/image_raw`。
- `roi` / `z_min` / `z_max` / `mask_image` 限定桌面区域（相当于原代码的 `workspace_mask.png`）；
  `workspace_min/max` 在机器人坐标系里过滤抓取位置。

### 换成 UR5 + Robotiq

执行器参数（`config/panda_executor.yaml` 复制一份改）：

| 参数 | Panda 默认 | UR5 + Robotiq 示例 |
|---|---|---|
| `arm_group` | `panda_arm` | `ur_manipulator`（看你的 SRDF） |
| `gripper_group` | `hand` | 你的夹爪 group |
| `ee_link` | `panda_hand` | `tool0` |
| `tcp_offset` | `0.1034` | `tool0` 到指尖中心的距离（2F-85 约 0.15） |
| `gripper_open_state` / `close_state` | `open` / `close` | SRDF 里的命名状态 |
| `home_state` | `ready` | SRDF 里的命名状态 |
| `gripper_max_width` | `0.08` | `0.085` |

`ee_link` 的坐标轴必须是 **+Z = 接近方向、+Y = 手指闭合方向**；不是的话在 URDF 里加一个这样的 TCP link。
检测器 `target_frame` 要等于 MoveIt 的规划坐标系，否则执行器会跳过该抓取并提示。

## 坐标约定

GraspNet 抓取的旋转矩阵列向量是 x = 接近方向、y = 闭合方向。转换到 MoveIt 工具坐标系：
`R_tool = R_grasp · Ry(90°)`，和原 `grasp_real.py` 里的 `rot_y_0point5pi` 一致。
`approach_offset`（检测器）沿接近方向微调抓取深度，`tcp_offset`（执行器）把 TCP 位姿换算到 `ee_link`。

## 和原代码相比修掉的问题

- 原 `grasp_real.py` 调用 `gg.nms()` 但没接收返回值，NMS 实际没生效；服务器里改为 `gg = gg.nms().sort_by_score()`。
- 原 `UR_Robot.py` 里 ROS 服务客户端、`moveitServer.py` 里服务端注册都被注释掉，`grasp_ros()` 跑不通；这里用 `~/detect_grasps` + `~/pick` 两个服务重新串起来。

## 测试

```bash
cd src/gsnet_grasp && python3 -m pytest -q test
```
