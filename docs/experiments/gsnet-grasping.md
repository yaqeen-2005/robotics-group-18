# GSNet grasping

## GSNet → ROS 2 → MoveIt 2 抓取

This independent ROS workspace lives in `gsnet_ws/`. Its mock Panda demo exercises grasp execution. GPU inference needs the external GSNet assets listed below. From the repository root, enter `gsnet_ws` for the build instructions. The setup scripts and the [workspace test runner](../../gsnet_ws/scripts/run_all_tests.sh) live in that workspace. The original build and hardware instructions follow.

> 本目录是 Nav2 项目里独立的 colcon 工作空间，和 `../ros2_ws`（Nav2）分开编译、互不影响。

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

### 包

| 包 | 内容 |
|---|---|
| `gsnet_grasp_interfaces` | `Grasp.msg`、`DetectGrasps.srv` |
| `gsnet_grasp` | `grasp_detector` 节点、`depth_replay`（无相机测试）、`camera_pose_tf`（手眼标定 → 静态 TF）、`server/gsnet_server.py` |
| `gsnet_grasp_executor` | `grasp_executor`（C++，MoveGroupInterface）、Panda 仿真演示 launch |

GSNet 原始代码和权重放在 `gsnet_ws/third_party/graspness`（不进 git，从课程资料 `graspness(copy).rar` 解压）。
代码会自动在上级目录里找 `third_party/graspness`；放在别处时设置环境变量 `GSNET_ROOT`。

### 编译

```bash
sudo apt install ros-jazzy-moveit ros-jazzy-moveit-resources-panda-moveit-config
cd gsnet_ws && source /opt/ros/jazzy/setup.bash   # 在仓库根目录下
colcon build --symlink-install && source install/setup.bash
```

### 1. 先跑通链路（不需要 GPU）

`backend:=mock` 用"离相机最近的点 + 竖直向下"生成假抓取，**只用来验证 ROS/MoveIt 链路，不是 GSNet**。

```bash
ros2 launch gsnet_grasp_executor panda_demo.launch.py backend:=mock        # rviz:=false 可无界面
ros2 service call /grasp_executor/pick std_srvs/srv/Trigger
```

### 2. 接真正的 GSNet

终端 1（GSNet 环境，非 ROS 环境）：

```bash
python src/gsnet_grasp/server/gsnet_server.py   # 在 gsnet_ws/ 下运行
```

终端 2：

```bash
ros2 launch gsnet_grasp_executor panda_demo.launch.py backend:=remote
```

#### 搭 GSNet 环境（已在 WSL2 + RTX 5070 Laptop 上验证）

```bash
scripts/01_setup_gsnet_env.sh   # Miniforge + conda 环境 gsnet：Python 3.10、CUDA 12.8 nvcc、PyTorch 2.7.1+cu128
scripts/02_build_gsnet_ext.sh   # 打补丁并编译 MinkowskiEngine、pointnet2、knn，安装 graspnetAPI
```

前提：`third_party/graspness` 是课程资料里 `graspness(copy).rar` 解压出来的目录（含权重 `np15000_..._epoch10.tar`）。
脚本可重复运行；下载约 6 GB，MinkowskiEngine 编译约 10 分钟（`MAX_JOBS=4`，16 GB 内存）。

实测（RTX 5070 Laptop 8 GB）：服务器启动时预热约 3–9 s；之后每次推理约 0.2 s（ROS 节点端含点云处理约 0.3 s）。

为什么要打补丁（`patches/`）：

| 问题 | 处理 |
|---|---|
| RTX 50 系是 sm_120，需要 CUDA ≥ 12.8；原作者的 PyTorch 1.8 不支持 | PyTorch 2.7.1+cu128，`TORCH_CUDA_ARCH_LIST=12.0` |
| MinkowskiEngine：CUDA 12 的 thrust 不再间接包含头文件 | 补 `thrust/execution_policy.h` 等 include |
| MinkowskiEngine：自带的 `nvtx3.hpp` 和新版 NVTX 头冲突 | 去掉 NVTX 性能标注（只影响 profiler，不影响计算） |
| MinkowskiEngine：`thrust::pair` 现在是 `cuda::std::pair`，gcc 13 的 `unique_ptr→shared_ptr` 构造出现 `__to_address` 歧义 | `reserve()` 改为用“裸指针 + 原 deleter”构造 shared_ptr，所有权语义不变 |
| pointnet2 / knn：PyTorch 2 删除了 THC 和 `.type().is_cuda()` / `.data<T>()` | 换成 `c10::cuda::CUDACachingAllocator`、`.is_cuda()`、`.data_ptr<T>()` |
| graspnetAPI 的 setup.py 钉死老版本（`transforms3d==0.3.1` 等） | `--no-deps` 安装，只装实际用到的依赖 |

只测推理、不用 ROS：

```bash
conda activate gsnet
python src/gsnet_grasp/server/gsnet_server.py &
python src/gsnet_grasp/server/example_client.py     # 用 doc/example_data 场景，打印前 10 个抓取
```

`pointnet2` 的 `furthest_point_sample` 只有 CUDA 实现，所以 GSNet 必须有 GPU。

### 3. 接真实相机和机械臂

```bash
sudo apt install ros-jazzy-realsense2-camera
ros2 launch gsnet_grasp detector.launch.py realsense:=true \
    camera_pose_file:=/path/to/camera_pose.txt target_frame:=base_link
```

- `camera_pose_file`：原教程 `calibrate.py` 输出的 4×4 `real/cam_pose/camera_pose.txt`（基座 → 相机，眼在手外），直接能用。
  也可以用 `camera_xyz` / `camera_rpy` 手动给。
- 深度话题默认是 realsense2_camera 的对齐深度 `/camera/camera/aligned_depth_to_color/image_raw`。
- `max_width`：夹爪最大开口，比它宽的抓取先过滤掉再取前 N 个（GSNet 常给出 8–10 cm 的抓取，Panda 只能开 8 cm）。
- `roi` / `z_min` / `z_max` / `mask_image` 限定桌面区域（相当于原代码的 `workspace_mask.png`）；
  `workspace_min/max` 在机器人坐标系里过滤抓取位置。

#### 换成 UR5 + Robotiq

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

### 坐标约定

GraspNet 抓取的旋转矩阵列向量是 x = 接近方向、y = 闭合方向。转换到 MoveIt 工具坐标系：
`R_tool = R_grasp · Ry(90°)`，和原 `grasp_real.py` 里的 `rot_y_0point5pi` 一致。
`approach_offset`（检测器）沿接近方向微调抓取深度，`tcp_offset`（执行器）把 TCP 位姿换算到 `ee_link`。

### 和原代码相比修掉的问题

- 原 `grasp_real.py` 调用 `gg.nms()` 但没接收返回值，NMS 实际没生效；服务器里改为 `gg = gg.nms().sort_by_score()`。
- 原 `UR_Robot.py` 里 ROS 服务客户端、`moveitServer.py` 里服务端注册都被注释掉，`grasp_ros()` 跑不通；这里用 `~/detect_grasps` + `~/pick` 两个服务重新串起来。

### 测试

```bash
scripts/run_all_tests.sh                     # 全部（约 15 分钟，需要 gsnet 环境 + GPU）
SKIP_GSNET_BUILD=1 scripts/run_all_tests.sh  # 跳过重新编译 GSNet 扩展
```

在**没有激活 conda** 的终端里运行。日志和每项结果的 JSON 在 `/tmp/gsnet_itest`。共 34 项：

| 部分 | 覆盖内容 |
|---|---|
| 编译 | 从零 `colcon build`；`colcon test`（12 个 pytest，0 个测试算失败）；`02_build_gsnet_ext.sh` 可重复运行 |
| GSNet 服务器 | 示例场景 10 个抓取（排序、在点云范围内、旋转正交）；两次结果一致；预热后延迟；错误请求 / 超大长度头不会让服务器挂掉 |
| 检测节点 | mock 与真 GSNet：坐标系、工具朝向、PoseArray 和 RViz 标记、排序、`max_width`、位置、延迟；连续模式；错误路径：无数据、数据过期、TF 缺失、工作空间为空、服务器没开（节点不挂）；`camera_pose.txt` → TF |
| MoveIt 执行器 | mock 连续 3 次抓取；检测服务消失；`execute:=false` 只规划；坐标系不一致；真 GSNet 抓取 2 次 |

单元测试单独跑：`colcon test --packages-select gsnet_grasp && colcon test-result --verbose`。
