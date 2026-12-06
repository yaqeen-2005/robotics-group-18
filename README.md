# Cargo-aware autonomous pallet transport robot

Group 18 · Peifeng Xu, Sirui Meng, Thomas Morris, Yaqeen Bharoochi and Yi Gu

A differential-drive robot learns the layout of a simulated warehouse from wheel encoders and LiDAR, collects a pallet, delivers it to a receiving stand and returns to parking. Picking up a wide or long pallet changes which passages the robot can use. Heavy and fragile loads reduce its speed, acceleration and turning limits.

## Run a delivery

1. Install Webots R2025a. From the repository root, install the Python dependencies for the interpreter used by Webots with `python -m pip install -r webots/requirements.txt`.
2. Open the [compact training warehouse](webots/worlds/compact_evaluation.wbt) for a first run or [Meridian](webots/worlds/final_warehouse.wbt) for the full 96 × 64 m warehouse.
3. Press **Play**, click the 3D view and press **B**. Watch the order board, onboard map, pickup, receipt and return to parking. For station discovery followed by operator dispatch, use the [operator guide](docs/guides/running-the-robot.md).

## Repository layout

| Directory | Purpose |
|---|---|
| [webots](webots/) | Active simulator. Worlds, robot and pallet models, warehouse supervisor, native controllers and trial tools. |
| [ros2_ws](ros2_ws/src/) | Navigation and perception modules, Webots bridge and optional ROS 2 Jazzy/Nav2 stack. Also contains the earlier Gazebo packages. |
| [gsnet_ws](gsnet_ws/) | Independent ROS 2 and MoveIt 2 grasping experiment with a simulated arm. Warehouse deliveries use the pallet robot’s physical lift. |
| [docs](docs/) | Operating guides, system descriptions, evaluation evidence, project history and the [technical report](docs/Group_18_Technical_Report.pdf). |

## Documentation

| Task | Read |
|---|---|
| Operate the robot or select a scenario | [Manual and autonomous operation](docs/guides/running-the-robot.md) · [Worlds and demonstrations](docs/guides/worlds-and-demonstrations.md) |
| Understand the native system | [Robot, loads and warehouse](docs/system/robot-and-warehouse.md) · [Perception and mapping](docs/system/perception-and-mapping.md) · [Navigation and dispatch](docs/system/navigation-and-dispatch.md) |
| Launch ROS navigation or inspect pedestrian prediction | [ROS 2 bridge and Nav2](docs/system/ros2-and-nav2.md) |
| Reproduce or interpret the results | [Report evidence and original runs](docs/evaluation/evidence/README.md) · [Experiment protocol](docs/evaluation/experiment-protocol.md) · [Validation results](docs/evaluation/validation-results.md) |
| Reproduce a standalone experiment | [A* weight training](docs/experiments/astar-weight-training.md) · [GSNet grasping](docs/experiments/gsnet-grasping.md) |
| Trace authorship and project evolution | [Team contributions](docs/project/team-contributions.md) · [Original Gazebo proposal and prototype](docs/archive/gazebo-prototype.md) |
