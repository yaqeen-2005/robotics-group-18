# Cargo Aware Autonomous Pallet Transport Robot

See the [feature-to-world table and observer guide](webots/DEMONSTRATIONS.md) for the mini warehouse, the five staged demonstrations and their evaluation commands.

Group 18: Peifeng Xu, Sirui Meng, Thomas Morris, Yaqeen Bharoochi, Yi Gu.

The active simulation is now **Webots R2025a with a native Python controller**.
ROS 2 is not needed to open the warehouse or manually drive and lift.

Open [`webots/worlds/warehouse.wbt`](webots/worlds/warehouse.wbt) in Webots.
Read the [setup and manual acceptance checklist](webots/README.md) first.

For the final project environment, open [Meridian distribution hall](webots/worlds/final_warehouse.wbt).
The [final-world operator guide](webots/FINAL_WAREHOUSE.md) includes a floor plan, pickup instructions, team interfaces and the validated delivery run.

For team feature integration, open
[`webots/worlds/integration_test.wbt`](webots/worlds/integration_test.wbt).
This larger test warehouse adds varied cargo, moving people/forklift, spill
reporting, controlled blockages and a pallet output bay. See the
[integration run guide and interfaces](webots/INTEGRATION_TEST.md).

Arm grasping (GSNet 6-DoF grasp detection + MoveIt 2) lives in its own colcon
workspace, [`gsnet_ws/`](gsnet_ws/README.md), separate from the Nav2 workspace
in `ros2_ws/`.

## Current implementation

- Compact warehouse with a narrow shortcut, wide alternative, shelves and stands.
- Custom differential-drive robot with physical wheels, low-friction supports,
  a motorised platform, collision geometry and mass.
- Reusable normal/wide pallet models and a front LiDAR device.
- Keyboard driving and lift control, with a stationary check before lift commands.

In the final warehouse, press **Play** and click **Start autonomous mode**. The robot builds its map while working, selects a ready pallet, docks, adjusts clearance and motion to its load, delivers and returns to parking. See the final-world guide for dependencies, controls and reproducible trials.

## Repository layout and ownership

- `webots/`: final warehouse, physical pallets, facility supervisor and onboard delivery controller.
- `ros2_ws/src/navigation/`: Yi's A* planner, unknown-map exploration,
  door/person risk handling, event store, training artifacts and mock delivery
  demonstrations. The final controller uses these modules on its live observations.
- `ros2_ws/src/camera/`: Yi's pretrained YOLO person detector. The Webots
  person-camera probe and realistic worker assets are under `webots/`.
- `ros2_ws/src/robot_bringup/` and `ros2_ws/src/g18_nav2/`: Webots bridge, SLAM Toolbox, Nav2 and final mission launch.
- `ros2_ws/src/robot_description/` and `warehouse_simulation/`: legacy Gazebo prototype.
- `docs/archive/README-gazebo.md`: previous project README, preserved verbatim.

Thomas owns the physical robot, lift and load geometry. Xu owns warehouse exploration and tasks.
Sirui owns integration and cargo-aware planning. The final mission combines Yi's navigation and
camera components with Yaqeen's LiDAR sensing, wheel odometry, SLAM sensor interface and
cargo-aware motion control, including automatic cargo profile switching.

The project objective remains mapping an initially unknown warehouse, completing
pallet deliveries and adapting clearance and motion to cargo. Reused and AI-assisted work must be recorded in
contribution/report declarations.

## Pedestrian prediction and avoidance (Nav2)

The Nav2 stack (`ros2 launch g18_nav2 nav2.launch.py`) now tracks walking people with
the LiDAR, predicts where each will be over the next 3 s, and keeps the planner out of
that path. Turn it off with `people:=false`. Details, design decisions and evaluation:
[`ros2_ws/src/g18_nav2/PEOPLE_AVOIDANCE.md`](ros2_ws/src/g18_nav2/PEOPLE_AVOIDANCE.md).

Changes (all in `ros2_ws/src/g18_nav2/`):

- New `people_tracker` node: person-sized, foreground LiDAR clusters within 8 m;
  a constant-velocity Kalman tracker; only people who have walked are marked.
- New `/people/mask` keep-out mask, drawn by a second `KeepoutFilter`
  (`people_filter`) on both costmaps. Where a person will be within 0.5 s is lethal,
  and the cost fades out to 3 s.
- `nav2.launch.py`: starts the node (`people:=true|false`). It also now passes
  `namespace:=''` to Nav2, fixing a bring-up failure ("No critics defined for
  FollowPath") that appeared after the latest main merge with RViz enabled.
- Tools to record scans and score the tracker against Webots ground truth
  (`tools/record_people_scans.py`, `tools/people_replay.py`) and 21 unit tests.

Measured against ground truth in `final_warehouse.wbt`: on a route not used for
tuning, 3 % of reported moving people were false (85 % before tuning). With the feature
on vs off over 3 seeds, the robot reached 7/12 vs 4/12 goals, with a worst clearance to a
worker of 0.50 m vs 0.27 m. That sample is too small to claim a safety gain.
Nav2 path only: the native mission controller used by the demonstration worlds does not
use it.
