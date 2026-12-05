# ROS 2 bridge and Nav2

## Bridge setup and launch

Drives the team's Webots pallet robot from ROS 2 Jazzy, as the base for Nav2.
It does not change anything under `webots/`: the launch file copies the
`webots/` folder to a runtime folder (default `.runtime/ros_bridge/`, ignored by
Git) and, in the copy only, sets the `TRANSPORT_ROBOT` controller to `<extern>`.
The facility supervisor (people, forklifts, orders, gates, spills) runs as usual.

### Setup (Windows + WSL2)

- Webots R2025a installed on Windows; Python on the Windows `PATH` for the facility controller.
- Ubuntu 24.04 in WSL2 with `ros-jazzy-desktop`, `ros-jazzy-webots-ros2`,
  `ros-jazzy-ros2-control`, `ros-jazzy-ros2-controllers`, `ros-jazzy-navigation2`,
  `ros-jazzy-nav2-bringup`, `ros-jazzy-slam-toolbox`, `ros-jazzy-teleop-twist-keyboard`.
- In WSL: `export WEBOTS_HOME=/mnt/c/<path to>/Webots`.
- The bridge discovers the Windows host through the WSL default route. Set `G18_WEBOTS_HOST` to override the address on a custom network.
- For onboard camera inference, install the camera requirements in a Linux Python environment. The driver looks in `~/.venvs/g18-mission` or the directory given by `G18_VISION_ENV`. With Ubuntu 24.04 and ROS Jazzy, create it from the repository root:

```bash
python3 -m venv --system-site-packages ~/.venvs/g18-mission
~/.venvs/g18-mission/bin/pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu
~/.venvs/g18-mission/bin/pip install 'numpy<2' 'opencv-python<4.12' -r ros2_ws/src/camera/requirements.txt
```

### Build and run

```bash
cd ros2_ws
colcon build --symlink-install --packages-select robot_bringup g18_nav2
source install/setup.bash
ros2 launch g18_nav2 final_mission.launch.py                          # autonomous demonstration
ros2 launch robot_bringup webots_bridge.launch.py                      # final_warehouse.wbt
ros2 launch robot_bringup webots_bridge.launch.py world:=integration_test.wbt
```

Arguments: `world` (file in `webots/worlds/`), `mode` (`realtime`/`fast`/`pause`),
`repo` (auto-detected), `runtime` (copy location). Keep the runtime path short:
the facility controller writes `results/final/<run>/ground_truth.csv`, and
Windows rejects paths over 260 characters (seen as `FileNotFoundError`).

Drive by keyboard (Jazzy's diff-drive controller expects `TwistStamped`):

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true
```

### Interface

| Topic | Type | Notes |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/TwistStamped` | diff_drive_controller; 0.5 s timeout stops the wheels |
| `/odom`, TF `odom→base_link` | `nav_msgs/Odometry` | wheel odometry only (slips on spills) |
| `/scan` | `sensor_msgs/LaserScan` | frame `front_lidar`, 180°, 12 m, 10 Hz; angle_min = −π/2, positive increment (`scan_normalizer` reverses Webots' `/scan_raw`, which slam_toolbox otherwise mirrors) |
| `/joint_states`, `/tf_static` | | robot_state_publisher uses the bridge URDF for wheel joints and fixed transforms, including the base footprint |
| `/clock` | | simulation time; use `use_sim_time:=true` everywhere |
| `/warehouse/status` | `std_msgs/String` | JSON `warehouse_status` (latched, ~2 Hz) |
| `/warehouse/command` | `std_msgs/String` | JSON facility command, e.g. `{"op":"report","id":"spill_1","value":true}` |
| `/warehouse/command_result` | `std_msgs/String` | JSON reply with echoed `request_id` |
| `/lift/command` | `std_msgs/Float64` | target height 0–0.6 m; applied once wheels are still for 0.4 s |
| `/lift/height`, `/lift/moving` | `Float64`, `Bool` | do not send `/cmd_vel` while `moving` is true |

Frames: `base_link` on the drive axle (x forward), `base_footprint` 0.15 m below,
`front_lidar` at (0.52, 0, 0.13). Wheel radius 0.15 m, separation 0.82 m.
Facility coordinates in `/warehouse/status` are in the `warehouse` frame; a
transform to the SLAM `map` frame is still needed.

Lift and pickup *decisions* belong to the pallet-transport owner; this package
only exposes the motor. Verified on 2026-11-19 in `final_warehouse.wbt`: controllers
active, 0.4 m/s command moved odom ≈1.16 m, lift reached 0.20 m, status packets
and a `traffic` command round-trip received. `slam_toolbox online_async_launch.py`
built and saved a map with default parameters (scan orientation checked against the west wall).

### Files

- `resource/pallet_robot.urdf` — frames, ros2_control joints, LiDAR and plugins
- `config/ros2_control.yaml` — diff-drive geometry, turn calibration (`wheel_separation_multiplier` 1.115, measured against ground truth) and velocity/acceleration limits
- `robot_bringup/scan_normalizer.py` — `/scan_raw` → `/scan` with increasing angles
- `robot_bringup/warehouse_bridge.py` — warehouse radio and lift plugin
- `launch/webots_bridge.launch.py` — world copy, Webots, Ros2Supervisor (clock), driver, controllers

## Delivery and recovery

After building and sourcing the ROS workspace, run `ros2 launch g18_nav2 final_mission.launch.py` to launch the Webots bridge in mission mode, SLAM Toolbox, Nav2 and the cargo manager. The footprint-aware [escape controller](../../ros2_ws/src/g18_nav2/g18_nav2/escape.py) implements recovery for a wedged robot. The [package tools](../../ros2_ws/src/g18_nav2/tools) include SLAM pose recording and drift analysis, A* plan recording and pedestrian scan replay.

## Pedestrian prediction

Workers in the warehouse walk to a random point, stop for 0.8–4.5 s and set off
again. The Nav2 obstacle layer and collision monitor only react to where a person
*is*. This feature tracks walking people with the LiDAR, predicts where each will
be over the next 3 s, and draws that prediction into both costmaps, so the planner
routes around a person's walk instead of stopping in front of them.

Owner: Sirui Meng. Nav2 path only (`nav2.launch.py`); the native Webots
mission controller used by the demonstration worlds does not use it.

### Run with prediction enabled or disabled

```bash
ros2 launch g18_nav2 nav2.launch.py                  # on (default)
ros2 launch g18_nav2 nav2.launch.py people:=false    # off
```

RViz: add a MarkerArray display on `/people/markers` (cylinder = tracked
person, red line = predicted 3 s path) and a Map display on `/people/mask`.

### Tracking pipeline

```
/scan ──► people_detect.candidates()   person-sized, foreground clusters within 8 m
      ──► people.PeopleTracker          one constant-velocity Kalman filter per person
      ──► predicted_disks()             position every 0.25 s up to 3 s, radius grows with uncertainty
      ──► people_detect.rasterize()     /people/mask (OccupancyGrid, map frame)
      ──► KeepoutFilter "people_filter" on the local and global costmaps
```

| File | Role |
|---|---|
| `g18_nav2/people.py` | Tracker and predictor (no ROS) |
| `g18_nav2/people_detect.py` | LiDAR clustering, person candidates, costmap mask (no ROS) |
| `g18_nav2/people_tracker.py` | ROS node: `/scan` in; `/people/mask`, `/people/filter_info`, `/people/markers` out |
| `tools/make_params.py` | Adds `people_filter` (a second `nav2_costmap_2d::KeepoutFilter`) to both costmaps |
| `launch/nav2.launch.py` | Starts the node; `people:=false` makes it publish an empty mask only |
| `tools/record_people_scans.py` | Records every scan with its map pose, for offline tuning |
| `tools/people_replay.py` | Replays a recording through the detector and tracker; scores them against Webots ground truth |
| `test/test_people.py`, `test/test_people_detect.py` | 21 unit tests |

### Detector and costmap design

- **Only movers are marked.** A warehouse is full of person-sized clusters
  (rack legs, pallet corners). Every candidate is tracked, but a track counts
  as a person only after it has moved 0.6 m. A person who never moves is left
  to the obstacle layer and collision monitor; the camera's YOLO detector is
  not wired in yet.
- **Foreground test.** A candidate must stand at least 0.3 m in front of the
  returns on both sides. A wall seen at a grazing angle breaks into
  person-sized pieces, but its neighbours are at the same depth.
- **Movers expire.** A mover standing still for more than 6 s (longer than any
  walker pauses), or unseen for more than 1 s, is no longer reported. The
  track itself lives on for up to 4 s out of view, so a person who reappears
  keeps the same identity.
- **Cost fades with time.** Where a person will be within 0.5 s is lethal; the
  cost then fades from 80 to 30 at 3 s, so the planner can still cross a
  distant prediction when there is no other way. Disks wider than 1.5 m are
  dropped (the guess says little by then), and the mask never covers the
  robot itself. Cells outside the disks are 0, never −1 (unknown).
- **Pose at scan time.** Each scan is placed with odom → scanner at the scan's
  own stamp plus the latest map → odom (slam_toolbox publishes it about once
  a second). Scans are queued and processed by a timer once their pose
  exists. Using the latest pose instead made walls seem to move while the
  robot turned, and a blocking `lookup_transform(timeout=…)` never succeeded
  under simulation time.
- **Tuned process noise.** Acceleration noise 0.45 m/s² keeps the 1 s
  prediction disk covering the true position ≥ 92 % of the time for walkers at
  0.4–0.9 m/s. A separate manoeuvre detector was tried and made no
  measurable difference, so it was removed.

## Package map and troubleshooting

The bridge lives in `ros2_ws/src/robot_bringup` and the navigation nodes, costmaps and launches in `ros2_ws/src/g18_nav2`. The native mission also imports code from `navigation` and `camera`. The directories `localisation` and `pallet_transport` contain placeholders. Active mapping and delivery code lives in `webots/localization` and `webots/controllers/pallet_robot`. For the earlier robot description and warehouse simulation packages see the [Gazebo archive](../archive/gazebo-prototype.md).

The standalone Nav2 launch defaults to the Smac planner and supports `planner:=astar`. The final mission launch selects A*. For a pedestrian on/off comparison use `people:=true` or `people:=false` with `nav2.launch.py`. Its explicit empty namespace addresses the earlier “No critics defined for FollowPath” bring-up failure. See the [held-out scan replay and navigation trials](../evaluation/validation-results.md#nav2-pedestrian-prediction-trials).
