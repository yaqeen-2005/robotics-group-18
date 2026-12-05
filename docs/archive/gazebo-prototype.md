# Gazebo prototype

## Original proposal

> The latest scope is **Cargo Aware Autonomous Pallet Transport Robot**.
> The original proposal below is retained as history; current implementation,
> ownership and remaining robot tasks are described in the
> [robot design and team guide](#ridgeback-design-handover).

Group 18: Peifeng Xu, Sirui Meng, Thomas Morris, Yaqeen Bharoochi, Yi Gu. 
Objective: Develop and evaluate an autonomous pallet transport robot that fulfils pickup and 
delivery requests in a simulated warehouse while avoiding obstacles and reported hazards. 
Scenario and Approach 
Our project will involve adapting an existing robot model, such as Clearpath’s Ridgeback, to 
autonomously transport pallets between pickup and delivery points in a simulated warehouse.  
The robot will be on wheels with a flat platform acting as the pallet carrying area.  It will first 
explore the unknown warehouse using SLAM to build a map for subsequent delivery tasks.  
Reported spills may be manually reported by workers and act as a forbidden area.  Manual 
control of the robot will be possible, temporarily disabling autonomous navigation and allowing it 
to be navigated out of situations it cannot handle.  Loading and unloading will be represented by 
the simulated attachment and removal of pallets while the robot is stationary.  The workflow will 
be as follows: receive a transport request, navigate to the pick-up location, wait for loading 
confirmation, navigate to the delivery destination, wait for unloading confirmation, then navigate 
back to the original waiting point.  We will use Gazebo for our simulation, ROS 2 for 
communication, Python for task control, and Nav2 for navigation. 

### System Requirements

This project targets the following software versions:

- Ubuntu 24.04.5 LTS (Noble Numbat)
- ROS 2 Jazzy Jalisco
- Gazebo Harmonic, using the `gz-harmonic` metapackage and Gazebo Sim (`gz-sim`) 8.15.0

ROS 2 Jazzy and Gazebo Harmonic are the recommended stable ROS/Gazebo combination for Ubuntu 24.04 LTS.

### Minimum Working Version 
For the stock Ridgeback and fixed-platform warehouse setup, see the
[warehouse simulation instructions](#gazebo-warehouse-milestone).

Our minimum requirements are autonomous SLAM mapping of an initially unknown warehouse, 
followed by localisation and navigation.  The robot will plan routes on its SLAM-generated map 
and distinguish temporary from persistent obstacles to wait, avoid or replan.  For the main 
functionality of the robot, it must be able to lift the crate using a simplified attachment 
mechanism, transport and release the crate. For our component interfaces, we will use LiDAR 
and odometry for the localisation, estimated pose and map for the pathfinding algorithm and a 
transport controller will manage crate pickup and delivery. 
### Evaluation 
To evaluate the success of our project, we must conduct repeated trials with varied crate 
locations, destinations and obstacles, Measure successful crate collection and delivery rate. 
We can evaluate localisation accuracy against Gazebo ground-truth position and the efficiency 
of paths by measuring route length, delivery time and collision count through either A* or fixed 
path algorithms. Evaluating the robot's ability to replan when unexpected obstacles block its 
route will be key due to the busy nature of a warehouse. The main success criteria and bare 
minimum is whether or not it can successfully collect and deliver at least one crate, navigate 
without collisions and complete a delivery using an automatically calculated route. 
### Plan 
- Thomas: Develop robot, lifting mechanism and warehouse simulation.  
- Xu: Implement SLAM mapping and localisation using LiDAR and odometry. 
- Yi: Develop A* pathfinding and autonomous navigation. 
- Yaqeen: Implement crate pickup, transport and delivery mechanisms. 
- Sirui: Implement obstacle avoidance, integration, testing and evaluation.  
 ● Main Risk: Integrating localisation, pathfinding and crate pickup within five weeks.  
 ● Fallback: Use predefined pickup and delivery stations with a simplified crate attachment 
mechanism, while retaining autonomous pathfinding and obstacle avoidance. 
 ● Reference: Hart, Nilsson and Raphael (1968), A Formal Basis for the Heuristic 
Determination of Minimum Cost Paths. IEEE Transactions on Systems Science and 
Cybernetics, 4(2), 100–107.

## Ridgeback design handover

> Legacy Ridgeback/Gazebo design. The active custom differential-drive robot is
> documented in the [Webots guide](../guides/running-the-robot.md).

The latest cargo-aware proposal supersedes the older responsibilities in the
original project README. Thomas owns robot/lift/physical attachment; Xu owns
the warehouse and task sequence; Yi owns SLAM/localisation; Sirui owns combined
launch and cargo-aware planning; Yaqeen owns sensing, odometry and motion limits.

### How the simulation is built

Gazebo runs the physical simulation: contact, gravity, joints and simulated
sensors. Its GUI displays that simulation and provides inspection and manual
controls. ROS nodes implement sensing interfaces, mapping, planning and tasks.

- SDF (`.sdf`) describes the world, models, collision shapes and simulation plugins.
- URDF/Xacro describes robot links and joints. Xacro adds reusable macros and
  parameters; Clearpath generates it from our `robot.yaml` configuration.
- YAML holds configuration. Python launch files start Gazebo and the ROS nodes.
- Python/C++ nodes implement behaviour; a visible model alone cannot navigate.

Use version-controlled files as the source of truth. The GUI is useful for
viewing, selecting objects, inspecting poses and trying layouts. An interactive
change is not automatically a change to this repository. Reproduce useful
changes in the source world/model and relaunch. CAD is unnecessary for simple
boxes, wheels, platforms and fixtures.

### Implemented foundation

We reuse the Clearpath Ridgeback R100 chassis, mecanum wheels, controller,
odometry, IMU and front Hokuyo LiDAR. `config/ridgeback_stock.yaml` is the baseline;
`config/ridgeback_platform.yaml` adds a fixed 0.70 × 0.60 × 0.04 m platform.
See the [run guide](#gazebo-warehouse-milestone) for tested geometry and results.

This is an adapted commercial base, not a robot designed entirely from scratch.
The plan's phrase “custom wheeled robot” should be interpreted explicitly with
the team: a customised Ridgeback saves substantial wheel/controller work. If
the assessment requires an original chassis, confirm that before replacing it.
The proposal itself does not require inventing a new drive base.

### Next robot milestones (not implemented yet)

1. Replace the fixed slab with a controlled vertical prismatic joint and platform
   in a custom Xacro extension. Include mass, inertia and hard travel limits.
   Keep the existing wheel controller; integrate a separate lift controller using
   the installed Gazebo/ros2_control interfaces. Choose stroke and carrying height
   together with the pickup fixtures, rather than arbitrarily lifting the robot.
2. Create simple dynamic pallet SDF models with collision shapes matching their
   full overhang, mass and inertia. Add fixed stands that support the pallets
   while leaving room for the chassis and lowered platform underneath.
3. Implement bounded pickup/release operations. Check station alignment, distance,
   low measured speed and lift state; confirm attachment only after the simulator
   actually establishes it. A rigid attachment is acceptable for this proposal.
   Test release without dropping the pallet through the floor or supporting stand.
4. Publish confirmed load state and geometry. Xu sequences operations; Sirui and
   Yaqeen acknowledge geometry and motion-limit changes before movement resumes.
   Failure or timeout leaves the robot stopped. A command request is not confirmation.
5. Verify repeated pickup/release, incorrect alignment, moving pickup rejection,
   sensor clearance with each cargo type, and stable loaded turns. Record limitations.

The current `links.box` slab has collision geometry but no added inertia. Do not
use the current motion check as evidence for payload dynamics or lifting.

### Cargo and passage design

Use metres, radians and seconds, with +x forward, +y left and +z up in `base_link`.
Keep `base_link` fixed to the chassis across loading. Define load poses relative
to it, including any offset and overhang. Normal/wide are geometry profiles;
fragile is a handling profile that can apply to either geometry.

For a centred rectangular envelope of length L and width W, a conservative
planning radius is `sqrt((L/2)^2 + (W/2)^2) + margin`. For offset loads or multiple
shapes, take the maximum distance from `base_link` to every footprint vertex,
then add the margin. Use the union of robot and load; the platform size alone
is not the empty robot footprint.

Illustrative design values, **not measured or active navigation configuration**:

| Item | Length × width | Circle diameter with 0.05 m margin |
| --- | --- | --- |
| Provisional empty envelope | 1.10 × 0.90 m | 1.52 m |
| Normal pallet | 0.80 × 0.60 m | Empty robot still governs if centred |
| Wide pallet | 1.20 × 1.40 m | 1.94 m |

The compact world has a 1.60 m shortcut and a 2.40 m alternative. These illustrate
empty-versus-loaded feasibility under a circular planner. Measure the actual
complete collision envelope (including wheels and sensors), confirm the safety
margin with Sirui and verify discretisation effects before freezing corridor
sizes. A rectangular robot can physically fit where the conservative circular
planner refuses a route; explain this in evaluation.

Only one node should own each TF transform. Clearpath currently supplies local
odometry; Yi adds `map -> odom`. Agree namespaced `/r100_0000/tf` and `tf_static`
handling with Sirui. Keep Gazebo ground truth out of navigation inputs. Existing
topics are listed in the run guide; future lift/load command names are not frozen.

### Sharing with teammates

These changes are currently local working-tree files. They are not on GitHub
until committed and pushed. Review `git diff` and untracked files, create a
feature branch, commit the source files and push it for team review. Generated
`.runtime/` files stay local. Each teammate checks out that branch/merged commit,
installs the compatible dependencies and runs the same launcher on their own PC.

This gives everyone the same reproducible simulation, not automatic access to
Thomas's running Gazebo window. A live shared simulator would require deliberate
network/ROS discovery configuration; it is unnecessary for normal collaboration.
Each developer should use their own ROS domain on a shared network, consistently
across their terminals, to avoid accidentally controlling another simulation.

Keep the tested package versions in the run guide and record version changes.
Different package versions can change generated controllers or models. The compact
world is stored in Git and needs no Fuel assets; Clearpath's warehouse downloads
assets on first use. Robot assets still come from the installed Clearpath packages.

## Gazebo warehouse milestone

> Legacy Gazebo setup retained for reference. The active simulation is now
> [Webots](../guides/running-the-robot.md). Results below apply only to the old Gazebo model.

Run these commands in Ubuntu/WSL Bash, from the repository root. Dependencies:
ROS 2 Jazzy, Gazebo Harmonic, and `ros-jazzy-clearpath-simulator`.
These are source configuration and scripts, not a colcon package yet; no build
is needed. They reuse Clearpath's installed warehouse and simulation launch.

For an introduction to Gazebo, the proposed lift/cargo design and team sharing,
read the [robot design guide](#ridgeback-design-handover).

### Compact project warehouse

An optional primitive-only starter world is included in `worlds/cargo_warehouse.sdf`.
It has a 12 × 10 m interior, a dividing wall with a 1.60 m shortcut and a 2.40 m
alternative, two simple shelves and coloured pickup/delivery markers. The markers
are not physical pickup stands. Pallets and lift/attachment behaviour are still
future work. Xu can edit this file as the warehouse owner.

Close any existing simulation, then run from the repository root:

```bash
WAREHOUSE_LAYOUT=compact bash ros2_ws/src/warehouse_simulation/scripts/launch_warehouse.sh platform
```

The robot starts at (0, -3). Green marker: (-3, -3); blue marker: (-3, 3).
The shortcut is centred at (-3, 0); the wide opening at (3, 0). All coordinates
are world coordinates for scenario construction, not navigation goals before
SLAM frame alignment. No occupancy map or navigation algorithm is loaded.

This layout avoids detailed meshes and Fuel downloads, reducing rendering work;
it does not fix the WSL GPU-driver problem. The default launcher still selects
Clearpath's original warehouse. Both layouts use the same robot configuration.

### Teammate setup

After these source changes are pushed and checked out on another Ubuntu 24.04
machine with ROS 2 Jazzy installed:

```bash
sudo apt update
sudo apt install ros-jazzy-clearpath-simulator
source /opt/ros/jazzy/setup.bash
WAREHOUSE_LAYOUT=compact bash ros2_ws/src/warehouse_simulation/scripts/launch_warehouse.sh platform
```

On Windows, run inside the Ubuntu WSL distro with GUI support. No local file
paths from Thomas's home directory are needed. Team members run separate local
simulations; cloning the repository does not connect to a shared live Gazebo.
The repository remote is `https://github.com/yaqeen-2005/robotics-group-18.git`.

### Launch and drive

```bash
bash ros2_ws/src/warehouse_simulation/scripts/launch_warehouse.sh stock
```

Wait for `Configured and activated platform_velocity_controller`. The first
launch downloads Gazebo Fuel assets and can take considerably longer.
In Gazebo, select the Teleop panel, using topic `/r100_0000/cmd_vel`.
Use small forward, sideways and turning commands in the clear spawn area.
Release the controls to stop. No physical gamepad is required; the warning
about missing `/dev/input/ps4` is expected without one.

Stop the launch with Ctrl+C and wait for Gazebo to close before switching:

```bash
bash ros2_ws/src/warehouse_simulation/scripts/launch_warehouse.sh platform
```

Run only one instance at a time. If Gazebo survives launch shutdown, close its
window before restarting. The launcher requests shutdown of ROS when Gazebo
exits, but upstream shell-launched Gazebo processes can survive a forced stop.

The launcher copies the selected YAML from `../robot_description/config/`
to `.runtime/clearpath/{stock,platform}/robot.yaml`. Clearpath writes its
generated descriptions, launch files and parameters there. `.runtime/`, including
ROS logs, is Git-ignored. Edit the source YAML, then relaunch; do not edit generated files.

The underlying command is:

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch clearpath_gz simulation.launch.py world:=warehouse \
  setup_path:="$PWD/.runtime/clearpath/stock" on_exit_shutdown:=true
```

The setup directory must already contain `robot.yaml` (the wrapper handles this).
Extra launch arguments can follow the wrapper's variant, for example `rviz:=true`.

### Verify

With the simulation running and teleop released, in a second terminal:

```bash
source /opt/ros/jazzy/setup.bash
python3 ros2_ws/src/warehouse_simulation/scripts/check_motion.py
```

This commands 0.15 m/s forward and sideways and 0.2 rad/s turning, each for
two simulated seconds, checks odometry response and LiDAR returns, and sends
zero velocity on exit. Only run it in a clear simulated area. It uses
`geometry_msgs/msg/TwistStamped` on `/r100_0000/cmd_vel`, as required by the
installed Clearpath version. Wheel odometry alone does not prove collision-free
physical movement, so also watch the robot move in Gazebo.

Visual acceptance checks for both variants:

- Warehouse geometry and a single Ridgeback appear, with wheels resting on the floor.
- Forward, sideways and turn commands move the chassis, and release stops it.
- The platform variant has a centred rectangular slab on the deck, with no
  intersection with the front LiDAR, wheels or body and no unstable bouncing.
- The sensor remains exposed below the slab; inspect from the side/front.

No map server, AMCL, Nav2 or SLAM is launched. Warehouse geometry is the physical
world, not a saved occupancy map. Clearpath's odometry EKF is active in `odom`;
the team can add SLAM later using `/r100_0000/sensors/lidar2d_0/scan`, odometry
and the namespaced TF topics. The motion check reports any occupancy-grid topics.

### Platform geometry

`ridgeback_stock.yaml` copies the installed Clearpath `r100_default.yaml`: R100,
namespace `r100_0000`, one front Hokuyo UST and the standard drive configuration.
`ridgeback_platform.yaml` adds only a fixed box, 0.70 × 0.60 × 0.04 m.

The installed R100 Xacro defines `default_mount` at z=0.295 m relative to
`base_link` (0.220 m riser origin + 0.075 m mount offset). The box centre is
0.020 m above that frame, giving a bottom at 0.295 m and top at 0.335 m.
Do not substitute the Husky example's `top_plate_link`.

The front LiDAR scan plane is z=0.1856+0.0474=0.2330 m, giving 62 mm vertical
clearance below the slab. Its collision box reaches z=0.2656 m and starts at
x=0.3622 m; the platform ends at x=0.3500 m. Thus the added geometry clears
both the scan plane and sensor collision body. The IMU is internal and unchanged.

Clearpath's `links.box` supplies visual and collision geometry, but **no added
mass/inertia**. This milestone validates fixed geometry and unloaded driving;
it does not validate payload dynamics, lifting, pallets or pickup stands.
See [Clearpath links configuration](https://docs.clearpathrobotics.com/docs/ros/config/yaml/links/).

### WSL performance

Check `glxinfo -B`: `llvmpipe` and `Accelerated: no` mean CPU rendering.
This machine exhibited that fallback, and a process-local test with
`GALLIUM_DRIVER=d3d12 glxinfo -B` failed to create a GLX context. Merely having
`/dev/dxg` and Mesa's D3D12 library installed did not enable acceleration.
No persistent graphics settings have been changed.

Keep only one simulator open; a small window can reduce GUI rendering cost.
Resolving the Windows/WSLg graphics driver path is still needed for smooth use.
Microsoft describes the GPU path and driver requirements in the
[WSLg documentation](https://github.com/microsoft/wslg) and
[GPU selection guide](https://github.com/microsoft/wslg/wiki/GPU-selection-in-WSLg).

### Recorded verification (2026-11-16)

Ubuntu 24.04.2 in WSL distro `Ubuntu`, ROS Jazzy, Gazebo Sim 8.15.0;
Clearpath simulator 2.9.4, config 2.9.8, platform description 2.9.17.
The repository's original Ubuntu 24.04.5 requirement differs from this tested host.

Stock: both controllers activated after a cached restart. Motion check measured
0.298 m forward, 0.306 m sideways, 0.398 rad turn; LiDAR had 720 rays and
690 finite returns. No occupancy-grid topics. Thomas confirmed physical driving
visually, but reported substantial lag. Sampled real-time factors were 0.52 and
0.78; these are snapshots, not a benchmark. The first cold launch had a controller
activation timeout. Logs are retained locally in `.runtime/`.

Platform: both controllers activated on a clean launch. Motion check measured
0.298 m forward, 0.299 m sideways and 0.398 rad turn; LiDAR again had 720 rays
and 690 finite returns, with no occupancy-grid topics. Generated SDF retained
both platform visual and collision boxes at z=0.315 m. Final visual inspection
of the platform remains for Thomas; the assistant cannot see the Gazebo window.
Gazebo's final physical pose was x=0.295 m, y=0.295 m, yaw=0.393 rad, confirming
chassis motion as well as wheel odometry. Performance remained poor: a later
platform sample reported real-time factor 0.061 (13.9 simulated seconds after
50.2 wall seconds). The milestone's motion checks pass, but smooth interactive
performance is unresolved.

Compact warehouse: SDF validation passed, passage collision edges were checked
at 1.60 and 2.40 m, and both controllers activated. The platform robot moved
0.298 m forward, 0.306 m sideways and 0.408 rad in the smoke test. Gazebo pose
was (0.295, -2.698) m with yaw 0.403 rad, consistent with the (0, -3) spawn.
LiDAR returned 720 rays, 690 finite, and no occupancy-grid topics were present.
A speed snapshot reported real-time factor 0.25; the simpler world still does
not resolve CPU-rendering lag. Visual inspection and autonomous route/load
experiments remain outstanding.
