# Perception and mapping

## Record SLAM sensor inputs

For SLAM input recording, set `G18_SLAM_SENSOR_LOG` to an absolute path to
a new JSONL file before launching Webots from that PowerShell session. Choose
a file under `webots/results/slam/` to keep local captures out of Git.
Open the compact warehouse, press Play, click the 3D view, and use W, A/D,
then Space for a short straight, turn, and stop capture. Pause when finished.

The first line describes the LiDAR geometry relative to the robot origin,
wheel geometry, and sampling period. Each later line contains simulation
time in seconds, left and right encoder angles in radians, and one array of
LiDAR ranges in metres in Webots' native order. A JSON null denotes a
non-finite sensor reading, including out-of-range returns. Restart Webots
with a fresh output path for a new recording.

## LiDAR and encoder frame

Webots R2025a, native Python. No ROS, ground truth, or plotting required by the sensor interface. Use the existing robot controller and step loop.

### Controller integration

Import `SensorInterface` from `sensor_interface`. After creating the existing `lidar` and `odometry` objects, create:

```python
sensors = SensorInterface(
    lidar.resolution, lidar.fov,
    lidar.lidar.getMinRange(), lidar.lidar.getMaxRange()
)
```

Inside the existing simulation loop, after collecting `now`, `scan` and `angles` (left/right encoders), replace the existing odometry update with:

```python
odom_updated = odometry.update(angles[0], angles[1], now)
sensor_frame = sensors.capture(now, scan, odometry, odom_updated)
```

Do not update odometry twice in a step. The first encoder sample establishes the baseline, so the first frame is skipped. Invalid or duplicate odometry updates and scans with unexpected length yield `None`. Keep the existing motor and lift controls unchanged. SLAM can consume `sensor_frame` in this loop, only if it is not `None`.

### Frame fields

| Field | Meaning |
|---|---|
| `time_s` | Webots simulation time when the observations were read; seconds, not a per-ray timestamp |
| `ranges_m` | Original ordered scan; metres, including infinity and other invalid measurements |
| `angles_rad` | Approximate ray-centre angles in radians, same order and length as ranges; left positive |
| `points_lidar_m` | Valid 2D obstacle endpoints relative to LiDAR, metres |
| `points_base_m` | Same endpoints relative to drive axle, metres |
| `odom_pose` | Estimated `(x, y, heading)` relative to initial axle position and heading; metres, radians |
| `velocity` | Estimated `(linear, angular)` velocity, m/s and rad/s |
| `lidar_offset_m` | Sensor origin relative to axle `(0.52, 0.0)` metres; no yaw offset |
| `min_range_m`, `max_range_m` | Range limits (original model: 0.05 and 12 m) |

All local frames use +x forward, +y left and positive yaw counterclockwise. The original model has a single 180-degree cylindrical LiDAR layer with 360 readings. Angular bin centres are an approximation consistent with the current `lidar.py`. Filtered points do not retain raw indices; use the paired `ranges_m` and `angles_rad` for ray-based mapping. Infinity can represent either too near or too far, so do not automatically mark an infinite ray free. An all-invalid scan has no hits, not proof of empty space. The low LiDAR can see beneath cargo; it does not detect all overhead obstacles.

Use `points_base_m` for robot-relative scan matching; for occupancy-grid raycasting, start each ray at the transformed `lidar_offset_m`, not at the axle. SLAM owns the map-frame transform and drift correction. Odometry is not warehouse ground truth. The physical motor-control track remains 0.82 m; the current 0.911 m odometry-only effective track is a provisional calibration based on manual turns, not a measured physical dimension. Revalidate with simulator ground truth in evaluation only. No autonomous path following or cargo motion control is provided here.

### Tests

From repository root:

```powershell
python -m unittest discover -s webots/tests -p "test_*.py"
```

Then open the small warehouse in Webots and check that frames update while driving, turning and stopping. Check raw range count, pose, velocities, and that all existing controls and snapshot plots still work. Absolute sensor accuracy, effective track calibration and actual SLAM integration remain to be validated. This is a proposed in-process interface; agree it with mapping/localisation teammates before they depend on it.

## Differential-drive odometry

Replay a Webots sensor log from the repository root:

```powershell
py webots/localization/odometry.py webots/results/slam/drive-validation.jsonl --csv webots/results/slam/odometry.csv
```

To generate a figure, add `--plot webots/results/slam/odometry.png` with
Matplotlib installed. CSV output and the odometry class use only Python's
standard library. See the [sensor recording guide](perception-and-mapping.md#record-slam-sensor-inputs) to capture
another run.

### Pose interface

- `DifferentialDriveOdometry.update(left_rad, right_rad)` accepts cumulative
  encoder angles and returns `(x_m, y_m, yaw_rad)`.
- The first valid encoder pair establishes pose `(0, 0, 0)` at the drive axle
  midpoint. The startup frame points forward along +x, left along +y, and
  has positive yaw toward the left. Yaw is wrapped to ±π.
- The CSV has `time_s,x_m,y_m,yaw_rad`. Time comes from the simulation clock.
  Wheel radius and track come from the log header. LiDAR fields are unused
  in this estimator.
- A record with a missing encoder value is skipped. The next valid pair
  integrates the accumulated angle change from the previous valid pair as
  one arc. Accuracy may decrease if the robot changes its curvature in the gap.
- Mapping consumers need an explicit transform from this startup frame to
  their map frame. A map-relative pose requires alignment or correction.

The model converts wheel rotation into wheel travel using the wheel radius.
The mean wheel travel gives centre displacement and the right-minus-left
wheel travel divided by track gives heading change. Each interval is
integrated as a constant-curvature arc. Wheel slip and parameter errors
accumulate over time. A synchronized Webots ground-truth comparison is
needed to quantify positioning error.

### Build an occupancy grid

From the repository root, replay a sensor log with:

```powershell
py -m webots.localization.mapping webots/results/slam/drive-validation.jsonl --output webots/results/slam/occupancy.json --plot webots/results/slam/occupancy.png
```

Omit `--plot` to run without Matplotlib. The default resolution is 0.10 m
per cell. Each scan is paired with the encoder pose from the same log row.
The mapper rotates and translates the LiDAR offset and beams into the
startup odometry frame. It marks ray interiors as free evidence and hit
endpoints as occupied evidence. Evidence is capped, and an endpoint takes
priority over a free observation of the same cell within a scan.

The JSON supplies the timestamp, final pose, grid dimensions, resolution,
and origin in the startup odometry frame. The origin is the lower-left
corner of cell `grid[0][0]`; increasing indices follow +x and +y. Convert a
position to a grid index by subtracting the origin, dividing by resolution,
then rounding down. Values are `-1` unknown, `0` free, and `100` occupied.
Map bounds can change as new areas are observed, so use each snapshot's origin.

This baseline assumes a single horizontal cylindrical LiDAR layer. It skips
null or out-of-range returns because a null in the sensor log does not
identify whether a return was too near or too far. The map uses encoder
odometry and will inherit drift and wheel slip. Scan matching, loop closure,
and live map publishing remain future integration work.

### Live mapping in Thomas's final warehouse

The separate live mapper combines encoder prediction with local scan-to-grid
alignment. It initializes at AMR01, integrates selected scans after motion,
and atomically publishes the latest warehouse-frame grid as new scans arrive.
From the repository root in PowerShell:

```powershell
$env:G18_WAREHOUSE_MAP = Join-Path $PWD 'webots/results/mapping/live.json'
$world = Join-Path $PWD 'webots/worlds/final_warehouse.wbt'
& 'C:/Program Files/Webots/msys64/mingw64/bin/webots.exe' $world
```

Use the normal keyboard controller to visit additional aisles. Starting
elsewhere requires setting G18_LOCALIZATION_START to the initial [x,y,yaw]
in warehouse metres and radians. This mapper targets the final warehouse.
The JSON provides the grid, origin, estimated pose, time, and surveyed station
locations. Station labels are annotations only. LiDAR supplies the occupancy
observations. Read the current warehouse order to pair a lane with a dock.
Transient obstacles may appear in the map; use fresh local sensing for driving.

To reproduce the scripted delivery-corridor evaluation, run
`py webots/tools/smoke_final.py --mapping`, then
`py -m webots.localization.check_route_map TRIAL_FOLDER webots/results/mapping/final-P03-D01`
with Matplotlib installed. Substitute the run directory printed by the smoke
test. The test driver uses privileged steering; the mapper sees only encoders,
LiDAR and the configured start. Evaluation compares poses at integrated scans
and searches the known free grid between the P03 and D01 approach points
with 0.825 m radial clearance plus a cell-corner margin. The output describes
the observed corridor. Unseen parts of the hall remain unknown.

## Warehouse-frame pose

The Webots manual controller can publish the latest estimated pose at 10 Hz
of simulation time. For the unmodified final warehouse spawn, set these
variables before launching Webots from PowerShell in the repository root:

```powershell
$env:G18_LOCALIZATION_START = '[-38, -3.3, -1.570796327]'
$env:G18_LOCALIZATION_POSE = Join-Path $PWD 'webots/results/localization/pose.json'
$world = Join-Path $PWD 'webots/worlds/final_warehouse.wbt'
& 'C:/Program Files/Webots/msys64/mingw64/bin/webots.exe' $world
```

Use an unused output path for each run. The initial pose is the configured
parking bay in warehouse ENU metres and radians. Supply a different pose if
the robot starts elsewhere. The JSON fields are `frame`, `time_s`, `x_m`,
`y_m`, and `yaw_rad`. Consumers should check that simulation time advances
before using a sample. Odometry updates on every valid encoder pair.

### Repeat the final warehouse trial

```powershell
py webots/tools/smoke_final.py --localization
py -m webots.localization.evaluate <path-to-paired.csv>
```

The fixture uses seed 18000 and a scripted P03-to-D01 delivery with privileged
steering. The estimator receives the configured starting pose and wheel
encoders. Supervisor truth is recorded alongside estimates for evaluation.
The closing sample is after the robot backs out of the receiving dock.

In the local trial, over 3,995 paired samples, position RMSE was 4.92 m,
heading RMSE was 14.01 degrees, and the final error was 8.34 m and
10.16 degrees. The estimate uses the same frame as the station coordinates.
This encoder baseline requires external pose correction before closed-loop
autonomous delivery or docking. Keep it as an odometry input when integrating
a scan-based localization system.

## Standalone Webots frontier detector

Initial standalone component for Xu's autonomous exploration work. It needs
Python 3 only; Webots, ROS and a running SLAM system are not required.

### Interface

`find_frontiers(grid)` returns a list of `(x, y)` cell coordinates, ordered by
row then column. Input is a rectangular sequence of rows, indexed `grid[y][x]`:

| Value | Meaning |
| --- | --- |
| -1 | Unknown |
| 0 | Free |
| 100 | Occupied |

These values match the existing navigation text-map loader. Intermediate
occupancy probabilities are not accepted; future SLAM integration must define
explicit classification thresholds before calling this function.

A frontier is a free cell with at least one unknown neighbour above, below,
left or right. Diagonals and positions outside the map do not count. Each cell
appears at most once. The input is not modified. Empty grids return `[]`;
ragged grids or unsupported cell values raise `ValueError`.

Example with `webots/exploration` on the Python import path:

```python
from frontier import find_frontiers

grid = [
    [100, 100, 100, 100],
    [100,   0,   0,  -1],
    [100, 100, 100, 100],
]
assert find_frontiers(grid) == [(2, 1)]
```

Coordinates are grid indices, not metres or Webots world coordinates. Runtime
is O(height * width), with output storage proportional to frontier count.

### Run tests

From the repository root:

```sh
python -m unittest discover -s webots/exploration -p "test_*.py" -v
```

Tests cover uniform maps, obstacles, cardinal versus diagonal adjacency, map
edges, coordinate ordering, duplicate prevention, input preservation and invalid
inputs. They use synthetic maps, not SLAM results or simulation measurements.

### Current limits and next steps

This detects frontier cells only. It does not build a map, measure coverage,
check reachability or robot clearance, select goals, or command the robot.
A frontier cell is not automatically a safe navigation target. No detected
frontiers does not by itself prove exploration is complete (an entirely unknown
map also has none).

Next: group adjacent frontier cells, select safe reachable targets with the
planner, then connect map/pose inputs and navigation feedback in Webots. Coverage
evaluation will require a fixed evaluation region and agreed coordinate alignment.

### Contribution note

This initial module, tests and documentation were prepared with Codex assistance.
Record this assistance in the team's contribution/report declaration as required
by the project README.

## Navigation frontier selection

This module chooses where the robot should explore when parts of the map are unknown or have confidence below a configured threshold. It reuses `common` for map data and `astar` for paths to selected frontier targets.

Frontier detection is adapted from Xu's `origin/codex/exploration-frontiers` implementation (commit `398f480`). Its original four-neighbour rule is retained, with support added for the navigation attribute map and confidence threshold.

`FrontierExplorer.next_move(goal)` first attempts the requested goal. If A* cannot reach it while uncertain map cells remain, it moves toward the nearest reachable frontier. If the map is already confirmed and the goal is unreachable, it returns `None`.

## RGB pedestrian detection

Package-local commands below run from `ros2_ws/src/camera`.

The camera component uses the pretrained Ultralytics YOLO26 nano detection model (`yolo26n.pt`) and keeps only the COCO `person` class.

Install its dependency:

```bash
pip install -r requirements.txt
```

Basic use:

```python
from models.human_detection import HumanDetector

detector = HumanDetector()
detections = detector.detect(image)

lidar_query = detections[0].to_lidar_query(
    image_width=640,
    horizontal_fov_radians=1.047,
    timestamp_seconds=webots_time,
)
```

`bearing_radians` is zero straight ahead, positive to the left, and negative to the right. The LiDAR component should match a scan near `timestamp_seconds` and obtain the range at that bearing.

The model weights download automatically on first use. Webots camera input, LiDAR matching, and conversion to map coordinates are not connected yet.

In the Webots robot-camera probe with the Robert character, YOLO26n detected a
person at 1.5, 2, 3.5, and 5 m from the robot origin. It did not detect the
person at 0.8, 1, or 1.25 m, where the low-mounted camera saw mostly legs.
Treat 1.5 m as the observed minimum in this fixed, unobstructed test, not a
guaranteed operating range. The images and boxes are saved under
`webots/results/person_yolo/` when the probe runs.
