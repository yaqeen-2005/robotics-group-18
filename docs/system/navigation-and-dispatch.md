# Navigation and dispatch

## First delivery

During dispatch, a ready order that has waited through three completed deliveries
takes precedence. Otherwise the robot prioritises a destination whose dock
approach is still unmapped, then compares estimated pickup and delivery time
within that group. This is intended to accelerate learning of the warehouse.
Once the available destinations have mapped approaches, ETA decides again.

The north-up onboard map below the order display refreshes every two simulation
seconds during autonomy. Blank space is unknown, dots are observed free space,
hashes mark observed obstacles and `@` marks the estimated robot position.
Nearby cells are combined as the map grows. The display uses the robot's
observations and estimate. The hall viewpoint is the operator's camera. The
robot's under-deck docking camera reads station markers and its forward camera
supplies person detection.

After a blocked approach the planner briefly avoids that section, tries an
observed detour and, when exploration is needed, samples nearby competitive
frontiers with a bias towards the previous direction of travel. A stationary
autonomous robot with a wet wheel can also request spill recovery after three
simulation seconds. Recovery waits for a stopped drive and a clear matching dry
checkpoint, and restores the recorded poses of the robot and its carried pallet.

## Live mission

The [delivery state machine](../../webots/controllers/pallet_robot/delivery.py) selects an order, travels empty to pickup, aligns to the stand, lifts, delivers, confirms receipt and returns to parking. It changes the envelope and motion profile before loaded travel. In a spill the facility restores the robot and pallet together to a dry checkpoint. Reported spill rectangles enter the planning mask.

By default the delay learner runs in `demo_adaptive_traffic`. Set `G18_ADAPTIVE_TRAFFIC=0` or `1` before starting a simulation for controlled comparisons. The static clearance demo enforces its geometry-only planning objective. The native [traffic module](../../webots/controllers/pallet_robot/live_traffic.py) measures pedestrian-supported waits on 1 m tiles. Interrupted waits supply lower bounds. New visits revise the estimate of delay used for route selection. Nav2’s short-horizon pedestrian tracker is described in the [ROS guide](ros2-and-nav2.md).

## Navigation experiments

Run these prototype commands from `ros2_ws/src/navigation`.

The live perception demo starts with an entirely unknown occupancy grid. A
mock range sensor reveals only line-of-sight cells and assigns distance-based
Gaussian confidence. Mock camera detections are available from 1.5 to 4 m;
LiDAR still reports nearby occupancy. A temporal CNN reads the last eight
camera/LiDAR observations and raises the human-risk map attribute. The robot
replans on the map it has observed so far. The green line shows its travelled
route. The current scenario crosses two door passages across two walls. Every
0.5 s, the door layer samples only fresh visible occupancy. The short live run
does not lift the trained CNN above its door threshold, so a separate
confirmation rule requires at least six samples, both blocked and free states,
and supporting wall geometry. A confirmed closed door remains blocked until
the current range observation sees it open. Walls use one cell of clearance;
visible moving obstacles use a clearance derived from the Webots robot's
rectangle half-diagonal, person radius and a 0.10 m margin, including
when the camera is too close to classify them. If all reachable frontiers are
exhausted, the explorer visits plausible blocked passages from the reachable
side for six more samples and then stops if no safe route opens.

```bash
python -m tests.live_perception_demo
python -m tests.live_perception_demo --save-gif .runtime/live_perception.gif
python -m tests.live_perception_demo --webots-layout --save-gif .runtime/webots_layout_navigation.gif
python -m tests.live_perception_demo --webots-layout --export-path .runtime/webots_layout_path.json --save-gif .runtime/webots_layout_navigation.gif
python -m tests.live_perception_demo --complex-mission --export-path .runtime/complex_mission_path.json --save-gif .runtime/complex_mission.gif
python -m tests.live_perception_demo --map tests/maps/demo_map.txt --cell-metres 0.5
```

`--map` accepts any `MAP v1` file containing `S` and `G`. It creates a fresh
unknown navigation map and mocks range observations from that file. For moving
people and doors on a new map, pass a scenario with `people(tick)` and
`closed(tick)` to `run_live()`; a plain static map file has neither.

The `--webots-layout` scenario rasterises a crop of `webots/controllers/final_warehouse/layout.py`,
which is also used to build the final Webots world. This geometry exists only
inside the sensor simulator; `run_live()` gives the planner an initially
unknown grid and updates it from line-of-sight observations. The mock supplies
robot position and executes each accepted grid move exactly, as allowed for
the navigation-only evaluation. It assumes camera detections in the stated
range and does not run YOLO on Webots camera images. In the animation, actual
people are gray, camera detections red, near LiDAR-only obstacles dark, open
confirmed doors amber, closed confirmed doors purple, and the travelled route
green. Each complete run writes `.runtime/<scenario>_hotspots.json` from
recorded human events. `common.map_initialization.initialize_unknown_map()`
is the reusable one-call map initializer. The Webots layout trial reaches its
goal after 115 updates in the current deterministic scenario; this is a
navigation target, not a verified pallet pickup/drop-off. The test also checks
the travelled segments against the Webots layout's continuous fixture
intersection function with a 0.75 m robot margin, and checks separation from
the mock workers. It does not validate wheel dynamics or YOLO on rendered
Webots frames.

`--export-path` writes every executed position, stage, requested target,
planning mode, and known-cell count. A previous Webots layout trace switched
between goal travel and frontier exploration while a temporary obstacle
blocked the goal, creating repeated A-B-A-B moves. The explorer now holds
position for up to 30 sensor updates (15 s at the demo's 0.5 s interval)
after a recently reachable goal becomes blocked, then resumes exploration if
it remains blocked. This fixed timer does not grow with repeated visits or
depend on distance to the goal. The explorer also keeps the current goal
route while its next seven cells remain clear, preventing small changes in
faraway obstacle costs from flipping the next step. Every update still
computes a new A* candidate, and a blocked nearby route is replanned. The new
trace has no repeated A-B-A-B sequence.

`--complex-mission` first explores an unknown 82 x 40 warehouse until at least
90% of the cells have been observed (207 updates in this run), then visits four
delivery points without resetting the learned map. It has eight door openings
across three partition walls, including two extra middle doors that the robot
actually crosses. The mock door schedules change only after many 0.5 s
updates. It shows observed open and closed door states and finishes after 382
updates in the deterministic mock run. Green
is the actual travelled route; numbered stars are the delivery targets.

The training archives under `ml/training_data/` are compressed. Door belief
uses 6,000 synthetic patches. Human risk uses 6,000 synthetic eight-tick
windows, split into 4,800 training and 1,200 validation windows. The A* archive
contains 5,000 tasks from one factory map. The latest default-weight search
evaluated 16 candidates on 300 of those tasks. Its candidate is saved in
`ml/weights/default.json`; the established demo keeps the fixed planner
defaults until a multi-map validation supports replacing them. Synthetic
validation accuracy does not establish performance on real camera data.

Run the default map with a plot from `ros2_ws/src/navigation`:

```bash
python -m astar.run
```

The source is organised into:

- `astar`: path planning on an existing map
- `exploration`: future exploration of an unknown map
- `common`: shared map, cell-attribute, and event data for navigation and ML

Run the deterministic dynamic demonstration from `ros2_ws/src/navigation`:

```bash
python -m tests.dynamic_navigation_demo --show --tasks 3 --seed 18
```

The Matplotlib window shows a 24 x 16 warehouse with black walls and racks, randomized pickup A and delivery B locations, a blue robot, three red people, and the current route. The planner considers only the nearest person on the remaining route and ignores that person while farther than the default six-cell attention distance. The gold-outlined person is the nearest one on the route; a dark-red person is close enough to affect planning. Change the future trainable threshold with `--attention-distance 4`. During a human wait the robot becomes a larger orange square and the window displays `WAITING FOR PERSON`. Save the same animation with `--save-gif .runtime/dynamic_navigation.gif`.

The scenario assumes SLAM supplies a correct pose. A person moves onto the initial route, the robot waits while the linear score is below its threshold, then reroutes through the second passage and reaches the goal. The script uses the real `EventStore`, attribute updater, `PathManager`, and A* components; it does not simulate sensors or wheel motion.

Print the path without a plot:

```bash
python -m astar.run --no-visual
```

Pass a different map to the planner:

```bash
python -m astar.run my_map.txt
```

Load the matching attributes and an editable trained profile during local testing:

```bash
python -m astar.run tests/maps/demo_map.txt --attributes tests/maps/demo_attributes.txt --weights ml/weights/human_safe.json --no-visual
```

The map header is `MAP v1 <width> <height>`. All map cells are flattened onto the next line in row-major order. Map symbols are `S` (start), `G` (goal), `.` (free), `#` (obstacle), and `?` (unknown/blocked).

The separate attribute file accepts legacy `ATTRIBUTES v2 <width> <height> 4` and new `ATTRIBUTES v3 <width> <height> 10`. The original four fields keep their order. The six appended fields are observation count, block count, block rate, switch count, last state (-1 unknown, 0 free, 1 blocked), and door belief. Old four-field maps supply temporal defaults on demand. Counts are non-negative integers; probabilities are in [0, 1].

`TemporalTraversabilityLayer.update(timestamp, observations)` consumes only currently valid sensor observations (`{(x, y): True/False}`), at most once per configured interval (0.5 seconds by default). It never interprets a cached SLAM map as a new observation. `DoorPredictor` loads the trained CNN from `ml/weights/door_belief.pt`; `layer.predict(predictor, cells)` writes its probabilities to the feature map. PyTorch and NumPy are needed for this optional prediction module. Reproduce the 96×96 synthetic scenes (0.1 m per cell), 11×11 patches, compressed data archive and trained model with `python -m ml.door_belief --samples 6000 --epochs 12`; train the irregular-map door routing profile with `python -m ml.train_special_navigation`. The held-out synthetic classification accuracy is 99.9%, which does not establish real-world detection accuracy. The set includes horizontal, vertical, and several slanted multi-cell obstacles with irregular shelf edges.

Show the combined person and door demonstration with `python -m tests.door_human_demo`, or export it with `python -m tests.door_human_demo --save-gif door_human_demo.gif`. All four transport legs use the same `LiveNavigator`: the demo supplies the map, destinations, moving people, and door states; `PathManager` chooses routes with its default weights. Grid steps trigger a fresh planning call, while an active smoothed segment checks every intermediate position against the current inflated map and observed people before planning resumes at its grid rejoin point. The gray dashed line comes from `PathManager.raw_path()` and shows the unsmoothed A* route; the green line contains only positions the simulated robot has actually reached. The blue circle is its sensor range. People move between cells; those outside range are gray, those inside range but behind walls or closed doors are hidden, and only directly observed people are red. The occupancy display is grayed out outside line of sight, including behind walls. The outbound trip waits for a person and reroutes through lower doors. Runtime smoothing only replaces short, clear grid staircases with a straight segment. The door counter records four actual gate crossings.

Inspect the first transport leg without opening the animation window:

```bash
python -m tests.door_human_demo --debug-paths
```

This writes `.runtime/door_human_paths.json`. Each tick records the A* grid path, smoothed waypoints, raw turns, right-angle turns still present after smoothing, observed people, door states, and the robot positions before and after the actual move. For each retained turn, the report says whether an eligible collision-free 30°/60° shortcut starts there and whether a full-length 45° cut is clear. Use `--debug-trip 0` for all four legs or `--debug-paths output.json` to choose a file. Add `--show` to display the animation as well. The navigation executor retains a validated shortcut across grid updates, so the two safe 60° transitions in the first leg are executed instead of being lost when the next A* path begins at a turn.

The A* cost combines distance, the original risk attributes, and, when present, door belief multiplied by observed block rate. A repeated cell can also incur a separate cost. Default weights are defined at the top of `astar/a_star.py`; optional profiles can override them. The synthetic door experiment is in `ml/weights/special_navigation.json`.

Display the map and all four attribute layers:

```bash
python tests/show_map.py tests/maps/demo_map.txt tests/maps/demo_attributes.txt
```

The planner interface is `astar.a_star.plan_path(grid, start, goal)`. Coordinates use `(x, y)` and map cells use `grid[y][x]`.

### Clearance and route state

Create an inflated test map with a clearance radius measured in grid cells:

```bash
python -m common.inflate_map tests/maps/demo_map.txt tests/maps/demo_attributes.txt --cells 2 --output-map inflated_map.txt --output-attributes inflated_attributes.txt
```

The inflation component is separate from A*. Do not apply it again when the input is already an inflated Nav2 costmap. Expanded cells copy the nearest obstacle's attributes to keep the files aligned, although blocked-cell attributes do not affect A*.

For a fresh, uninflated occupancy grid, include currently observed person cells in the same pass as walls: `inflate_map(grid, inflation_cells=1, dynamic_obstacles=person_cells, protected_points={robot_position})`. A radius of one cell is the default example safety margin; choose the actual radius from map resolution and robot clearance. Pass the resulting grid to `PathManager.plan()` along with `human_cells=person_cells`. Do not inflate an already inflated static map again. The output is temporary for that sensor update; the stored static map is unchanged.

A* keeps the arrival direction internally and adds the configurable `turn` weight when a route changes direction. `PathManager.plan()` now uses `smooth_short_zigzags(grid, path)`: at most eight consecutive monotone grid steps with no more than 0.75 cell deviation can become a straight segment, and the entire segment must be clear on the current inflated grid. The older `smooth_path` function remains for compatibility but is not used for runtime waypoints. `LiveNavigator` checks every pending segment on each new map, discards the shortcut and replans on a newly inflated obstacle, and checks the next step before moving. `raw_path()` exposes the unsmoothed route, and `WAIT` returns no executable waypoints. Wheel dynamics and real controller integration remain separate.

`common.path_manager.PathManager` calls A* on every update but retains the active route unless a non-human map change is explicitly reported. A human obstruction is handled separately by a configurable linear score using human distance, waiting time, and reroute count. It returns `WAIT` below the threshold, or tries a route that avoids the remaining old path above the threshold.

`common.special_obstacles.SpecialObstacles` registers the human and door-like rules. A door is considered only when its belief and proximity pass thresholds; its observed open rate determines whether waiting is reasonable. Both rules use the same rerouting branch. `PathManager.backtrack_counts` tracks actual returns to previously visited cells, while `repeat_counts` additionally penalises cells on abandoned routes; these are different measures. If the old route can be avoided, it is excluded; otherwise A* may reuse it with a penalty. The trained thresholds are only calibrated on synthetic examples. No controller loop or automatic live sensor ingestion is included here.

When a person and a door are detected together, each rule votes independently. Any `REROUTE` vote produces one route decision using the union of all active special-obstacle cells (including obstacles whose rule voted `WAIT`). If neither votes to reroute but one votes `WAIT`, the robot waits. The processed occupancy grid also blocks the inflated person footprint.

### Event history

`EventStore` records `CELL_VISITED`, `HUMAN_DETECTED`, `PATH_BLOCKED`, `REROUTE`, `BACKTRACK`, and `ROBOT_ENCOUNTERED` events in SQLite. Every event includes a `robot_id`, `run_id`, `map_id`, timestamp, and position. Optional fields are `task_id` and JSON `details`.

For the MVP, a visited route is stored as consecutive straight line segments. Record the completed segment whenever the robot turns or stops:

```python
from common.event_store import EventStore

events = EventStore()
events.record_visited_segment("robot-1", "run-1", "map-1", (1, 2), (5, 2))
```

The default development database is `tests/events.db`.

The sensor side may record a person without knowing the navigation decision:

```python
event_id = events.record_human_detection(
    "robot-1", "run-1", "map-1", (4, 7), distance=2.1
)
```

After `PathManager` returns, the future runtime loop can attach the decision without creating a duplicate detection:

```python
events.annotate_event(event_id, decision="WAIT", reroute_score=0.42)
```

Apply every new database event to the attribute map exactly once:

```python
from common.event_attributes import apply_new_events

result = apply_new_events(events, attributes, "map-1")
if result["human_detected"]:
    print("A new human event was received")
```

The caller saves the modified attribute map after the batch. No robot control loop is included in this component.

The same batch operation is available from the command line:

```bash
python -m common.event_attributes tests/events.db tests/maps/demo_map.txt tests/maps/demo_attributes.txt map-1 --output updated_attributes.txt
```

Its JSON output includes `human_detected`, which is true when the processed batch contains a new `HUMAN_DETECTED` event.

Produce a JSON report of cells where people are frequently detected and cause waiting or rerouting:

```bash
python -m common.human_activity_report tests/events.db --map-id map-1 --output human_activity.json
```
