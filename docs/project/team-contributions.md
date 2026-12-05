# Team contributions

This file records the features implemented by each group member. It can be used as a reference when preparing the final presentation, report, or viva.  While some team members sections may be larger or smaller, remember that not all features are worth an equal amount of implemntation time.  All team members have contributed equally.

## Peifeng Xu:

### 1. Sensor logging and localisation

- Added a Webots sensor recording workflow that logs simulation timestamps, left and right wheel encoder readings and LiDAR ranges together. Recorded the sensor geometry with each capture so the measurements could be replayed for offline localisation and mapping experiments.
- Implemented an experimental differential-drive odometry baseline that estimates position and heading from wheel encoder increments. Published the latest pose in the warehouse coordinate frame at 10 Hz of simulation time, using the configured parking pose to initialise the estimate.
- Evaluated encoder-only localisation on a scripted P03-to-D01 delivery by pairing estimates with Webots supervisor ground truth. Across 3,995 matched samples, position RMSE was 4.92 m and heading RMSE was 14.01 degrees. This gave the team a measured baseline for the drift that accumulated along the delivery route.

### 2. Live mapping and corridor validation

- Built a LiDAR occupancy-grid mapper that combines range scans with encoder poses. It traces each valid beam from the sensor, marks observed free space along the beam and records occupancy evidence at hit cells. Unobserved parts of the warehouse remain unknown in the exported grid.
- Developed a live version of the mapper for the final warehouse. It uses wheel odometry to predict the next pose, then searches nearby positions and headings to align the new LiDAR scan with the accumulated grid. It integrates scans as the robot moves and exports the occupancy grid, estimated pose and trajectory in the warehouse coordinate frame.
- Evaluated the live mapper on the observed P03-to-D01 corridor. The estimated position had an RMSE of 0.201 m across 630 integrated scans. Used a four-connected search to check whether the surveyed free space contained a route between the two station approaches, with a 0.825 m planning clearance radius and a cell-corner margin. Saved the [surveyed map and route plot](../../webots/docs/validation/P03-D01/map.png) and the [validation metrics](../../webots/docs/validation/P03-D01/validation.json).

### 3. Frontier detection

- Implemented frontier detection to identify free cells next to unknown space as candidate exploration targets. The detector returns grid coordinates for use by the navigation stack. Added synthetic grid tests for map boundaries, four-neighbour connectivity, duplicate prevention and invalid inputs.

### 4. Docking and Webots testing

- Validated camera-guided final alignment with paired station markers at pickup point P03 and drop-off point D01. Tested both stations from three initial lateral offsets and recorded the final parking error. Across the six docking attempts, the maximum position error was 2.36 cm. See the [docking trial results](../../webots/docs/validation/P03-D01/validation.csv).
- Ran 20 trials each in the team's `demo_spill`, `compact_evaluation`, `demo_gate` and `demo_traffic` scenarios using the existing observer. Counted completed deliveries and full test passes separately. Across the 80 trials, 71 passed the observer checks and 169 of 184 planned deliveries were completed.
- Verified the gate-closure detour in all 20 `demo_gate` trials. Reproduced a pallet contact in `compact_evaluation` using the same seed and recorded the event timing. In `demo_traffic`, used the observer logs to document forklift-related contacts, docking alignment timeouts and a spill-recovery timeout.

## Sirui Meng:

### 1. ROS 2 bridge and Nav2 navigation stack

- Built the Webots-to-ROS 2 bridge (`robot_bringup`): differential-drive control with a calibrated wheel track (the castors scrub in turns, so the effective track is 1.115 × the physical 0.82 m, measured against ground truth), a LiDAR scan fix for SLAM Toolbox, and lift and warehouse-status topics.
- Built the SLAM Toolbox + Nav2 stack (`g18_nav2`): a collision monitor that slows the robot 1.2 m before an obstacle and stops it in a speed-dependent zone, and a keep-out mask that makes reported spills impassable.
- Added a cargo-aware Nav2 footprint: `cargo_manager` resizes the costmap footprint to the pallet on board and sets a speed limit per load, so a wide pallet is routed through the 2.65 m BULK door instead of the 1.65 m SHORT door.

### 2. A* planning for oversized pallets

- Ran Yi's A* inside Nav2 as a planner server (`planner:=astar`) without changing Yi's code, and made its clearance checks fit large pallets.
- Added half a grid cell to every clearance check, because distances between 0.2 m cell centres can overstate a gap by 0.1 m: 0 of 105 plans then sent the wide pallet to the 1.95 m CART door.
- Allowed for heading error at doorways (an 8° error swings a 1.8 m pallet's corners out by 0.13 m), and kept shortcut corners to cells where a long pallet has room to turn. A long pallet then reached the far side of the warehouse in 3 of 3 trials (previously 0 of 3).

### 3. Recovery for a wedged robot or pallet

- Wrote `escape`, a Nav2 recovery that replaces Spin and BackUp. It simulates about 30 short motions on both costmaps with the current footprint and drives the one that frees the robot without touching anything new; it reverses at most 0.3 m and treats unmapped space behind the robot as blocked. With the pallet wedged against a wall, recoveries fell from 4 to 1 and the time from 79 s to 35 s. 6 unit tests.

### 4. Perception integration and SLAM accuracy

- Compared Yaqeen's and Peifeng's odometry and LiDAR pipelines on the same 84 m drive against ground truth. Switching the live mapper to Yaqeen's calibrated odometry cut the odometry-only error from 9.6 m to 0.15 m.
- Found that the SLAM map was rotated by about 1.7° (a constant heading error, with position error growing with distance) and traced it to a setting that over-trusted the 180° LiDAR. Restoring the defaults cut the position error near x = 18 m from 1.38 m to 0.17 m.

### 5. Pedestrian prediction and avoidance (Nav2)

- Added a `people_tracker` node: person-sized, foreground LiDAR clusters within 8 m, a constant-velocity Kalman tracker per person, and a 3 s prediction with growing uncertainty. Only people who have walked are marked, so rack legs and pallet corners are ignored.
- Draws the prediction into both costmaps as a second keep-out mask: where a person will be within 0.5 s is lethal and the cost fades out to 3 s, so the planner routes around a person's walk. Turn it off with `people:=false`.
- Tuned it against Webots ground truth on recorded scans: false moving-person reports fell from 85 % to 3 % on a route not used for tuning. With the feature on vs off over 3 seeds, the robot reached 7/12 vs 4/12 goals and the worst clearance to a worker was 0.50 m vs 0.27 m; too few runs to claim a safety gain. See [pedestrian avoidance trials](../evaluation/validation-results.md#nav2-pedestrian-prediction-trials). 21 unit tests.

### 6. Integration and demonstration testing

- Merged the team's SLAM, frontier, LiDAR, odometry, A* and adaptive-traffic branches into one runnable stack, and wrote an integration test that runs frontier detection, A*, Nav2 and LiDAR together (5 of 5 exploration rounds succeeded; mapped area grew from 6 to 197 m²).
- Fixed a Nav2 bring-up failure after the latest main merge: a namespace from Nav2's RViz launch leaked into the navigation launch, so the controller loaded the wrong plugin.
- Ran 18 scored trials of `demo_clearance` and `demo_spill` with Thomas's observer: spill recovery passed 5 of 5, and all 30 clearance pallets were delivered with zero contacts. Traced standard-sized pallets avoiding the 2.16 m opening to about 0.10 m of real slack, less than one 0.16 m map cell (0.960 m measured vs 0.984 m required on one final map).

## Thomas Morris:
- Built a 48 m by 36 m version of Meridian for shorter integrated demonstrations. It uses the production robot and dispatch controller with three pickup lanes, three receiving docks, pedestrians, two stock forklifts, spills and timed shutters.
- Designed five dedicated Webots worlds to isolate cargo clearance, dynamic traffic avoidance, cargo-dependent handling, rerouting after gate closure and loaded spill recovery. Staged all five pallet profiles in a fixed order for the clearance, traffic and handling experiments. In the gate experiment, the second pickup closes the shortcut so both deliveries can be compared using the same load, pickup and destination.
- Built a trial runner and observer to record which opening the robot crossed, which order reached the dock, robot and pallet contacts, and speed, turning and acceleration by order. Wrote the [demonstration guide](../guides/worlds-and-demonstrations.md) with the feature-to-world table, launch commands and pass conditions. Retained a separate control layout to test safe stopping when both routes are closed.
- Used the warehouse event log to identify a wet-wheel stop that could leave the robot waiting indefinitely. Updated assisted recovery to restore the robot and its carried pallet to a matching dry checkpoint. Added temporary avoidance of blocked approaches, dispatch priority for unmapped destinations after overdue orders, and a live preview of the robot’s onboard map.
- Checked the generated worlds and clearance openings against the planner. Short Webots runs confirmed that all five staged pallets appeared ready, the robot selected the first order, and the mini warehouse started dispatching and exploring. Full delivery sequences in the dedicated worlds still need end-to-end evaluation.
- Tested the 18 kg wide pallet on the P01 to D06 route. Moved the cross-dock stand clear of the reserve doorway and added side-facing distance sensors after the contact log identified a pallet corner brushing a chair during a turn. Added camera markers for the return to parking. The completed delivery and return covered 156.45 m with zero recorded robot or pallet contacts.
- Connected the final warehouse to the ROS 2 delivery launch and tested the physical P03 to D01 delivery and return using SLAM Toolbox and Nav2. Added trial measurements for robot and pallet contacts, travel distance, encoder acceleration and localisation error against the simulator trace.
- Integrated the team controllers into the final warehouse with a clickable autonomous start, physical pickup and delivery confirmation, and a return to the parking bay. Added a seeded trial that places a spill on the loaded route and checks recovery, delivery and return.
- Started the project's move to Webots and set up the directory structure for worlds, reusable models, textures and Python controllers. This gave the team a common simulator setup for testing individual components and integrating them later.
- Modelled and textured the first 12 m by 10 m test warehouse. Added normal and wide pallets, pickup and drop-off stands, and narrow and wide passages so the team could check basic driving, lifting, pallet clearance and collisions in a small, repeatable layout.
- Built the robot model with independently driven wheels, physical collision shapes, wheel encoders, a front LiDAR mount and a central telescopic lift. Wrote the Python keyboard controller for driving, turning and raising or lowering the platform. The controller requires the wheels to stop before the lift moves and holds the platform at its current height when the lift key is released.
- Built and textured a 24 m by 18 m integration warehouse for testing team features together. Added storage racks, a dead-end bay, narrow and wide routes, a selectable pallet outfeed and three drop-off stands. Defined five load profiles with different dimensions, masses or handling requirements for clearance and motion-control trials.
- Modelled the moving people, forklift, gates and spills and wrote the controller that runs those scenarios. It lets testers pause traffic, close either gate, introduce a timed blockage and control whether a spill is present or reported. The robot's radio interface sends reported spill locations to the navigation controller so the team can test treating them as forbidden areas.
- Created the final 96 m by 64 m warehouse with separate picking, packing and stock areas, open loading floors and walled corridors. The robot can take a narrow shortcut when empty or use the wider perimeter roads when carrying a large pallet.
- Added three roller pickup lanes to the storage wall. Each lane supplies a random pallet from five size, weight and handling profiles and assigns it to one of six drop off locations.
- Added matching lights to the pickup and drop off locations, a display showing which parcel the robot is carrying, and pickup and delivery messages. Delivered pallets fade from the receiving stand.
- Added seven people who walk within their work areas, give forklifts priority and return to a standing pose when they stop. Two forklifts move their own pallets between shelves and sampled floor locations, then return to collect them. Their routes are reserved to avoid conflicting trips.
- Added timed gates and gates that open for approaching traffic. Spills can appear and be reported randomly or reported manually, and reported spills can be cleaned up while keeping between two and five spills active.
- Tested a complete pickup and delivery in Webots, checked all five pallets on all six drop off stands, and checked that a loaded route remains available with all gates closed and all possible spills blocked.
- Added slippery tyre contact for active spills and tested wheel encoder distance against actual robot travel on dry and wet floor.
- Added recessed exterior walls, three marked entrance widths for cargo clearance trials, pallet stacks in the north stores, and wall-side workstations with chairs.

## Yaqeen Bharoochi:

### 1. LiDAR, odometry and sensor integration

- Implemented the robot's LiDAR sensor interface to acquire 360 distance readings across a 180-degree field of view. Converted polar distance readings into Cartesian coordinates and filtered invalid readings for use in mapping and localisation.
- Added Matplotlib visualisation of LiDAR readings, allowing the team to inspect detected obstacles and verify sensor orientation and distance measurements.
- Implemented differential-drive wheel odometry using the robot's left and right wheel encoders to estimate its position, heading, linear velocity and angular velocity without accessing ground-truth information.
- Calibrated wheel odometry parameters through controlled movement and rotation trials to improve estimated position and heading accuracy.
- Added odometry trajectory visualisation showing the robot's starting position, estimated current position, heading and travelled path.
- Developed a unified sensor interface combining timestamped LiDAR readings, Cartesian coordinates, odometry estimates and velocity measurements into a consistent sensor frame for integration with the team's SLAM and localisation components.
- Extended the keyboard controller with additional controls for inspecting LiDAR readings, wheel odometry, sensor frames, trajectory visualisations and cargo motion diagnostics during simulation.

### 2. Cargo-aware motion control

- Implemented a cargo-aware motion controller with separate movement profiles for empty, standard, wide and fragile loads. Each profile defines maximum linear speed, acceleration, deceleration, turning speed and angular acceleration.
- Added gradual acceleration and deceleration to reduce sudden changes in movement, with stricter motion limits for larger or more sensitive cargo.
- Integrated cargo-dependent motion restrictions into the existing Webots robot controller while preserving the original driving and lifting functionality.
- Added manual cargo profile selection for testing movement restrictions independently of the warehouse dispatch system.
- Implemented motion interlocks that prevent cargo profiles from changing while the robot is moving, block driving during lift operation and allow immediate stopping when required.
- Developed automatic cargo profile switching using warehouse dispatch messages to identify the current load and apply appropriate motion restrictions during pickup, transportation and delivery.
- Extended automatic cargo handling to support all five warehouse pallet types, using conservative movement profiles for long and heavy pallets.
- Added safeguards that prevent movement when cargo information is missing, invalid, outdated or ambiguous, and restore the empty motion profile after delivery confirmation.

### 3. Adaptive traffic-aware navigation

- Extended the team's existing A* navigation system with an online traffic learning mechanism that estimates expected pedestrian-related waiting times from previous journeys.
- Divided the warehouse into one-square-metre traffic regions and implemented rolling observation histories that record pedestrian-related delays, stopping frequency and unobstructed visits.
- Combined camera-based person detections, LiDAR measurements and wheel odometry to identify pedestrian-related waiting and distinguish it from ordinary stationary behaviour.
- Integrated learned waiting-time estimates into route costs, allowing the robot to consider both travel distance and expected traffic delays while accounting for cargo-dependent movement speeds.
- Added periodic route revisiting to allow the robot to reassess previously avoided areas and update its traffic knowledge when conditions change.
- Implemented temporary avoidance of pedestrian-blocked approaches to reduce repeated attempts to navigate through obstructed areas.
- Extended frontier exploration with persistent recovery mechanisms that retain knowledge of unsuccessful approaches and encourage the exploration of alternative routes.
- Added handling for interrupted traffic observations to retain confirmed waiting-time information when a journey is interrupted by replanning.
- Added diagnostic logging of traffic encounters, completed and interrupted observations, predicted delays, route selections and comparisons between adaptive and non-adaptive planning decisions.

### 4. Dynamic obstacle mapping

- Extended the occupancy mapping system with a separate temporary obstacle layer for camera-associated pedestrian detections.
- Prevented associated pedestrian LiDAR measurements from directly accumulating permanent static obstacle evidence or influencing static scan alignment.
- Implemented time-based expiration and sensor-confirmed clearance of temporary obstacles while preserving existing static obstacle evidence.
- Integrated dynamic obstacle information into route planning so temporarily obstructed regions remain unavailable until sufficient clearance evidence is obtained.
- Added mapping diagnostics to record dynamic obstacle detections, cleared cells, active obstacles and overlapping static occupancy evidence.

### 5. Demonstration environments

- Developed a dedicated maze environment containing multiple dead ends to demonstrate autonomous exploration, mapping and route discovery.
- Developed a dedicated adaptive traffic demonstration warehouse containing pedestrian traffic, alternative routes and repeated pallet delivery orders.
- Configured repeatable pallet delivery scenarios to evaluate adaptive traffic learning and navigation behaviour under dynamic warehouse conditions.

### 6. Automated testing

- Developed automated tests covering wheel odometry, sensor data processing, motion restrictions, cargo profile switching, movement interlocks and warehouse message handling.
- Extended regression testing to cover adaptive traffic learning, interrupted observations, route selection, route revisiting, frontier recovery and dynamic obstacle mapping.
## Yi Gu:

### 1. Person detection with YOLO

- Added a camera component that loads a pretrained YOLO26n model and returns bounding boxes and confidence scores for the COCO `person` class. It exposes a bearing and timestamp so a matching LiDAR range can be associated with a camera detection.
- Built a navigation mock in which camera person detections are supplied only for visible people at 1.5–4 m. Closer LiDAR detections remain unlabeled obstacles and receive a conservative clearance radius; the planner does not assume that LiDAR alone identifies a person.
- Trained a temporal CNN on 6,000 synthetic eight-step camera/LiDAR windows to estimate human-related risk from recent observations. Detection events can update per-cell human risk and the human encounter report.

### 2. Path planning, exploration, and event records

- Implemented four-connected A* planning over occupancy grids, excluding unknown and blocked cells. The runtime uses one fixed set of distance, obstacle, uncertainty, human, robot, turn, door, and repeat-visit weights. A* itself is an algorithm, not a pretrained model.
- Generated a reproducible archive of 5,000 synthetic start/goal tasks on one factory map using AI-assisted data-generation code. An offline search evaluated 16 candidate weight sets on 300 tasks and saved a candidate profile. That candidate is **not enabled** in the runtime because it did not preserve the existing demo behaviour; the fixed default weights remain in use. One map and 300 evaluated tasks do not establish generalisation.
- Added unknown-map initialisation, confidence updates from visible range observations, frontier exploration, conservative obstacle inflation, short-staircase path smoothing, route checks after new obstacles, and safe waiting or replanning when a previously reachable route is blocked.
- Added a SQLite event store for detections, visited segments, blocked paths, reroutes, backtracks, and robot encounters. Events update map attributes once per consumer. A separate export extracts cells with repeated human encounters and elevated human probability.

### 3. Door detection and safe passage

- Trained a door-belief CNN using 6,000 synthetic spatial and temporal samples. Its probability is stored in the map attributes and can contribute to route costs.
- Added 0.5 s sampling of fresh visible occupancy. In the short live demo the CNN alone stays below its confirmation threshold, so a separate rule confirms a door only after at least six samples, both blocked and free observations, and supporting wall-opening geometry. A confirmed closed door remains blocked; an observed open passage may be used when clearance is sufficient.
- Added a fallback that inspects plausible blocked passages from a reachable side and stops safely if no route becomes available. A door that has never been observed opening may remain indistinguishable from a wall.

### Demonstration and verification

- Added a mock sensor/pose/motor navigation demo based on a rasterised crop of the Webots final-warehouse layout. The planner begins with an unknown map; scene geometry is used only by the sensor mock, not supplied as a navigation map.
- Added a larger 82 x 40 mock warehouse mission: explore until at least 90% of cells are observed, then complete four delivery targets without resetting the map. The recorded route crosses openings in three partition walls, including two additional middle doors, while avoiding observed people and closed doors.
- The navigation test suite has 56 passing tests. These tests cover the earlier mock routes and geometry. The later Webots trials and their scope are recorded below.

### 4. Webots station discovery and operator-controlled transport

- Added a mapping mode that explores with LiDAR and odometry, identifies station marker pairs with Webots Recognition, and records pickup and drop-off poses in the live surveyed map. The operator mode plans with these observed station coordinates and supports targeted exploration or station searches.
- Added a transport mode with an interactive terminal and map actions. Operators can select known stations, confirm a ready pallet, send a delivery, mark a doorway for a bounded wait, or cancel the current task. The original automatic dispatch remains available under B.
- Integrated the live map viewer, which displays observed stations and reported spill keep-outs. The survey export also records the starting parking pose. The viewer refreshes the current map and can copy commands for exploring areas, finding stations, dispatching transport and marking doors.
- Moved the docking camera below the pallet deck and added two sets of markers. The upper pair supports approach and coarse localisation. The lower pair supports final alignment. Kept the separate RGB camera and YOLO detector for people.
- Reproduced and fixed intermittent pickup alignment, support rails falsely treated as obstructions, and parking that could finish with the wrong heading or oscillate near the bay. Also corrected the clearance demonstration openings, adjusted forklift yielding in the traffic world, and extended the spill demonstration to issue two pallets in succession.
- Ran the automatic B-mode regression in nine delivery worlds with two independent runs and two completed deliveries per run. The accepted runs recorded 36 deliveries, 36 returns to parking and zero robot or pallet contacts. Separately verified M-to-T in `compact_evaluation` and `demo_spill`, including two consecutive operator-dispatched deliveries in a single `demo_spill` session. See the [operator guide](../guides/running-the-robot.md) and [implementation and validation notes](../evaluation/validation-results.md).

### Reproduce the navigation demonstrations

Run from `ros2_ws/src/navigation`:

```bash
python -m unittest discover -s tests -p 'test_*.py'
python -m tests.live_perception_demo --webots-layout --export-path .runtime/webots_layout_path.json --save-gif .runtime/webots_layout_navigation.gif
python -m tests.live_perception_demo --complex-mission --export-path .runtime/complex_mission_path.json --save-gif .runtime/complex_mission.gif
```
