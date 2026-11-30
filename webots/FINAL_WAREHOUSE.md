# Meridian 18 — final warehouse

Open [worlds/final_warehouse.wbt](worlds/final_warehouse.wbt) in Webots R2025a, press **Play** and click the 3D view. The robot starts in its marked **AMR / 01** parking bay beside the west storage wall. The native controller runs directly in Webots. The original component and integration worlds are independent.

![Meridian hall in Webots, with three live orders and illuminated destinations](docs/final_hall_overview.jpg)

## Run an autonomous delivery

The [demonstration and observer guide](DEMONSTRATIONS.md) lists the smaller worlds, staged workloads and measurements.

For controlled comparisons and catalogue coverage, see the [two-world evaluation guide](EVALUATION.md).

On Windows, run these commands from the repository root with the Python interpreter used by Webots. The controller finds the project environment in `.venv`.

```powershell
python -m venv --system-site-packages .venv
.\.venv\Scripts\python -m pip install -r ros2_ws/src/camera/requirements.txt scipy
```

Press **Play**, then click **Start autonomous mode** in the warehouse overlay or press **B** in the 3D view. Driving or lift keys take over manually. The highlighted order and destination show which job the robot is handling.

The robot starts with its parking pose and station coordinates. Its front and rear LiDAR cover the aisles. Two arrays of 25 short-range beams measure clearance from physical obstacles beside the axle during turns with an overhanging pallet. It builds the occupancy grid from wheel encoders and these range scans, explores towards unknown destinations and uses station markers for final alignment. Dispatch estimates travel time for both legs with the relevant cargo limits. A ready order takes priority after three other deliveries. The facility confirms physical pickup and receipt. If the wheels slip and the robot stalls in a spill, the facility reports it and restores the robot and pallet to a checked dry position. The controller restores its own estimate at the checkpoint time and plans around the report.

For a reproducible Webots trial, run `python webots/tools/smoke_autonomy.py --seed 18000 --spill`. The observer checks delivery, return to parking and spill recovery. Results go under `.runtime/mission-*/trial.json`. Use the same seed with `--mode fixed`, `--mode geometry` and `--mode full` for matched comparisons. The ROS 2 Jazzy entry point after building and sourcing the workspace is `ros2 launch g18_nav2 final_mission.launch.py`.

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
robot's elevated docking camera reads station markers and its forward camera
supplies person detection.

After a blocked approach the planner briefly avoids that section, tries an
observed detour and, when exploration is needed, samples nearby competitive
frontiers with a bias towards the previous direction of travel. A stationary
autonomous robot with a wet wheel can also request spill recovery after three
simulation seconds. Recovery waits for a stopped drive and a clear matching dry
checkpoint, and restores the recorded poses of the robot and its carried pallet.

### Camera-guided final approach (local prototype)

For the P03 to D01 trial, stop at the east approach, approximately 3.1 m
from the stand centre, with the aisle clear and the lift stationary. Press
**K** at P03 or **L** at D01 to acquire the station and enter the rails.
Use Space to cancel. A successful alignment stops the wheels and prints
`Dock aligned`; then use the normal lift controls. These keys select fixed
stations. Check the active order before using L. Seed 18000 supplies the
P03-to-D01 practice order.

The local world adds two labelled recognition markers behind each stand and
the robot includes a simulated elevated camera. The controller uses Webots
camera recognition positions to recover the station centre and entry axis.
A short centreline lookahead corrects lateral offset before the rails. The
controller rotates to acquire both markers and times out after 60 simulated
seconds. Operate from a clear approach with no crossing traffic.

From the repository root run
`py webots/tools/smoke_final.py --docking --approach-offset 0.15` (also
supports 0 and -0.15). The test driver supplies the approach and exit.
During each final entry the same camera controller used by the keyboard
commands supplies all driving commands. The supervisor measures centre and
heading errors at alignment and checks the warehouse pickup/delivery events.
Acceptance requires both stations within 0.05 m and 3 degrees.

1. Press **V** once to look directly at the three roller lanes. Watch a pallet emerge from behind the storage wall. An amber port light means it is feeding; green and **ready** mean the pallet is resting on the pickup rails. Each of the three lanes fills within roughly 15 simulation seconds if the mouths stay clear.
2. Read the board at the top left: `P03  #003  STANDARD  >  D01 Returns` is an example. The outline on the **pickup stand** and the light above the **destination dock** share a colour: **P01 teal, P02 amber, P03 violet**. The light over the roller opening separately tells you whether that lane is feeding or ready. Use **1**, **2** or **3** to inspect an order.
3. Approach from the east with the lift down, square to the rails. Drive between them until centred under the pallet. Release the drive controls, wait at least 0.4 s, then hold **U** until the load clears the rails. **PARCEL #… PICKED UP** appears in the centre, and the top left switches to **ON BOARD** with the parcel ID and destination. Release **U**, then reverse straight out before turning. Looking at another lane does not change which parcel is marked as carried.
4. Enter the assigned dock from its open end, centre the pallet over both rails, stop and hold **J** to lower it. Back out by about two metres. When it is level and settled on the correct stand, **PARCEL #… DELIVERED** appears in the centre for four seconds. The pallet stays visible for four seconds and fades over the next three while the dock is clear. Then the lane can issue another order. A wrong-dock delivery doesn't register, and two lanes cannot reserve the same dock.

![Three separate wall openings feeding the robot pickup stands in Webots](docs/final_hall_dispatch.jpg)

[Pickup confirmation in Webots](docs/final_hall_carrying.jpg) · [Delivery confirmation and dock sign](docs/final_hall_delivery.jpg)

| Control | Action |
| --- | --- |
| W / S, A / D, Space | Drive forward / reverse, turn, stop |
| U / J; R | Raise / lower while stationary; print lift height |
| 1 / 2 / 3 | Focus a pickup lane and its destination |
| V | Cycle overview → outfeed → follow robot → focused destination → overview |
| I, then H | Select the next active spill; toggle its report unless cleanup has already begun |

## Floor and traffic

The [operator floor plan](docs/final_warehouse_plan.png) shows the 96 × 64 m hall. West is the storage outfeed and returns yard. The centre contains south reserve stores, north picking rooms and a packing gallery; staggered doorways create turns and loops between the racks. The outer service roads connect the open loading yards; the two east receiving docks open onto the east road. In the north stock hall G05 closes the **whole** cross-aisle. To bypass it, leave the hall through a transfer opening and return through a different one.

Eight recesses break up the exterior wall line. Inside, the northern stores have nine additional groups of palletised cartons. The workstations face staff chairs and sit against walls rather than in circulation routes. Shelves, stock, chairs and walls are physical obstacles. The floor plan is for operators and evaluation only; the robot begins with its own sensors.

For a repeatable **cargo geometry trial**, start just south of **LIGHT / SHORT** at x = −4 m and request a point directly across the divider. Compare these three permanently open crossings with the same map and seed:

| Crossing | Clear opening | Centred loads admitted by the project's circular clearance rule |
| --- | --- | --- |
| LIGHT, x = −4 m | 1.65 m | Empty robot |
| CART, x = 3 m | 1.95 m | Empty, standard, heavy, fragile |
| BULK, x = 8.5 m | 2.65 m | All five profiles, including wide and long |

These are planner clearances including the 5 cm margin. A driver aligned perfectly straight can sometimes squeeze a physical rectangle through a gap the conservative planner rejects. The wider gate and perimeter routes provide alternatives. Width markings describe the geometry; the manual controller does not select routes.

| ID | Receiving dock | Approach from |
| --- | --- | --- |
| D01 | Returns | East |
| D02 | Quality | East |
| D03 | Pack north | East |
| D04 | Despatch east | West |
| D05 | Bulk freight | West |
| D06 | Cross-dock, at (6.5, -27.6) m inside the bay | East |

- **Pallets:** All three ports draw from the same five [integration-world profiles](config/integration_scenario.json): standard 10 kg, wide 18 kg, long 20 kg, heavy 40 kg and fragile 8 kg. During outfeed the supervisor moves the pallet at 0.72 m/s and pauses if its next position is occupied. At the end it becomes the original physical `TestLoad`, at the same position. The unmodified robot lifts and carries it by contact. Storage machinery behind the wall and removal after receipt are simulated handoffs.
- **People:** Seven workers choose random visible destinations inside their own work areas. They avoid obstacles, other people and robot freight. At a truck crossing they look ahead, yield and, if already in its lane, step aside when there is room. The truck stops if a person is still too close. Both yield near the robot. Workers settle into a neutral standing pose whenever they stop, including when traffic is paused.
- **Forklifts:** Each starts with a shelf delivery. On subsequent floor trips, the driver samples a continuous position on reachable floor, reserves the journey and return, lowers the pallet until its runners meet the floor, and backs away. After waiting 12–24 seconds it collects the same load and returns it. These trips can leave the stock sector. The drivers account for reported spills when selecting a floor trip, yield to the robot and workers, and reserve conflicting truck routes. Candidate drops exclude gates and service approaches. A drop also has to preserve access to every robot station with the other staged load, all shutters and all spill sites treated as blocked. Floor stock has collision geometry and is visible to LiDAR; it is separate from the robot's assigned orders.
- **Gates:** G01 and G04 are presence shutters in the main divider. G05 is the presence shutter in the north forklift sector. They open for approaching entities, including the robot, and reopen if someone enters during closure. G02 and G03 are timed shutters: after a minimum of 28 s open or 14 s closed, a six-second tick can change their state. Every shutter holds open for at least 28 s once fully open and requires a clear doorway before closing. Passage lights show green when fully open, amber in motion, and orange when closed. Both the west and east 6 m bypasses are permanently open. The 1.65 m central shortcut is for empty/narrow-clearance routing trials. A raised shutter exposes the route; a moving one is not yet clear.
- **Spills:** Every 12 simulation seconds there is a 50% chance to create a spill at a vacant site and a 21% chance to report each unreported spill. A tick has a 37% chance to start cleaning one **previously reported** spill, provided that at least two will remain. The puddle and amber markings fade for three seconds. The site stays reported and counts towards the five-spill cap until the fade ends; only then can the planner use that area again. The robot learns about forbidden rectangles via reports, not LiDAR. **I/H** enables manual reporting. Pausing random ticks prevents new changes; a cleanup already underway still finishes.

## Teammate interface and trials

**Testing wheel slip:** An active puddle changes tyre contact independently at each drive wheel, even when nobody has reported it. Raw encoders still measure actual axle rotation. Wheel odometry can therefore overestimate distance or misestimate heading during slip. Grip returns when a wheel exits or cleanup finishes; past odometry error is not reset. The severe low-grip setting is a simulation stress test, not a measured friction coefficient for this vehicle. Manual control can coast through a spill; autonomous navigation should treat reported spills as forbidden. Ground truth is used only for the comparison, never to generate encoder samples. The simulator acceptance test compares the same 0.8-second acceleration from rest on dry, wet and dry floor after the delivery.

Keep the `TRANSPORT_ROBOT` instance, `extensionSlot`, and wheel, lift and LiDAR device names when substituting the team controller. The facility supervisor never steers the production robot. Automatic task selection, SLAM, cargo-aware planning, blocking a reported spill and motion limits remain the team's robot-side features.

| Device on robot | Channel | Data |
| --- | --- | --- |
| `warehouse_events` (Receiver) | 18 | UTF-8 JSON `warehouse_status` about twice a second; also `command_result` replies |
| `warehouse_commands` (Emitter) | 19 | `{"op":"report","id":"spill_1","value":true,"request_id":"trial-1"}`; `traffic` and `random_spills` each accept a boolean `value` |

Status keeps `schema_version`, `type`, `frame:"warehouse"`, `seq`, `simulation_time_s`, `reported_spills` (`id`, `center`, `size`) and `output_pallets`. Each order provides `id`, `station`, `pickup`, `profile`, `deck_size_m`, `mass_kg`, `handling`, `destination`, `dropoff` and `status` (`feeding`, `ready`, `in_transit`, `delivered`). There is no single global output profile: use the profile on the job. `gates` contains each shutter's `id`, `mode`, `state` and `open`. Points are ENU metres in the warehouse service frame; the team's localisation must align its own map before using them. No robot or actor poses, unreported spill locations, ground-truth map or collision-free route are broadcast.

Normal launches choose a fresh seed. The console prints it and `results/final/<run>/run.json` records it with the configuration and profiles. For matched trials, set `seed` to an integer in [config/final_warehouse.json](config/final_warehouse.json) and reload; `null` gives fresh runs. `G18_WAREHOUSE_SEED` can override this when starting Webots. Seed **18000** gives the pictured opening orders and P03 → D01 practice delivery. The same seed repeats random selections for the same sequence of actions and timings; different driving can change when actors yield or gates open. `events.jsonl` records order handoffs, gates, spill reports and cleanup, and stock trips. `ground_truth.csv` records robot, actor and pallet poses at roughly 1 Hz for evaluation only.

The timing, spill limits, sites, work areas and dock positions are editable in the config. After **geometry** edits, run `python webots/tools/build_final_world.py` from the repository root (Pillow required only to regenerate the artwork). Material images, signs, models and textures are local; no third-party asset download is required. The builder targets only the final scene and its assets.

## What is verified

| Check | Evidence and scope |
| --- | --- |
| Ordinary autonomous delivery | Seed 18000, P03 to D01 and back to parking. Native Webots took 192.896 s with zero observed collisions. ROS/Nav2 completed the same delivery and return in 207.36 s. |
| Wide pallet across the warehouse | Seed 18000 with `--first-ready`, native Webots. The robot carried the 18 kg wide pallet from P01 to D06, received delivery confirmation and returned to its marked parking bay. The trip covered 156.45 m in 546.112 simulated seconds with zero recorded robot or pallet contacts. Position RMSE was 0.324 m across 524 aligned samples. |
| ROS assisted spill recovery | Seed 18000, vision enabled. After one loaded spill recovery the robot delivered at D01 and parked using the bay markers. The trial took 234.88 simulation seconds and covered 64.76 m. The observer recorded zero robot and pallet contacts. Position RMSE was 0.081 m across 215 aligned samples. |
| Fixed conservative comparison | The robot picked up the standard pallet on seed 18000. Its fixed travel envelope continued to block movement after replanning, so the robot stopped at 146.24 s. The observer recorded zero collisions and a failed delivery. |
| Geometry-only comparison | Using the conservative motion profile with clearance matched to the pallet, the native trial delivered and parked in 329.60 s with zero observed collisions. |
| Autonomous spill recovery | Seed 18000, P03 to D01, 10 kg standard pallet. Pickup at 59.968 s, loaded spill rescue at 105.664 s, receipt at 181.632 s and return to the parking bay at 226.56 s. Position RMSE was 0.096 m over 207 time-aligned samples. |
| Loaded route availability | A 0.4 m grid with the largest centred cargo clearance (1.132 m radius), plus a cell-corner margin, connects parking to every pickup and dock approach with **all five shutters closed and all ten possible spill rectangles blocked at once**. Final docking is a separate, straight physical manoeuvre between the rails. |
| North stock detour | From 4 m south to 4 m north of G05, the open passage is an 8 m straight drive. Closing the shutters makes the loaded robot take a detour of over 32 m on the test grid. |
| Universal docks | Webots physically settled each of the five catalogue pallets on each of the six docks: **30/30**. This checks support, height and level pose. |
| Physical delivery | Isolated R2025a run, seed 18000: a scripted test driver drove from parking, lifted the standard P03 pallet by contact, carried it across the west bypass, lowered it onto D01 and backed out. Receipt occurred at **122.4 simulation seconds**, followed by removal and a new order. No robot or delivery pallet teleport was used for that trip. Only the isolated driver has privileged pose access; this is a facility/robot integration test, not an autonomous-navigation result. |
| Traffic, spills and feedback | Both forklifts completed stock deliveries; the test robot received LiDAR returns and status packets. The simulator probe also checked matching pickup/dock lights and measured intermediate transparency for both a received pallet and a still-reported spill. Offline checks cover forklift routes, worker clearance and standing pose, gate dwell, and spill limits. |

Run `python -m unittest discover -s webots/tests -v` for the facility and integration checks. Run `python webots/tools/smoke_final.py` to repeat the simulator acceptance trip (add `--capture` for the overview and outfeed images, or `--webots PATH` for another installation). It uses a private copy under `.runtime/` and does not alter the open project. A useful next team trial is the same cross-divider delivery with the robot empty and then with a wide pallet, followed by a reported spill on the preferred route.

Run `python webots/tools/evaluate_mission.py PATH_TO_TRIAL` to calculate travel distance, position and heading RMSE and peak encoder acceleration. The distance calculation excludes sampled intervals that contain a recovery teleport. The trial observer counts separate episodes of shared physical contact with nearby fixtures, shutters, workers, forklifts and forklift stock. Normal floor contact and pallet support on top of a rail are excluded.

During assisted ROS recovery, the robot can steer using its onboard scan-matched map after restoring its estimated pose at the dry checkpoint. Nav2 resumes path execution when the ROS position and heading agree with the onboard estimate. The local cargo, range and spill interlocks apply throughout. Use the trial option `--first-ready` with seed 18000 to dispatch the wide P01 pallet to D06.
