# Robot and warehouse

Open [worlds/final_warehouse.wbt](../../webots/worlds/final_warehouse.wbt) in Webots R2025a, press **Play** and click the 3D view. The robot starts in its marked **AMR / 01** parking bay beside the west storage wall. The native controller runs directly in Webots. The original component and integration worlds are independent.

![Meridian hall in Webots, with three live orders and illuminated destinations](../../webots/docs/final_hall_overview.jpg)

## Robot, sensors and lift

The [robot PROTO](../../webots/protos/PalletRobot.proto) defines the drive wheels, encoders, range sensors, lift and cameras. The native controller requires stationary wheels for lift and load-profile transitions. The physical platform supports the pallet during transport. The under-deck docking camera uses upper markers for approach and lower markers for final alignment. A separate forward RGB camera supplies pedestrian detections. The [validation record](../evaluation/validation-results.md#implementation-and-fixes) covers the change from the elevated prototype.

The current five-load catalogue is in [Worlds and demonstrations](../guides/worlds-and-demonstrations.md#pallets). Edit scene layouts in the [world builders](../../webots/tools/) before regenerating checked-in worlds. Regenerating a world replaces hand edits in its WBT file.

## Outfeed and receiving stations

1. Press **V** once to look directly at the three roller lanes. Watch a pallet emerge from behind the storage wall. An amber port light means it is feeding; green and **ready** mean the pallet is resting on the pickup rails. Each of the three lanes fills within roughly 15 simulation seconds if the mouths stay clear.
2. Read the board at the top left: `P03  #003  STANDARD  >  D01 Returns` is an example. The outline on the **pickup stand** and the light above the **destination dock** share a colour: **P01 teal, P02 amber, P03 violet**. The light over the roller opening separately tells you whether that lane is feeding or ready. Use **1**, **2** or **3** to inspect an order.
3. Approach from the east with the lift down, square to the rails. Drive between them until centred under the pallet. Release the drive controls, wait at least 0.4 s, then hold **U** until the load clears the rails. **PARCEL #… PICKED UP** appears in the centre, and the top left switches to **ON BOARD** with the parcel ID and destination. Release **U**, then reverse straight out before turning. Looking at another lane does not change which parcel is marked as carried.
4. Enter the assigned dock from its open end, centre the pallet over both rails, stop and hold **J** to lower it. Back out by about two metres. When it is level and settled on the correct stand, **PARCEL #… DELIVERED** appears in the centre for four seconds. The pallet stays visible for four seconds and fades over the next three while the dock is clear. Then the lane can issue another order. A wrong-dock delivery doesn't register, and two lanes cannot reserve the same dock.

![Three separate wall openings feeding the robot pickup stands in Webots](../../webots/docs/final_hall_dispatch.jpg)

[Pickup confirmation in Webots](../../webots/docs/final_hall_carrying.jpg) · [Delivery confirmation and dock sign](../../webots/docs/final_hall_delivery.jpg)

| Control | Action |
| --- | --- |
| W / S, A / D, Space | Drive forward / reverse, turn, stop |
| U / J; R | Raise / lower while stationary; print lift height |
| 1 / 2 / 3 | Focus a pickup lane and its destination |
| V | Cycle overview → outfeed → follow robot → focused destination → overview |
| I, then H | Select the next active spill; toggle its report unless cleanup has already begun |

## Floor and traffic

The [operator floor plan](../../webots/docs/final_warehouse_plan.png) shows the 96 × 64 m hall. West is the storage outfeed and returns yard. The centre contains south reserve stores, north picking rooms and a packing gallery; staggered doorways create turns and loops between the racks. The outer service roads connect the open loading yards; the two east receiving docks open onto the east road. In the north stock hall G05 closes the **whole** cross-aisle. To bypass it, leave the hall through a transfer opening and return through a different one.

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

- **Pallets:** All three ports draw from the same five [integration-world profiles](../../webots/config/integration_scenario.json): standard 10 kg, wide 18 kg, long 20 kg, heavy 40 kg and fragile 8 kg. During outfeed the supervisor moves the pallet at 0.72 m/s and pauses if its next position is occupied. At the end it becomes the original physical `TestLoad`, at the same position. The unmodified robot lifts and carries it by contact. Storage machinery behind the wall and removal after receipt are simulated handoffs.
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

Normal launches choose a fresh seed. The console prints it and `results/final/<run>/run.json` records it with the configuration and profiles. For matched trials, set `seed` to an integer in [config/final_warehouse.json](../../webots/config/final_warehouse.json) and reload; `null` gives fresh runs. `G18_WAREHOUSE_SEED` can override this when starting Webots. Seed **18000** gives the pictured opening orders and P03 → D01 practice delivery. The same seed repeats random selections for the same sequence of actions and timings; different driving can change when actors yield or gates open. `events.jsonl` records order handoffs, gates, spill reports and cleanup, and stock trips. `ground_truth.csv` records robot, actor and pallet poses at roughly 1 Hz for evaluation only.

The timing, spill limits, sites, work areas and dock positions are editable in the config. After **geometry** edits, run `python webots/tools/build_final_world.py` from the repository root (Pillow required only to regenerate the artwork). Material images, signs, models and textures are local; no third-party asset download is required. The builder targets only the final scene and its assets.

## Integration test warehouse

The 24 × 18 m component integration world has its own facility controls and interfaces. The following layout, traffic and protocol apply to `integration_test.wbt`.

### Layout and loads

Coordinates are metres, +x right/east, +y up/north in the overhead view, +z up.
The robot starts at (-11, -6), facing the standard pallet. Enter pickup and
delivery stands along the x axis, with the platform lowered and centred.
Rails leave 1.04 m internal width and have 0.48 m tops.

The divider at y=0 has a 1.60 m shortcut centred at x=-6 and a 3.20 m wide
passage at x=6. Shelves create detours and scan landmarks. A crate, column and
southern dead-end bay add obstacle and recovery cases. A marked waiting bay is
at (-10.8, -8). Three empty delivery stands are at (-4, 6.5), (2, 6.5), (8, 6.5).
The storage output is at (-9, 3); approach it from the east facing -x.
Its facade/conveyor represents the upstream storage machinery. New pallets
appear stationary on the rails; it does not simulate conveyor transport.

| Profile | Deck length × width | Cargo height above deck | Total mass | Initial station | Purpose |
| --- | --- | --- | --- | --- | --- |
| Standard | 0.80 × 1.20 m | 0.32 m | 10 kg | (-9, -6) | Reference load |
| Wide | 1.20 × 1.80 m | 0.40 m | 18 kg | (-4.5, -6) | Overhang and clearance rerouting |
| Long | 1.80 × 1.20 m | 0.32 m | 20 kg | (0, -6) | Swept turning clearance |
| Heavy | 0.80 × 1.20 m | 0.32 m | 40 kg | (4.5, -6) | Same geometry as standard, different mass |
| Fragile | 0.80 × 1.20 m | 0.70 m | 8 kg | (9, -6) | Tall load and handling metadata |

Every deck is 0.08 m thick. Deck and cargo are one rigid body with collision
geometry and the listed combined mass. Webots derives inertia from that geometry.
Fragility is a catalogue property; no breakage or cargo-damage model is included.
Teammates must implement and justify speed/acceleration/turn limits from metadata.
Mass changes physics but does not automatically change the controller settings.

`config/load_catalog.json` contains geometry, mass, handling and conservative
clearance estimates. Centred enclosing-circle diameters with a 0.05 m margin:
empty ≈1.52 m, standard/heavy/fragile ≈1.71 m, wide/long ≈2.26 m. Thus the
circle-based planner should use the shortcut only while empty. The wide pallet
also physically exceeds the shortcut's width in its initial orientation.
Recompute combined bounds for real attachment offsets; never mark a robot loaded
solely because a pallet was requested or spawned.

### People, forklift and spills

Two visible people shuttle across walkways; a forklift shuttles through the
wide passage and reverses on its return leg. Their collision shapes are visible
to sensors. The manager moves them on repeatable paths with endpoint dwell.
They pause before a closed gate. They stop near the robot using conservative circular envelopes plus a
0.20 m gap, and resume once the gap exceeds 0.35 m. Nearby cargo within 1 m
of the robot enlarges this envelope; this does not confirm attachment. They
remain prescribed kinematic obstacles without realistic impact dynamics.
The robot can still drive into a stopped actor; its own avoidance is required. Robot avoidance and stopping are features for teammates to test.

Spills are flat visual hazard patches: amber = present/unreported, red =
present/reported, absent = hidden. They do not form solid barriers or change
friction. A horizontal LiDAR will not automatically see these patches. Reported
spill rectangles must be inserted into the planner's forbidden-area layer and
expanded by the appropriate robot/load clearance. Changing a report does not
currently make the manual robot avoid the patch.

Initial state: spill 1 (-6,1.4) is present/unreported; spill 2 (6,-1.5) is
present/reported; spill 3 (0,5) is absent. For a clean geometry comparison,
turn off all reports and freeze traffic first. Existing unreported patches then
remain visible to the operator but are absent from the report interface.

Random spill mode is OFF by default. While enabled, each spill independently
has a 0.15 chance to toggle presence every 10 simulated seconds. New spills
start unreported; removal clears the report. Reporting itself is manual or an
explicit external command. Seed 18 reproduces the sequence when commands and
timing are matched. T freezes traffic only; N controls the random-spill clock.
These parameters are in `config/integration_scenario.json`.

### Team interfaces

The transport robot has optional devices in its `extensionSlot`:

- `warehouse_events`: Receiver on channel **18**, UTF-8 JSON.
- `warehouse_commands`: Emitter on channel **19**, UTF-8 JSON.

The original robot controller does not enable/consume these devices. Integrate
the following pattern into a teammate controller, using its existing Robot
instance and step loop (do not instantiate a second Robot):

```python
import json
rx = robot.getDevice('warehouse_events')
rx.enable(step_ms)
tx = robot.getDevice('warehouse_commands')

# Inside the controller's step loop:
while rx.getQueueLength():
    message = json.loads(rx.getString())
    if message['type'] == 'warehouse_status':
        reports = message['reported_spills']  # Full replacement snapshot.
        # Transform to map frame and update your forbidden-area layer here.
    elif message['type'] == 'command_result':
        print(message)  # ok, optional reason, and echoed request_id
    rx.nextPacket()

# Example request (send once, not on every step):
tx.send(json.dumps({'op': 'report', 'id': 'spill_1',
                    'value': True, 'request_id': 'report-001'}).encode())
```

Status snapshots arrive about twice per simulated second and after commands:
`schema_version`, `type`, `seq`, `simulation_time_s`, `frame: "warehouse"`,
`reported_spills: [{id, center:[x,y], size:[length,width]}]`, `output_profile`,
and `output_pallets: [{id,profile}]`. The output list identifies pallets spawned
this run; it does not certify that they remain at the station, are attached,
or have been delivered. These require the team's task/handling interfaces.
Replacing the report list removes cleared/unreported hazards, including when
the new list is empty. Do not append reports indefinitely.

| Command `op` | Other fields |
| --- | --- |
| `report` | `id`: spill_1/2/3, `value`: true/false |
| `presence` | `id`: spill_1/2/3, `value`: true/false (test orchestration) |
| `traffic`, `random_spills` | `value`: true/false |
| `gate` | `id`: narrow/wide, `value`: true closes, false opens |
| `temporary_blockage` | none |
| `select_load` | `id`: standard/wide/long/heavy/fragile |
| `spawn` | none; requests selected profile |

Commands may include `request_id`. The response echoes it with `ok` and a
rejection reason when relevant. Channels are a local simulation interface, not
a ROS bridge. The scene manager is the only Supervisor. It handles the environment
and evaluation; the robot retains ordinary Robot privileges.

Infrastructure reports use the warehouse frame. Agree a legitimate transform
to Yi's SLAM map frame before using them. This may be a known initial alignment
or calibrated station reference; do not silently copy simulator robot pose into
localisation. Station coordinates in this guide are setup/evaluation information;
station discovery and the mapping-to-delivery transition remain team features.
Unreported spills, actor poses and the ground-truth layout are not broadcast.

### Enlargement and traffic yielding (17 November 2026)

Both worlds now use a 0.99 × 0.68 m chassis, 0.82 m wheel track and
0.80 × 0.72 m platform. The empty envelope is 1.08 × 0.92 m.
Pickup/delivery rails have 1.04 m internal clearance; stand lengths and pads
were enlarged. Replacement odometry/controllers must use the new wheel track.
Traffic yielding uses Supervisor ground truth solely to control scene actors;
this position is not broadcast to robot navigation. Yield transitions are logged.

## Cargo motion profiles

### Integrated warehouse

For the current demonstration, open `worlds/final_warehouse.wbt`, press **Play**
and click **Start autonomous mode**. The mission controller feeds confirmed load
state to the cargo motion gate. In the component worlds the profile keys are
Z (empty), N (standard), C (wide) and Q (fragile). F prints the motion limits.
See the [final warehouse operator guide](robot-and-warehouse.md) for the integrated controls.

### Original feature-branch procedure

The instructions below document the standalone implementation at commit `832c7ec`.

Open `worlds/warehouse.wbt` or `worlds/integration_test.wbt` for manual profile
experiments. Stop before pressing Z (empty), X (standard), C (wide), Q (fragile).
M prints the current profile and commanded/encoder-derived motion. W/S/A/D drive;
Space sends zero motor targets immediately. U/J still operate the lift while stopped.

Open `worlds/final_warehouse.wbt` for automatic **dispatch-based** profile changes.
The controller chooses this mode from the world filename; renamed copies must be
configured accordingly. Do not rename the final world for this test. Z/X/C/Q are
intentionally disabled in that world. Start the simulation, wait for `AUTO cargo:
EMPTY -> EMPTY`, and drive as usual. Follow the pickup and dock instructions in
the [operator guide](../guides/running-the-robot.md) (V changes camera, 1/2/3 focus an order). The order board tells
you its cargo type.

1. Stop under a ready pallet. Wait at least 0.4 simulation seconds and raise the
   lift using U until the pallet clears the rails and the warehouse announces pickup.
2. Release U and wait for the automatic cargo log. Press M to check the reported
   order, armed cargo, applied profile and speed/turn limits. Drive out and deliver.
3. At the correct dock, stop, lower the pallet with J and release J. Reverse clear
   under the loaded profile; the warehouse needs separation greater than 1.8 m and
   a settled pallet before confirming delivery. After delivery, stop and wait for
   `AUTO cargo: EMPTY -> EMPTY` before continuing.
4. Verify the lift still blocks driving and Space issues zero targets. Test the
   original LiDAR/odometry keys L/P/O/T/K too. The plots remain blocking snapshots.

If the lift is raised without a recognised pickup, drive is blocked; lower the
lift before retrying. If a tracked order disappears or status goes stale, motion
is blocked rather than guessing that the robot is empty. Reset the world for a
fresh trial if the dispatch state cannot recover. No recovery override is added.

### Limits (provisional)

| Cargo | Motion profile | Speed m/s | Turn rad/s | Accel/decel m/s^2 |
| --- | --- | --- | --- | --- |
| empty | empty | 0.60 | 0.50 | 0.50 |
| standard | standard | 0.45 | 0.40 | 0.30 |
| wide / long | wide | 0.40 | 0.30 | 0.25 |
| fragile / heavy | fragile | 0.25 | 0.20 | 0.15 |

### Integration notes

- `motion_controller.py`: rate-limits requested linear/angular body velocity.
- `cargo_motion_gate.py`: applies the chosen profile only at a measured wheel
  stop; sends zero during lift motion, transitions or unknown cargo state.
- `warehouse_cargo.py`: reads final-warehouse `warehouse_status` packets (channel
  18), tracks order identity and profile, and treats an `in_transit` order as a
  pickup indication. It retains the load profile through dock retreat until
  `delivered` is observed. Rejects stale (>1.2 simulation seconds), ambiguous and
  malformed status. A lowered lift threshold of 0.015 m is a provisional
  interlock, not a load sensor.
- `pallet_robot.py`: one receiver consumer in final-world mode; `warehouse_status`
  and `warehouse_replies` are available in the loop for integration. Do not poll
  the same queue from another module. Share these values instead. The last status
  is a diagnostic snapshot and must not be assumed fresh; `load()` checks age.
- Future autonomous path following must feed its requested (v, yaw) through the
  same gate before wheel commands, and preserve stop/lift interlocks. No path
  planner or autonomous motion was added. Planner geometry is separate.

Important: dispatch is a **proxy**, not actual attachment feedback. The current
robot carries pallets physically on the lift, and the supervisor marks orders
in transit based on position/height at pickup, then delivered based on dock
placement and separation. It does not continuously confirm physical support or
pallet loss. A true attachment/presence confirmation from the lifting/task
controller remains necessary for guaranteed load-state handling. When available,
pass that confirmed load type (or None for uncertain/stale state) to
`CargoMotionGate.update` instead. This code does not read robot ground truth or
modify the warehouse supervisor. Wheel-based velocity and commanded acceleration
are not independent measures of physical cargo acceleration or damage.

### Automated tests

From the repository root, use Python 3.8+ (prefer the team's current version):

    python -m unittest discover -s webots/tests -p "test_*.py"

The new tests use simulated radio packets and check pickup, delivery retreat,
profile aliases, lift interlock, missing orders, conflicting orders, stale data,
replays and malformed messages. They do not run Webots or test physical pickup.

## Component-world design history

These dimensions and milestone notes describe the original 12 × 10 m test world at the time of development.

Coordinates are metres, +x forward, +y left, +z up. Robot origin is the wheel axle.
The robot starts at (-4.8, -3), facing +x toward the normal pallet at (-3, -3).
The wide pallet is at (3, -3); the empty delivery stand is at (-3, 3).

- Interior: 12 × 10 m. Shortcut centred at (-3, 0), width 1.60 m; wide opening
  centred at (3, 0), width 2.40 m. Passage widths are measured between wall faces.
- Chassis: 0.99 × 0.68 × 0.18 m, 40 kg. Wheel radius 0.15 m, track 0.82 m,
  wheel width 0.10 m and mass 2 kg each. Two spherical low-friction supports
  approximate caster support; they are not detailed swivelling casters.
- Empty conservative rectangular envelope: 1.08 × 0.92 m, centred on the axle.
- Platform: 0.80 × 0.72 × 0.04 m, 5 kg. Nominal top height is 0.40–1.00 m
  above the floor after settling. Lift speed 0.25 m/s, max force 1500 N.
  A central telescopic sleeve, two intermediate stages and a piston connect
  the chassis and platform. Each intermediate stage adds 0.05 kg.
  These remain inside the robot envelope; the slider supplies the physical
  constraint; the intermediate stages have cylindrical collision shapes.
- Normal pallet: 0.80 × 1.20 × 0.08 m, 10 kg. Wide: 1.20 × 1.40 × 0.08 m,
  15 kg. Full boxes provide visual and collision geometry, including overhang.
- Stand tops: 0.48 m. Each has two rails leaving 1.04 m clear between them.
  Enter along the x axis. The lowered deck should fit below the pallet.
- Nominal LiDAR height 0.28 m, below the lowered platform and pallet. Device
  `front_lidar` has a 180-degree forward field, 360 samples and 12 m range.
  It is supplied as a mounting/device placeholder; the manual controller does
  not enable it or implement Yaqeen's sensor processing.

Physics nodes specify mass; Webots derives inertia from collision geometry.
These values are initial simulation design assumptions, not measured hardware
parameters. `config/geometry.json` records the dimensions for team integration;
changing it alone does not change PROTO/world dimensions or the controller.

With a 0.05 m margin, the empty enclosing circle diameter is about 1.52 m,
normal loaded about 1.71 m, and wide loaded about 1.94 m. Under that conservative
planner, the empty robot should fit the shortcut and both loaded profiles should
use the wide passage. These are design calculations; grid resolution, offsets,
and actual collision behaviour still need validation. No planner uses them yet.

## Lift startup fix (16 November 2026)

An isolated Webots run reproduced repeated lift jumps of roughly 7 cm at the
lower commanded limit. Mechanical stops now sit 5 mm outside the unchanged
0–0.22 m commanded travel, avoiding motor/stop chatter. The LiDAR housing now
has a 0.1 kg Physics node so its collision box participates in physics.

With the revised model, a probe controller checked 10 seconds of settling and
three empty raise/lower cycles. Final lift errors were below 0.06 mm. The LiDAR
NULL-physics warning was absent. Keyboard driving, loaded handling and the full
manual acceptance sequence still need validation. Reload the world from disk
to pick up the PROTO changes; restarting just the controller is insufficient.

## Manual feedback and jog controls (16 November 2026)

Thomas reported that settling, W/A/S/D and collision/contact pickup worked after
the startup fix. This is a manual observation, not a repeated loaded validation.
Subsequent changes add hold-to-move U/J, Space lift hold, 0.50 rad/s turning, and
a visual telescopic actuator. A mocked controller check passed key release in
both directions, drive lockout while lifting, rejection with drive commands,
turn speed and Space hold. Real keyboard timing and loaded stability with these
changes still need checking in Webots.

The lift now has 0.60 m travel at 0.25 m/s (previously 0.22 m at
0.04 m/s). Historical validation notes above describe the earlier settings.
The original central actuator appearance is restored with intermediate stages
to keep the piston connected over the extended travel. Forward/reverse manual
speed is now 0.60 m/s (three times the original speed).

Replacement controllers should drive `lift_stage1_motor` and `lift_stage2_motor`
to one third and two thirds of the measured `lift_sensor` extension each step.
The main `lift_motor` and `lift_sensor` retain their existing interfaces.

## Early P03–D01 docking prototype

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

