# Cargo motion control - team guide

## Integrated warehouse

For the current demonstration, open `worlds/final_warehouse.wbt`, press **Play**
and click **Start autonomous mode**. The mission controller feeds confirmed load
state to the cargo motion gate. In the component worlds the profile keys are
Z (empty), N (standard), C (wide) and Q (fragile). F prints the motion limits.
See the [final warehouse operator guide](FINAL_WAREHOUSE.md) for the integrated controls.

## Original feature-branch procedure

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
`FINAL_WAREHOUSE.md` (V changes camera, 1/2/3 focus an order). The order board tells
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

## Limits (provisional)

| Cargo | Motion profile | Speed m/s | Turn rad/s | Accel/decel m/s^2 |
| --- | --- | --- | --- | --- |
| empty | empty | 0.60 | 0.50 | 0.50 |
| standard | standard | 0.45 | 0.40 | 0.30 |
| wide / long | wide | 0.40 | 0.30 | 0.25 |
| fragile / heavy | fragile | 0.25 | 0.20 | 0.15 |

## Integration notes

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

## Automated tests

From the repository root, use Python 3.8+ (prefer the team's current version):

    python -m unittest discover -s webots/tests -p "test_*.py"

The new tests use simulated radio packets and check pickup, delivery retreat,
profile aliases, lift interlock, missing orders, conflicting orders, stale data,
replays and malformed messages. They do not run Webots or test physical pickup.
