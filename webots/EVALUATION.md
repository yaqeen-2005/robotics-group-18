# Warehouse evaluation

For the mini warehouse, five dedicated feature worlds and the complete feature-to-world table, see the [demonstration and observer guide](DEMONSTRATIONS.md). The comparisons below use the retained compact control world.

Open [Compact evaluation](worlds/compact_control.wbt) for a 24 × 18 m two-room warehouse, or [Meridian](worlds/final_warehouse.wbt) for the 96 × 64 m integrated system. Press Play, then click **Start autonomous mode**. Both worlds use the production mission, sensors, motion gate, physical lift, outfeed, station markers, spill recovery and parking controller. In the compact GUI the one lane supplies random catalogue pallets. The automated experiments below prescribe the order. The operator knows the floor plan; the robot starts with station coordinates and builds its own occupancy grid.

Parking and D01/D02 are north of the divider. P01 is south. G02 is the 2.12 m shortcut on the direct parking–pickup line. G03 is the 4.4 m bypass to the east. Both shutters start open. Compact trials omit people and forklifts and disable spontaneous closures and spills so these cannot accidentally decide a clearance or handling comparison. Meridian retains the full traffic and hazard policies.

## Run one experiment

From the repository root on Windows, with the [mission dependencies](FINAL_WAREHOUSE.md) installed:

```powershell
python webots/tools/smoke_autonomy.py --compact clearance --profile wide --seed 18000
python webots/tools/smoke_autonomy.py --compact handling --profile fragile --mode uniform --seed 18000
python webots/tools/smoke_autonomy.py --compact handling --profile fragile --mode full --seed 18000
python webots/tools/smoke_autonomy.py --compact gate --seed 18000
python webots/tools/smoke_autonomy.py --compact spill --seed 18000
python webots/tools/smoke_autonomy.py --compact no-route --seed 18000
```

Use D01 for the direct-route comparison. Repeat with `--dock D02` to change the trip geometry. Each launch creates a private world copy, a fresh map and a new result folder. Set `--seconds` for a simulation-time timeout. Use the same cutoff within each comparison.

| Question | Control and intervention | Evidence for a successful demonstration |
|---|---|---|
| Does load geometry change the route? | Same seed, dock and profile. Compare `fixed` (maximum envelope and conservative motion), `geometry` (actual envelope and conservative motion), then `full`. | Gate crossings are recorded separately for empty and loaded travel. At D01, standard-sized decks should use G02 under adaptive clearance; long/wide loads must go around via G03. In fixed mode the loaded robot must use G03. All delivery trials require receipt, parking and zero observed robot/pallet contacts. |
| Do handling limits affect motion? | Identical deck, pallet mass and dock. Compare `uniform` (actual geometry and standard loaded limits) against `full` for fragile and heavy loads. | Actual loaded travel must occur under the expected profile and within commanded linear/turn limits. Compare loaded encoder peak and p95 absolute acceleration, peak turning rate, elapsed time, and the route actually taken. These measurements describe motion, not damage. |
| Does the mission handle unexpected blockage? | Open-gate standard delivery is the control. `gate` requests G02 closure after pickup. `spill` places an unreported spill beneath the moving loaded robot after it has a dry retreat available. `no-route` requests closure of both gates after pickup. | Gate trial checks prior empty use of G02 and loaded detour via G03. Spill trial checks matching restored/delivered order and no subsequent wet-wheel entry. No-route requires both gates closed, no loaded crossing, no delivery, a navigation stop and measured rest. A timeout is a failed trial. |

## Catalogue and coverage

| Pallet | Deck length × width × thickness (m) | Cargo height (m) | Mass (kg) | Distinguishing trial |
|---|---|---:|---:|---|
| Standard | 0.8 × 1.2 × 0.08 | 0.32 | 10 | Route and disturbance control |
| Wide | 1.2 × 1.8 × 0.08 | 0.40 | 18 | Lateral overhang and bypass |
| Long | 1.8 × 1.2 × 0.08 | 0.32 | 20 | Fore/aft overhang and turning clearance. The enclosing circle gives it the same nominal radius as wide. |
| Heavy | 0.8 × 1.2 × 0.08 | 0.32 | 40 | Same deck as standard, heavier physical load and conservative motion |
| Fragile | 0.8 × 1.2 × 0.08 | 0.70 | 8 | Tall cargo; compare uniform and fragile handling on identical geometry |

## Matched runs and analysis

Record `traffic_rerouted` as an ordinary avoidance manoeuvre. The trial summary counts `traffic_relocated`, `robot_stuck_reset` and `spill_rescued` under `interventions`. Report deliveries that required any of these separately from unaided deliveries. The spill experiment specifically requires one assisted recovery. The distance evaluator excludes jumps when the AMR is restored to a checkpoint.

```powershell
python webots/tools/compact_experiments.py --suite all
python webots/tools/compact_experiments.py --suite handling --seeds 18000 18001 --run
python webots/tools/compact_experiments.py --suite blockage --run
python webots/tools/evaluate_mission.py PATH_TO_PRIVATE_TRIAL
```

Listing the matrix runs no simulation. Each batch writes one JSON line per requested run under the printed evidence directory, including unsuccessful trials and missing evidence. Use `--suite clearance` for all five profiles in three modes. Use a second dock as a distinct matched condition; the compact floor and prescribed orders are deliberately deterministic, so changing only the seed may yield identical runs. Report the number of distinct conditions, not just repetitions.

For each comparison report completed/attempted, contact episodes, simulated seconds, distance, loaded motion metrics and position/heading RMSE. Keep timeouts in the denominator. Compare paired successful runs for continuous metrics and retain separate failure reasons. Plot estimated and true trajectories with the actual crossing IDs. For blockage timing use `events.jsonl` to distinguish a closure request, physical closure, resumed travel and delivery. Ground truth is available to the observer for evaluation only. The injected spill represents assisted recovery, not autonomous physical extraction.

In Meridian repeat a standard job, an 18 kg wide job (`--first-ready --seed 18000`), and a loaded spill (`--spill --seed 18000`) with the original runner and without `--compact`. Use a multi-delivery run (`--deliveries 5`) for ETA selection, exploration priority, starvation and return to dispatch. Use Meridian's stock trips, pedestrian yielding, random spills/cleanup, manual controls and timed/presence shutters for environmental integration evidence. See [operator guide](FINAL_WAREHOUSE.md) for the ROS launch and separate facility checks. Archive the commit, commands, seeds, result JSON, motion and event logs alongside the figures.

Rebuild only the compact scene with `python webots/tools/build_final_world.py --compact`. Run the fast geometry, generator and comparator checks with `python -m unittest discover -s webots/tests -p test_compact_evaluation.py`. These checks do not exercise physical deliveries.
