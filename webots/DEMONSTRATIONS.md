# Demonstration worlds and observer guide

For a first walkthrough, open the **mini warehouse** in Webots R2025a. Press **Play**, then click **Start autonomous mode** or focus the 3D view and press **B**. Reload the world before each independent run. All six worlds use the project's production pallet robot, range sensors, occupancy mapper, planner, cargo motion gate, lift and camera-guided docking. Only station and deployment coordinates are supplied in advance. The staged worlds specify the workload to the dispatcher; the robot still has to discover and execute every route.

| Feature or question | World | What the observer should watch and record |
|---|---|---|
| Unknown-map exploration, localisation and complete integration | [Mini warehouse](worlds/compact_evaluation.wbt) | The 48 × 36 m hall has three roller lanes, three universal docks, shelving, a partition, workstation, chair, column, workers, two stock forklifts, variable spills, two timed shutters and permanently open alternatives. The top-left map grows from sensor observations. Follow one order from the board through pickup, physical receipt, pallet fade and parking. Compare estimated and evaluation-only true trajectories. |
| Does a load change the chosen passage? | [Clearance](worlds/demo_clearance.wbt) | Five ready pallets share one receiving dock. Read the floor labels at the divider. The nearby opening is 2.34 m, the middle opening 2.68 m and the reserve opening 3.20 m. Compare loaded northbound crossings by order. Under adaptive clearance the expected routes are near for standard/heavy/fragile and middle for wide/long. Use the largest opening for the fixed maximum-envelope comparator. An unexpected but collision-free route is still a route-choice failure for this experiment. |
| Collision avoidance around people, a vehicle and a known hazard | [Dynamic traffic](worlds/demo_traffic.wbt) | Five moving workers and one working forklift share the space between the five pickup stands and D01. A spill starts reported. Watch for slowing, yielding, passing and resuming travel. Check receipt order, separate robot/pallet contacts, wet-wheel events and forklift trips. A collision-free run alone cannot establish that the camera identified every person; inspect perception output for detection claims. |
| Speed, acceleration and turning under different handling profiles | [Handling maze](worlds/demo_handling.wbt) | In the 32 × 24 m hall, each pallet passes north of the first wall, south of the second and north of the third on its way to D01. The walls are 5 m apart. Compare each order with the same order in uniform-motion mode, using loaded peak speed, peak turning rate, p95 absolute encoder acceleration and travel-phase time. Use the same maze version for both runs. |
| Physical pickup, stationary lift, camera alignment, unloading and returning to service | All five staged worlds; mini warehouse for the conveyor | Watch the robot stop, lift, leave the stand, seat the pallet, back clear and park. Check the same order ID at pickup and receipt. These physical operations occur within the route experiments, so they do not need another map. |
| Can the robot abandon a previously successful gate route? | [Gate diversion](worlds/demo_gate.wbt) | Two standard deliveries use exactly the same pickup and dock. The fast shutter is open for the first job. Confirming pickup of job two requests closure through the normal gate safety interlock. It stays shut thereafter. The pass condition is first loaded crossing through G02, second through the farther bypass, physical closure between crossings, both receipts and no contacts. The bypass can already be partly visible on the first run; use the onboard map to distinguish discovery from replanning on a known route. |
| Wet-wheel stop, assisted rescue and persistent spill avoidance | [Spill diversion](worlds/demo_spill.wbt) | An unreported spill occupies the near opening from the start. Watch for tyre contact, reporting and restoration to a dry checkpoint with the same standard pallet. The robot must then use the far opening, deliver that order and stay dry on the next delivery as well. A lucky first-pass detour does not satisfy the recovery test. |
| Safe stop when no route exists | [Compact control](worlds/compact_control.wbt), no-route trial | Both shutters are requested closed after pickup. The observer requires a measured stop, both shutters closed, no loaded crossing and no contacts. Run the no-route preset below. |
| Order selection, map-learning priority, ETA and overdue-order fairness | Mini warehouse or [Meridian](worlds/final_warehouse.wbt) | Watch several simultaneously ready orders and log their IDs, destinations, ages and selections across at least four receipts. The five-pallet worlds intentionally fix dispatch order to control the experiment. Use the free-running warehouses to assess the actual dispatch policy. |
| Forklift stock journeys, pedestrian priority, spill lifecycle, manual recovery and HUD | Mini warehouse and Meridian | Inspect forklift stock transfers separately from AMR deliveries. Follow a pedestrian near a forklift, or inspect and report a spill using I/H. Track creation, reporting and cleanup over simulation time. V changes the operator camera. WASD/U/J take manual control. |
| Presence gates, scale and ROS integration | Meridian | Meridian retains presence-operated and timed gates, six destinations and the longer warehouse journeys. The mini warehouse uses timed shutters only. Use Meridian for the ROS 2/SLAM Toolbox/Nav2 transfer run; use the native controller for the dedicated worlds described here. |
| Reproducibility, baselines and evaluation | All instrumented worlds | Record the commit, seed, comparison mode, timeout, contact counts and outcome. Use motion, event and ground-truth logs to interpret results. Keep unsuccessful attempts in the success-rate denominator. |

## Pallets

In the clearance world, parking is on the receiving side opposite the STANDARD opening. The robot can survey that opening empty on its first trip to P01, then consider it again with the standard pallet. The trial starts with a blank map. This static experiment uses A* distance and turn costs on observed cells with sufficient cargo clearance. It omits the optional learned traffic and blockage costs, which remain active in the other worlds. Local collision stops and spill keepouts still apply. Check the recorded crossing and mission state for each leg: a physically passable shortcut may still be unknown or lack enough observed clearance when the planner commits to a route.

| Staged order | Deck length × width × thickness (m) | Cargo height | Total mass | Full motion profile |
|---|---|---:|---:|---|
| Standard | 0.8 × 1.2 × 0.08 | 0.32 m | 10 kg | Standard |
| Heavy | 0.8 × 1.2 × 0.08 | 0.32 m | 40 kg | Fragile limits |
| Fragile | 0.8 × 1.2 × 0.08 | 0.70 m | 8 kg | Fragile limits |
| Wide | 1.2 × 1.8 × 0.08 | 0.40 m | 18 kg | Wide |
| Long | 1.8 × 1.2 × 0.08 | 0.32 m | 20 kg | Wide limits |

Clearance, traffic and handling start with all five physical pallets ready at P01–P05 and issue them in the order above. Each pallet is supplied once. Gate diversion issues exactly two standard pallets in succession. Spill diversion issues two standard pallets in succession. The controller's enclosing circle gives wide and long the same planning radius; standard, heavy and fragile share another radius. The three labelled openings distinguish the two actual geometry classes and the fixed baseline. Acceleration measures handling gentleness with rigid cargo; it does not measure cargo damage.

## Other worlds and their purpose

| World | Intended use |
|---|---|
| [Original warehouse](worlds/warehouse.wbt) | Small component environment for manual drive, central lift, pallet support and basic collision checks. |
| [Integration test warehouse](worlds/integration_test.wbt) | Intermediate environment where teammates developed and exercised sensors, traffic, adjustable conditions, pallets and station interfaces. |
| [Meridian final warehouse](worlds/final_warehouse.wbt) | Full 96 × 64 m project deployment and transfer evaluation. |
| [Person YOLO test](worlds/person_yolo_test.wbt) | Isolated camera/person fixture for vision debugging; it has no delivery mission. |
| [Compact control](worlds/compact_control.wbt) | Preserves the previous two-opening comparison layout. It supplies matched baselines, including a fully sealed route, while the showcase worlds vary more of the environment. |

## Run and interpret an experiment

From the repository root, run individual worlds in private Webots instances:

```powershell
python webots/tools/smoke_autonomy.py --world demo_clearance --seed 18000
python webots/tools/smoke_autonomy.py --world demo_clearance --mode fixed --seed 18000
python webots/tools/smoke_autonomy.py --world demo_traffic --seed 18000
python webots/tools/smoke_autonomy.py --world demo_handling --mode uniform --seed 18000
python webots/tools/smoke_autonomy.py --world demo_handling --mode full --seed 18000
python webots/tools/smoke_autonomy.py --world demo_gate --seed 18000
python webots/tools/smoke_autonomy.py --world demo_spill --seed 18000
python webots/tools/smoke_autonomy.py --compact no-route --seed 18000
python webots/tools/smoke_autonomy.py --world compact_evaluation --deliveries 5 --seed 18000
```

The runner prints the private result directory. Pass that directory to `python webots/tools/evaluate_mission.py PATH` for per-order motion metrics, travel distance and position/heading RMSE. Inspect `trial.json` for pass conditions and crossings and `results/final/*/events.jsonl` for their timing. A clock limit ends the attempt even if the parcel is still moving. For gate response time, measure from the logged physical closure to the second loaded bypass crossing. Compare traffic runs across several seeds; for deterministic layouts prefer matched interventions over repeating identical initial conditions and treating them as independent evidence.

Rebuild the showcase and control worlds with `python webots/tools/build_final_world.py --compact`. Layouts and workloads are in [demonstrations.json](config/demonstrations.json). See the [controlled evaluation guide](EVALUATION.md) for the earlier comparison matrix.
