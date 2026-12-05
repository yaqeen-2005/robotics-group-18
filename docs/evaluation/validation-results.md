# Validation results

Use the [experiment protocol](experiment-protocol.md) for reproduction commands. The [nine-world acceptance matrix](#webots-test-coverage), [Nav2 prediction trials](#nav2-pedestrian-prediction-trials) and [matched report experiments](#report-experiments) use different workloads.

## Manual acceptance checklist

The initial migration was not simulation-tested; the limited checks above were
performed subsequently. For the remaining manual checks,
Record your Webots version, pass/fail, console errors and observations:

1. **Load:** open the world. Check for unknown fields, missing PROTOs, Python
   errors or controller failures. Confirm one robot, two pallets, three stands,
   walls and shelves. Inspect the camera view and adjust it with the mouse.
2. **Settle:** run for 10 seconds without commands. Robot wheels/supports should
   rest on the floor; pallets should rest on rails. Check for sinking, jumping,
   chassis scraping and unwanted creep.
3. **Drive:** in clear space, W moves toward +x, S reverses, A turns left and D
   right. Verify releasing keys and Space stop motion. Check straight tracking,
   turning traction and behaviour when the window loses focus.
4. **Lift empty:** stop, wait, then hold U. Release halfway and press R to check
   that height holds. Hold U to reach 0.60 m; hold J to return to zero. Check
   release in both directions and Space during travel. Try driving during travel (should be blocked)
   and requesting lift while driving (should be rejected).
5. **Collision:** approach a wall slowly. The chassis should collide rather than
   pass through it. Inspect wheels, supports, slab and shelf collision shapes
   using Webots' optional rendering of bounding objects.
6. **Pickup geometry:** approach the normal stand along +x with the lift lowered.
   Align the platform under the pallet centre, stop and raise. Check rail/wheel
   clearance and that the pallet is supported above the rails. Reverse slowly
   and observe stability. **It is supported by contact only and can slide/fall**;
   this does not prove attachment or reliable transport. Reload after a failed attempt.
7. **Wide load:** repeat at the wide stand. Check overhang collisions and pallet
   stability. On unloading, centre on the delivery rails and lower until they
   support the pallet before withdrawing.
8. **Sensors:** visually confirm the sensor is clear of the platform and both
   cargo types. Its owner must enable it and inspect scans before SLAM integration.
9. **Repeatability/performance:** reload the saved world to restore initial poses.
   Repeat driving and lifting, record lag/errors, and repeat on another teammate's PC.

Do not save the world in a displaced or dropped-pallet state over the baseline.
Runtime tests are necessary before this becomes the team's accepted simulation.

## Meridian facility and mission trials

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

## Nav2 pedestrian prediction trials

All results are measured in `final_warehouse.wbt` against the Webots
ground-truth log.

### Tracking and prediction on simulated walkers (unit tests)

A replica of the simulator's walker model, 3 walkers for 3 minutes:

| Measure | Result |
|---|---|
| Prediction error 1 s ahead | 0.20–0.22 m at 0.4–0.7 m/s, 0.30 m at 0.8–0.9 m/s (standing-still guess: 0.40 m) |
| True position inside the 1 s disk | ≥ 95 % at 0.4–0.7 m/s, 92 % at 0.8–0.9 m/s |
| Identity switches | 0 |

### Detection on recorded LiDAR scans

"False" = a reported mover farther than 1 m from every worker and 2.2 m from
every forklift centre. Runs 1 and 2 were used for tuning; run 3 is a route not
used for tuning.

| Run | False moving-person reports | Recall (walking actors within 7 m) |
|---|---|---|
| First live test, before the fixes | 85 % | – |
| Run 1, before → after tuning (replay) | 17 % → 1 % | 83 % → 80 % |
| Run 2, live → after the 1 s rule (replay) | 17 % → 3 % | 45 % → 45 % |
| **Run 3, held out, live** | **3 % (3 of 114)** | 91 % (replay) |

Reproduce a row with `tools/people_replay.py <scans.jsonl> <ground_truth.csv>`.

### Navigation with the feature on and off

Same world, same four goals through worker WRK_6's area, Smac planner + Regulated
Pure Pursuit. Three seeds (101, 202, 303), each run once with `people:=true` and
once with `people:=false` (same parameters otherwise). Clearance = distance from
a worker's body (0.36 m circle) to the robot's footprint rectangle, from ground
truth interpolated at 0.1 s (truth is logged every 0.98 s, so sharp turns
between samples are smoothed).

| | Feature on | Feature off |
|---|---|---|
| Goals reached | 7 / 12 | 4 / 12 |
| Smallest clearance per run (seed 101 / 202 / 303) | 0.64 / 0.50 / 1.23 m | 3.01 / 0.27 / 0.74 m |
| Passes closer than 0.5 m | 1 | 1 |
| Time within 1 m of a worker | 14.2 s | 10.1 s |
| Stops (≥ 2 s) with a worker within 3 m | 8 | 3 |
| Controller "collision ahead" warnings | 62 | 30 |
| Nav2 recoveries | 71 | 83 |

What this shows:

- **No sign that the feature hurts navigation.** More goals were reached with it
  on, but 12 goals per side cannot separate the two, and about half the goals
  failed either way: navigation in this world has a separate reliability problem.
- **The safety benefit is not proven.** The worst clearance was larger with the
  feature on (0.50 vs 0.27 m) and it was larger in 2 of 3 seed pairs, but each
  side had a single pass under 0.5 m, and how often the robot met a worker
  differed from run to run.
- **The behaviour changes as designed.** With the feature on, the robot stops and
  yields more often near a worker, because where a worker will be within 0.5 s
  is lethal in the costmap.

The feature is on by default because it did not reduce navigation success;
`people:=false` turns it off. More runs, or a scenario that forces encounters,
are needed before claiming it makes the robot safer.

### Limits of pedestrian prediction

- Prediction on real scans is much worse than on simulated walkers: the 1 s
  error is 0.8–0.9 m and the position error 0.4–0.6 m. The LiDAR sees only
  part of a body (and only part of a forklift), so the estimated centre and
  velocity are noisy.
- People who stand still from the start are never marked (by design).
- The costmap has no time dimension: the whole 3 s prediction is drawn at once
  and the planner replans at 1 Hz. The Regulated Pure Pursuit controller
  follows the path and does not avoid by itself; a sampling controller such as
  MPPI has not been tried.
- Evaluated in one world on a handful of runs, mostly with the same worker; the
  navigation comparison rests on 3 seed pairs.

## Implementation and fixes

| Issue or requirement | Change | Verification |
| --- | --- | --- |
| The existing automatic dispatch already had configured station coordinates. | Added an operator workflow that builds a LiDAR and odometry survey, observes station marker pairs, and transforms camera-relative measurements into map poses. The operator planner uses the observed coordinates. The simulator still confirms pickup and seating. | Discovered P01 and D03 in `compact_evaluation` and P01 and D01 in `demo_spill`, then dispatched real Webots deliveries using those IDs. |
| A low camera lost the original high marker pair when the pallet or cargo blocked the line of sight. | Mounted the docking camera below the pallet deck and added lower marker pairs at the nine delivery worlds' stations. The upper pair supplies coarse approach information and the lower pair is required for final docking. The RGB person camera and YOLO are separate. | Completed standard, wide, long and tall fragile docking trials. In those instrumented trials, the camera housing kept roughly 4 cm of minimum vertical clearance and no housing-to-pallet contact was recorded. |
| The robot sometimes kept turning outside P01 and timed out. | Added an approach alignment step for operator pickup before switching to final visual servoing. | The failed visible `demo_spill` operator case completed after the fix, followed by a `compact_evaluation` regression. |
| Small map and pose errors made the support rails look like ordinary obstacles when reversing out of P01. | Used the recently observed marker pair to express nearby range points in the dock frame. Retained the smaller chassis envelope on the support rails and full clearance checks elsewhere. | Two operator `compact_evaluation` deliveries completed after the fix, including an order reassigned from P02 to D03. |
| Parking could finish with a skewed heading, or switch repeatedly between moving and turning near the target. | Added a return leg for operator transport and required the stored start heading before declaring completion. Kept the position decision through small pose corrections, with a separate threshold for reopening position adjustment. | Verified return and heading on `demo_spill` in both modes. The parking regressions in `demo_handling` and `final_warehouse` completed after the fix. |
| Reported spills affected planning but were invisible in the live map viewer. | Saved reported spill rectangles alongside the occupancy evidence. Added a separate orange Spills layer that updates as reports change. Added map commands for targeted surveys, transport, and bounded doorway waits. | Observed the reported spill in the live map and tested layer refresh, removal and command copying. Verified a timed wait and continuation of the same order in Webots. The click-to-mark door command also has a regression test for proximity and one-time waiting. |
| The clearance demo routed smaller pallets through BULK because the measured gap in the occupancy grid was too narrow. | Adjusted and relabelled the STANDARD and BULK openings to 2.34 m and 2.68 m. The reserve remains 3.20 m. | Standard and heavy pallets used STANDARD. Wide and long pallets used BULK. A planning-envelope test checks that the fixed maximum-envelope comparator still requires RESERVE. |
| In `demo_traffic` seed 18001 a raised forklift tine contacted the carried pallet, which subsequently lost support. | Increased the simulated forklift's early-yield margin in that scenario. | Both seeds completed two deliveries after the change with zero recorded robot or pallet contacts. |
| The spill demo originally issued one order. Parallel smoke tests could also choose the same output folder. | Staged two successive standard pallets in the spill demo, and made the smoke runner allocate unique private directories. | Both B runs completed two deliveries, preserved the first pallet through recovery and stayed dry on the second route. The M-to-T session completed two deliveries after finding the spill during its empty survey. |

## Webots test coverage

B is the automatic mode. The selected acceptance run for each seed completed two distinct deliveries and both returns to parking. The observer recorded **0 robot contacts and 0 pallet contacts in all 18 accepted B runs**. Times are simulator seconds. The second clearance run staged wide and long pallets in its private trial copy so the wider route was exercised. The initial short maze trials delivered both orders but ended during the last return. Both replacement runs allowed sufficient time to complete parking.

| World | B seed 18000 | B seed 18001 |
| --- | ---: | ---: |
| `compact_control` | 399.808 s | 542.016 s |
| `compact_evaluation` | 626.688 s | 479.552 s |
| `demo_clearance` | 477.888 s | 463.872 s |
| `demo_gate` | 352.704 s | 352.704 s |
| `demo_handling` | 794.112 s | 794.112 s |
| `demo_maze` | 755.264 s | 755.264 s |
| `demo_spill` | 409.728 s | 409.728 s |
| `demo_traffic` | 570.880 s | 769.536 s |
| `final_warehouse` | 772.800 s | 853.440 s |

M-to-T was exercised in Webots on `compact_evaluation` and `demo_spill`. Compact covered marker discovery, targeted survey, `A to A`, order reassignment and a timed wait. The `demo_spill` operator round completed two distinct P01-to-D01 orders in the same session, in 552.448 simulated seconds, with both returns and zero recorded contacts. The automatic observer's loaded spill recovery rule does not apply to that operator round because the spill was discovered and recovered from during the empty survey.

The focused code suite passed 45 tests and 19 subtests. The nine-world matrix covers B. The operator scenarios were exercised on the two worlds above. Webots Recognition provides simulated marker identity and relative measurements, while human detection uses YOLO on simulated RGB images.

## Report experiments

The [technical report](../Group_18_Technical_Report.pdf) compares Fixed, Geometry and Full on a matched compact clearance job. All delivered and parked. Only Fixed met its specified gate criterion. The matched fragile-load comparison halved the 95th percentile of absolute encoder acceleration, from 0.30 to 0.15 m/s², and added 62.1 simulated seconds. Reproduction arguments and the evaluated revision appear on page 4.
