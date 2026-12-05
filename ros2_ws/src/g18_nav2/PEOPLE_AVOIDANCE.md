# Pedestrian prediction and avoidance for Nav2

Workers in the warehouse walk to a random point, stop for 0.8–4.5 s and set off
again. The Nav2 obstacle layer and collision monitor only react to where a person
*is*. This feature tracks walking people with the LiDAR, predicts where each will
be over the next 3 s, and draws that prediction into both costmaps, so the planner
routes around a person's walk instead of stopping in front of them.

Owner: Sirui Meng. Nav2 path only (`nav2.launch.py`); the native Webots
mission controller used by the demonstration worlds does not use it.

## How to use

```bash
ros2 launch g18_nav2 nav2.launch.py                  # on (default)
ros2 launch g18_nav2 nav2.launch.py people:=false    # off
```

RViz: add a MarkerArray display on `/people/markers` (cylinder = tracked
person, red line = predicted 3 s path) and a Map display on `/people/mask`.

## Pipeline

```
/scan ──► people_detect.candidates()   person-sized, foreground clusters within 8 m
      ──► people.PeopleTracker          one constant-velocity Kalman filter per person
      ──► predicted_disks()             position every 0.25 s up to 3 s, radius grows with uncertainty
      ──► people_detect.rasterize()     /people/mask (OccupancyGrid, map frame)
      ──► KeepoutFilter "people_filter" on the local and global costmaps
```

| File | Role |
|---|---|
| `g18_nav2/people.py` | Tracker and predictor (no ROS) |
| `g18_nav2/people_detect.py` | LiDAR clustering, person candidates, costmap mask (no ROS) |
| `g18_nav2/people_tracker.py` | ROS node: `/scan` in; `/people/mask`, `/people/filter_info`, `/people/markers` out |
| `tools/make_params.py` | Adds `people_filter` (a second `nav2_costmap_2d::KeepoutFilter`) to both costmaps |
| `launch/nav2.launch.py` | Starts the node; `people:=false` makes it publish an empty mask only |
| `tools/record_people_scans.py` | Records every scan with its map pose, for offline tuning |
| `tools/people_replay.py` | Replays a recording through the detector and tracker; scores them against Webots ground truth |
| `test/test_people.py`, `test/test_people_detect.py` | 21 unit tests |

## Design decisions

- **Only movers are marked.** A warehouse is full of person-sized clusters
  (rack legs, pallet corners). Every candidate is tracked, but a track counts
  as a person only after it has moved 0.6 m. A person who never moves is left
  to the obstacle layer and collision monitor; the camera's YOLO detector is
  not wired in yet.
- **Foreground test.** A candidate must stand at least 0.3 m in front of the
  returns on both sides. A wall seen at a grazing angle breaks into
  person-sized pieces, but its neighbours are at the same depth.
- **Movers expire.** A mover standing still for more than 6 s (longer than any
  walker pauses), or unseen for more than 1 s, is no longer reported. The
  track itself lives on for up to 4 s out of view, so a person who reappears
  keeps the same identity.
- **Cost fades with time.** Where a person will be within 0.5 s is lethal; the
  cost then fades from 80 to 30 at 3 s, so the planner can still cross a
  distant prediction when there is no other way. Disks wider than 1.5 m are
  dropped (the guess says little by then), and the mask never covers the
  robot itself. Cells outside the disks are 0, never −1 (unknown).
- **Pose at scan time.** Each scan is placed with odom → scanner at the scan's
  own stamp plus the latest map → odom (slam_toolbox publishes it about once
  a second). Scans are queued and processed by a timer once their pose
  exists. Using the latest pose instead made walls seem to move while the
  robot turned, and a blocking `lookup_transform(timeout=…)` never succeeded
  under simulation time.
- **Tuned process noise.** Acceleration noise 0.45 m/s² keeps the 1 s
  prediction disk covering the true position ≥ 92 % of the time for walkers at
  0.4–0.9 m/s. A separate manoeuvre detector was tried and made no
  measurable difference, so it was removed.

## Evaluation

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

## Known limitations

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
