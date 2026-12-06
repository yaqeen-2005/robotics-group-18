# Does learning pedestrian delays improve delivery?

We compared the native Webots planner with traffic-delay learning disabled and enabled in `demo_adaptive_traffic`. Five pedestrians occupy the short corridor. A second corridor offers a bypass. The robot starts with a blank map and carries two successive standard pallets from P01 to D01. Its learned costs persist between orders within a run. A return to parking completes each cycle.

## Matched conditions

We selected seeds 18000, 18001 and 18002, two orders and a 1,000-simulated-second cutoff before collecting results. The only experimental setting varied within each pair was `G18_ADAPTIVE_TRAFFIC`. The simulation and controllers came from [revision 4403f82](https://github.com/yaqeen-2005/robotics-group-18/tree/4403f826320668c813ed7672470a28b361f6609b). We used Webots R2025a on Windows with the [Python environment used for the clean-clone check](../follow-up/requirements-resolved.txt). Safety stops and checkpoint recovery were available to both settings. The native switch also affects how the controller handles a newly constrained replan, so this comparison measures the integrated policy. The separate ROS/Nav2 pedestrian tracker is outside this experiment.

## Read or recalculate a result

| Seed | Receipts off → on (of 2) | Both delivered and parked, off → on | Local wait off → on (s) | Camera wait off → on (s) | Robot contacts off → on |
|---|---:|---|---:|---:|---:|
| 18000 | 1 → 2 | No → Yes | 4.864 → 3.392 | 3.392 → 0.448 | 0 → 0 |
| 18001 | 0 → 1 | No → No | 11.328 → 2.240 | 11.136 → 0.768 | 0 → 0 |
| 18002 | 1 → 1 | No → No | 23.680 → 2.624 | 10.688 → 1.152 | 1 → 0 |

The enabled policy delivered four of six requested pallets, versus two of six with learning off. Only the enabled seed-18000 run completed both cycles (895.488 s). The other five reached the cutoff. Every observed loaded crossing used BYPASS, including crossings made before an unfinished delivery. All six runs recorded zero pallet contacts and zero interventions. The disabled seed-18002 run recorded one robot contact.

Across the enabled runs, none of the 31 logged decisions on known routes selected a path with lower predicted delay than its baseline. The enabled controller spent less time in reported local clearance waits on each seed, but the runs reached different mission phases and had different exposure to pedestrians. The observed workload difference cannot be attributed specifically to learned delay selecting a different corridor. With just one paired run per seed and five timeouts, a comparison of mean successful mission times would be misleading.

The [summary CSV](summary.csv) contains one row per attempt. The [archive](runs.zip) retains the observer outcome, facility event stream, camera availability and available planner diagnostics for each setting. Each folder name gives the seed and switch value. From the submission root, run `python docs/evaluation/evidence/traffic/summarize.py` to print the CSV using the Python standard library.

- **Completion and time.** Receipts count delivered orders. A successful observer result requires the specified workload, return to parking and contact checks. Elapsed time ends at the observer's terminal state or cutoff. An early stop can produce a short time with fewer deliveries.
- **Waiting.** Planner wait measures time in “Waiting for clearance”. Local wait measures “Waiting for local clearance”. Camera wait is the subset of local wait explicitly attributed to a camera-confirmed person. Each state lasts until its next logged transition or the end of the run. Braking, stationary planning and LiDAR-only stops can also affect mission time.
- **Routes and assistance.** Each northbound loaded crossing is labelled with its order and nearest opening at the divider. Contacts count robot and pallet episodes separately. Interventions count actor relocations, robot resets and spill rescues. The enabled planner additionally logs decisions on known routes. The CSV counts occasions where its selected path differed from the baseline and had a lower predicted delay. Replans can count more than once for the same order.

## Repeat the six runs

Check out the revision above and install the dependencies as described in the [evidence guide](../README.md). From the repository root in PowerShell, run the following. The runner prints the private folder for each attempt, including failures.

```powershell
foreach ($seed in 18000, 18001, 18002) {
    foreach ($learning in 0, 1) {
        $env:G18_ADAPTIVE_TRAFFIC = "$learning"
        python webots/tools/smoke_autonomy.py --world demo_adaptive_traffic --deliveries 2 --seconds 1000 --seed $seed
    }
}
Remove-Item Env:G18_ADAPTIVE_TRAFFIC
```
