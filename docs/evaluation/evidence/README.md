# Evidence for the warehouse comparisons

For the six closed-loop pedestrian trials discussed on page 4, see the [matched traffic experiment](traffic/README.md). It includes both planner settings, all three seeds, the cutoff outcomes and the facility and planner logs.

Page 3 of the [technical report](../../Group_18_Technical_Report.pdf) compares three clearance policies in Table II and two fragile-load policies in the following discussion. The five links below open the original Webots observer outputs. The [metrics CSV](summary.csv) gives one row per run at evaluator precision. The five-order handling maze in Table III is a separate experiment.

All five runs used Webots R2025a, [experiment revision e9809e6](https://github.com/yaqeen-2005/robotics-group-18/tree/e9809e6a150ac0ac5799184e424d802df7eac955), seed 18000, a blank robot map and one P01–D01 delivery in `compact_control.wbt`. G02 is the 2.12 m shortcut and G03 the 4.4 m bypass. Both gates began open. Each time includes the return to parking. All five deliveries finished with zero recorded robot contacts, pallet contacts or interventions.

| Original observer output | Pallet | Gate, empty → loaded | Route criterion | Mission (s) | Distance (m) | Loaded p95 absolute acceleration (m/s²) |
|---|---|---|---|---:|---:|---:|
| [Clearance · Fixed](clearance-fixed/trial.json) | Standard | G03 → G03 | Met | 415.744 | 67.095 | 0.150 |
| [Clearance · Geometry](clearance-geometry/trial.json) | Standard | G02 → G03 | Missed | 337.664 | 48.543 | 0.150 |
| [Clearance · Full](clearance-full/trial.json) | Standard | G02 → G03 | Missed | 208.832 | 48.323 | 0.300 |
| [Handling · Uniform](handling-uniform/trial.json) | Fragile | G02 → G03 | — | 211.328 | 48.432 | 0.300 |
| [Handling · Full](handling-full/trial.json) | Fragile | G02 → G03 | — | 273.472 | 49.038 | 0.150 |

**Clearance.** Fixed used the maximum envelope and was expected to take G03 loaded. Geometry and Full were expected to use G02 with the standard pallet. Both used G02 empty and G03 loaded. In those two JSON files, `delivered: 1` and the parking reason record mission completion, while `checks.loaded_crossing: false` explains the overall `passed: false`. The archive includes the final Full occupancy survey used to discuss G02 clearance on page 3. That snapshot was taken after route selection.

**Fragile handling.** Both modes used the same pallet and loaded gate. Full reduced peak loaded speed from 0.45 to 0.25 m/s, peak turn rate from 0.36 to 0.18 rad/s and p95 absolute encoder acceleration from 0.30 to 0.15 m/s². It took 62.144 simulated seconds longer and travelled 0.606 m farther. The observer checked loaded motion and limits. The dash indicates that handling had no prescribed gate criterion. These measurements describe wheel motion for one matched job. Cargo damage was outside the simulation.

## Recalculate the published numbers without Webots

The [evaluator inputs](evaluator-inputs.zip) contain the original `trial.json`, `motion.csv`, `ground_truth.csv` and `events.jsonl` for each row, in the directory structure expected by the [project evaluator](../../../webots/tools/evaluate_mission.py). The summary takes gates, contacts, intervention counts and elapsed simulation time from the observer. Parking comes from its terminal reason. Distance is summed from sampled ground truth during autonomous operation, with checkpoint jumps excluded. Loaded peaks and the nearest-rank 95th percentile use encoder samples labelled `Travel to delivery`.

From the submission repository root in PowerShell, run these commands with Python. The evaluator uses the standard library.

```powershell
Expand-Archive docs/evaluation/evidence/evaluator-inputs.zip .runtime/report-inputs -Force
$runs = (Get-ChildItem .runtime/report-inputs -Directory).FullName
python webots/tools/evaluate_mission.py $runs
```

For each entry, compare `travel_m` with `distance_m` in the CSV and `loaded_orders.ORDER_0001` with its loaded motion columns. The archived controllers, configuration, robot models and observer world were checked against the experiment checkout, allowing for Windows line endings and the harness's usual observer substitution.

To check the clearance explanation, open the Full run's `survey.json` under `clearance-full/results/missions/`. The planner takes the Euclidean distance transform of cells with value zero, then multiplies by the 0.16 m cell size. On the row centred at y = 0.08 m, the maximum across G02 (x = −3.90 ± 1.06 m) is 0.960 m. Applying the planner's radius plus half a cell diagonal gives thresholds of 0.894 m empty and 0.984 m loaded. [Grid and mask calculation](../../../webots/controllers/pallet_robot/mission_map.py) · [Cargo radius calculation](../../../ros2_ws/src/navigation/common/clearance.py)

## Repeat a simulation from the published code

On Windows with Webots R2025a installed, start in a new directory and run the following in PowerShell. The virtual environment keeps the harness and Webots Python controllers on the same interpreter.

```powershell
git clone https://github.com/yaqeen-2005/robotics-group-18.git warehouse-reproduction
Set-Location warehouse-reproduction
git checkout --detach e9809e6a150ac0ac5799184e424d802df7eac955
python -m venv .venv
$env:PATH = (Resolve-Path .venv/Scripts).Path + ";" + $env:PATH
python -m pip install -r webots/requirements.txt
```

Each command starts one fresh run. Limits are in simulated seconds. The original Geometry and Full clearance outcomes give exit code 1 because the runner enforces the route criterion. The runner still writes their results.

```powershell
python webots/tools/smoke_autonomy.py --compact clearance --profile standard --mode fixed    --seed 18000 --dock D01 --seconds 600
python webots/tools/smoke_autonomy.py --compact clearance --profile standard --mode geometry --seed 18000 --dock D01 --seconds 600
python webots/tools/smoke_autonomy.py --compact clearance --profile standard --mode full     --seed 18000 --dock D01 --seconds 600
python webots/tools/smoke_autonomy.py --compact handling  --profile fragile  --mode uniform  --seed 18000 --dock D01 --seconds 650
python webots/tools/smoke_autonomy.py --compact handling  --profile fragile  --mode full     --seed 18000 --dock D01 --seconds 650
```

Pass the directory printed after `Trial:` to `python webots/tools/evaluate_mission.py` to compute metrics for a new run.

## Fresh-clone check and second dock, 5 December 2026

A fresh GitHub clone opened at [submission commit 7215ba9](https://github.com/yaqeen-2005/robotics-group-18/commit/7215ba9373276446ddf16b54da51be5b5260b2d0). We checked out the experiment revision above, created an isolated Python 3.13.1 environment on Windows and installed the repository requirements. `pip check` passed. We used the installed Webots R2025a and the camera detector was active in all three runs. The [resolved package versions](follow-up/requirements-resolved.txt) record the environment used for this check.

| New evaluator output | Purpose | Mission (s) | Distance (m) | Peak loaded speed (m/s) | Peak loaded turn (rad/s) | Loaded p95 absolute acceleration (m/s²) |
|---|---|---:|---:|---:|---:|---:|
| [D01 · Full](follow-up/d01-full.json) | Repeat the published setting | 273.472 | 49.038 | 0.250 | 0.180 | 0.149986 |
| [D02 · Uniform](follow-up/d02-uniform.json) | Second dock, standard motion limits | 190.144 | 46.613 | 0.450 | 0.360 | 0.299920 |
| [D02 · Full](follow-up/d02-full.json) | Second dock, fragile motion limits | 242.048 | 46.434 | 0.250 | 0.180 | 0.149982 |

The D01 rerun reproduced the original observer output, including both crossing timestamps. Mission time, distance and loaded motion metrics matched at evaluator precision. At D02, Full again halved p95 absolute encoder acceleration and added 51.904 simulated seconds. Every new attempt delivered and parked unaided, using G02 empty and G03 loaded. All recorded zero contacts. The D02 pair extends the comparison to one more destination at the same seed. There is one observation per policy at each dock, so the pairs do not estimate variability across seeds.

To repeat the D02 pair, use the two handling commands above with `--dock D02`. All other experimental arguments stay the same. The runner accepts `--port` for concurrent instances and `--record` to write the output directory to a text file. The default port was used for D01 and ports 1437 and 1438 for D02 Uniform and Full respectively. The [follow-up traces](follow-up/evaluator-inputs.zip) contain all three attempts, ready to extract and evaluate with the same commands as the originals.
