# Running the pallet robot

Start in the repository root on Windows. Install Webots R2025a and use the Python interpreter selected in Webots to run `python -m pip install -r webots/requirements.txt`. Open `webots/worlds/compact_evaluation.wbt`, press Play, click the 3D view and press **B** for automatic delivery. Use the [world catalogue](worlds-and-demonstrations.md) to choose another scenario.

## Driving the robot

| Key | What it does |
| --- | --- |
| W | Forward |
| S | Backwards |
| A | Turn left |
| D | Turn right |
| Space | Stop |
| U | Lift up |
| J | Lift down |
| R | Show lift position in the console |

Hold the movement or lift keys with the 3D view focused. Release U/J to hold the measured lift height. The controller requires zero drive command and 0.4 simulated seconds of stationary wheel feedback before lifting. Wheel feedback can read zero while the chassis slides.

## Picking up a pallet

1. Lower the lift with J.
2. Drive underneath the pallet and stop.
3. Wait half a second, then hold U until the pallet is lifted off its stand.
4. Reverse out carefully and drive to the delivery stand.
5. Stop, wait and lower the pallet with J.
6. Reverse out once the pallet is resting on the stand.

In the final warehouse, follow the order board and matching coloured pickup and delivery locations. A successful delivery shows DELIVERED after you reverse away.

## Extra controls in the integration world

| Key | What it does |
| --- | --- |
| 1 / 2 / 3 | Report or unreport spills |
| 4 / 5 / 6 | Add or remove spills |
| T | Pause or resume moving people and forklift |
| N | Turn random spill changes on or off |
| G / H | Open or close narrow / wide gate |
| B | Close wide gate for 20 simulation seconds |
| F | Change pallet load type |
| O | Request a pallet |

Tap these keys rather than holding them.

## Extra controls in the final warehouse

- 1 / 2 / 3 – focus on pickup lanes and destinations.
- V – change camera view.
- I, then H – select an active spill and report or unreport it (before cleanup starts).

## If something isn't working

- Robot not moving? Check that Play is pressed and click inside the simulation.
- Lift not moving? Stop driving first and wait half a second.
- Python error? Check Python is installed and selected in Webots preferences.
- Missing models? Make sure you downloaded the whole repo.
- Dropped a pallet or messed up the warehouse? Reload the world without saving changes.

## Windows quick start (tested with Webots R2025a)

Open Command Prompt (CMD) in the repository root, the folder containing the top-level `README.md`. Install the dependencies once using the Python environment you will use for the viewer and operator console.

```bat
python -m pip install -r webots\requirements.txt
```

1. In Webots, open `webots/worlds/demo_spill.wbt`, press **Play**, click the 3D view and press **M** with automatic delivery (**B**) off.
2. In a separate CMD window, paste the complete command printed after `[Operator] Console:` in the Webots log. This opens the `warehouse>` prompt. Keep Webots playing while sending commands. Each restart prints a new session path.
3. After the first survey snapshot, paste the command after `[Operator] Map viewer:` into a **second CMD window** to see the live map. Commands copied by the viewer are complete shell commands; run them in a spare CMD. If using a virtual environment, activate it in each CMD window first.
4. At `warehouse>`, type `status`. Once it lists both `P01` and `D01`, type `finish` if the survey is still running. If a station is missing, use **Copy Find Station Command** in the viewer to search near a point you select.
5. Click the Webots 3D view and press **T**. Back at `warehouse>`, type `P01 to D01` when the pickup has a ready pallet. The robot delivers it and returns to its starting bay.

## Choose a mode

| Key | Action |
| --- | --- |
| **B** | Toggle original automatic deliveries. The robot selects ready orders. |
| **M** | Start a LiDAR survey and discover station markers. |
| **T** | Enter operator transport once a survey exists. Type a route in the operator console. |
| **Esc** | Return to mode selection when no transport is active. The `menu` command does the same. |

### Find stations and inspect the survey

1. With **B** off, press **M**. The robot scans reachable areas and records stations when their paired markers are visible consistently.
2. After the first snapshot, copy the **Map viewer** command printed in Webots. The viewer refreshes the same survey while it is open. Orange **Spills** show reported keep-out areas. Gray cells are unknown or filtered.
3. To survey a particular area, choose **Copy Explore Command**, then click on the map. To look for a particular station, use **Copy Find Station Command**, pick the area, and enter the station ID. Paste the copied command in a terminal.
4. Use `finish` to keep the current survey. If an area cannot be reached, the robot stops and saves what it observed. The viewer also supports saving offline station edits to a separate file. Operator transport uses the stations discovered by the robot.

### Dispatch and park

1. Press **T** and enter a route, or copy one using **Copy Transport Command**. For example, use `P01 to D03` in `compact_evaluation` or `P01 to D01` in `demo_spill`. Both station IDs must be discovered and the pickup must have a ready pallet.
2. The robot approaches the pickup, aligns with the low markers, lifts the pallet and delivers it. It waits for the facility to confirm seating. It then returns to its starting bay and aligns to the saved starting heading.
3. To run a second order in the same session, wait for the robot to park and for the next pallet to become ready. Send a second route using the same operator console. `A to A` selects the first pickup lane and that pallet's assigned destination.

## Common commands

Type these at the `warehouse>` prompt. The map viewer copies complete terminal commands for the current session.

| Command | Action |
| --- | --- |
| `status` | Show the current mode, status message and detected station IDs. |
| `map` | Start an automatic survey, equivalent to **M**. |
| `explore -5.1 -5.4` | Survey the area around the point in map metres. |
| `find P01 -5.1 -5.4` | Search near the point for a specific marker ID. |
| `finish` | End the survey and save current observations. |
| `transport` | Enter transport mode, equivalent to **T**. |
| `P01 to D01` | Dispatch an observed pickup to an observed drop-off. |
| `A to A` | Dispatch the first pickup lane to its assigned destination. |
| `door -3.9 0` | Mark a doorway for the current task. Within 2.5 m of the point the robot waits once for 10 simulated seconds, then replans. **Mark Door** copies this command from the map. |
| `wait-door` | Pause travel for 10 simulated seconds and retry the same task. |
| `wait-door G03` | Wait up to 30 simulated seconds for the named gate to open. Lookup gate IDs in the active world. |
| `cancel` | Stop the active survey or transport. A carried pallet stays on the stopped robot. |
| `menu` | Return to mode selection after the current transport completes or is cancelled. |
| `exit` | Close the terminal prompt. The active Webots session continues. |

Door hints do not open a gate or mark the obstacle free. The robot keeps its normal safety checks. If it cannot find a route, it stops with the task retained so the operator can retry or cancel.

## Read the output

- `survey.json` contains the occupancy grid, observed station poses, reported spills, the starting parking pose and the latest estimated robot pose.
- `motion.csv` tracks the estimated pose, task phase and requested motion.
- The warehouse `events.jsonl` records the actual pickup and delivery events, traffic and spill recovery. A separate Webots test observer can also record physical contacts.
- LiDAR and odometry build the survey. Webots Recognition supplies visible station IDs and camera-relative measurements. The robot transforms those measurements into its survey frame. Human detections use YOLO on the simulated RGB camera.

## Inspect a saved run

From the repository root, use `python webots/tools/map_view_editor.py PATH_TO_SURVEY_JSON` to open a saved survey. The viewer can read motion, perception and encounter data beside the survey. Station edits are saved to `offline_stations.json`. For a running mission use the exact session-specific console and viewer commands Webots prints.

If the Python controller fails at startup, check which interpreter Webots uses. Its controller module comes with Webots. Keep the whole repository together so the controller can resolve sibling navigation code, models and textures.
