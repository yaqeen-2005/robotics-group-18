# Group 18 – How to use Webots

Quick guide for everyone to get the robot running and test their own code.

## Getting started

1. Download and install [Webots R2025a](https://cyberbotics.com/) and Python 3 on Windows.
2. Get the latest version of our GitHub repo.
3. Open Webots and go to File > Open World.
4. Go into our repo, then `webots/worlds`, and open `warehouse.wbt`.
5. Press Play, wait about 10 simulation seconds and click inside the simulation window.

You don't need ROS 2, Gazebo or WSL for the current manual simulation. Keep the whole `webots` folder together.

## Which world should I use?

- `warehouse.wbt` – small warehouse for testing individual bits of code.
- `integration_test.wbt` – bigger warehouse with moving obstacles, spills and gates.
- `final_warehouse.wbt` – full warehouse for final testing.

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

Hold the movement or lift keys. Stop and wait about half a second before using the lift.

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

## Survey and operator transport

Tested on Windows with Webots R2025a. From the repository root, run `python -m pip install -r webots\requirements.txt` in Command Prompt (CMD). Follow the [Windows quick start](webots/OPERATOR_GUIDE.md#windows-quick-start-tested-with-webots-r2025a) to open the operator prompt and live map in separate CMD windows and dispatch your first delivery.

Open `compact_evaluation.wbt` or `demo_spill.wbt` and press Play. `B` starts or stops the original
automatic warehouse deliveries. To use the operator workflow, keep `B` off.

1. Press `M` to start the LiDAR survey and discover station markers. Copy the
   printed `Map viewer` command from the Webots console into a terminal. The
   viewer follows the same survey while it is open. It needs the dependencies
   listed at the top of `webots/tools/map_view_editor.py`.
2. To continue surveying, use **Copy Explore Command** and click an area. Use
   **Copy Find Station Command** to look for a specific marker ID near the
   clicked area. Paste the copied command in a new terminal. Use `finish` in
   the operator console to save an unfinished survey before transport.
3. Press `T` and use the printed `Console` command to open the interactive
   prompt. Enter `P01 to D03` or copy a transport command in the viewer. Both
   stations must have been observed and the pickup must have a ready pallet.
   `A to A` means take the first pickup lane's ready pallet to its assigned
   drop-off station.
4. During transport, select **Mark Door** and click a doorway. Paste the copied
   `door X Y` command. The robot waits once when it is within 2.5 m, then
   replans with its sensor map and normal obstacle checks. `wait-door` waits
   immediately, and `wait-door G03` waits for a named gate with a time limit. `cancel`
   stops the task and leaves any carried pallet in place. Use `menu` or Esc to
   return to mode selection when no transport is active.

The survey stores the observed station poses in `survey.json`. The robot uses
LiDAR and wheel odometry in the map frame. Webots Recognition supplies a
visible marker's ID and camera-relative geometry. The simulator still
confirms physical pickup and seating.

## Where is the code?

- `webots/controllers/pallet_robot/` – robot control code.
- `webots/protos/PalletRobot.proto` – robot model, wheels, sensors and lift.
- `webots/worlds/` – warehouse maps.

Work on your own Git branch so we don't overwrite each other's changes.

## If something isn't working

- Robot not moving? Check that Play is pressed and click inside the simulation.
- Lift not moving? Stop driving first and wait half a second.
- Python error? Check Python is installed and selected in Webots preferences.
- Missing models? Make sure you downloaded the whole repo.
- Dropped a pallet or messed up the warehouse? Reload the world without saving changes.

These instructions cover manual testing. For autonomous operation, open the [final warehouse guide](webots/FINAL_WAREHOUSE.md).
