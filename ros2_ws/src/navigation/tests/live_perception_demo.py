"""Live unknown-map demo with mocked range sensing and temporal human risk."""
import argparse
import json
from collections import deque
from math import ceil, exp, hypot
from pathlib import Path
from uuid import uuid4

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.colors import ListedColormap
import numpy as np

from common.cell_attributes import CellAttributeMap, CONFIDENCE, DOOR_BELIEF, HUMAN_PROBABILITY, OBSERVATION_COUNT, SWITCH_COUNT
from common.event_attributes import apply_new_events
from common.event_store import EventStore
from common.human_activity_report import export_human_encounter_regions
from common.door_confirmation import confirm_temporal_doors
from common.inflate_map import inflate_map
from common.map_initialization import initialize_unknown_map
from common.map_io import load_text_map
from common.temporal_traversability import TemporalTraversabilityLayer
from exploration.frontier_explorer import FrontierExplorer
from ml.door_belief import DoorPredictor
from ml.human_risk import HumanRiskPredictor, WINDOW
from tests.door_human_demo import DOOR_GROUPS, START, line_of_sight, make_map, people_at

CELL_METRES = 0.5
SENSOR_CELLS = 14
HUMAN_CLEARANCE_CELLS = ceil((0.60 + 0.29 + 0.10) / CELL_METRES)
GOAL = (42, 18)  # One cell of wall clearance for the robot footprint.


def default_scenario():
    return {'truth': make_map(), 'start': START, 'goal': GOAL,
            'people': lambda tick: people_at(1, tick),
            'closed': lambda tick: (DOOR_GROUPS[(23, 'lower')] if 35 <= tick < 43 else set()) | (
                DOOR_GROUPS[(35, 'lower')] if 58 <= tick < 65 else set()),
            'cell_metres': CELL_METRES, 'name': 'live-demo'}


def map_file_scenario(path, cell_metres=0.5):
    """Use any MAP v1 occupancy map with S/G for an A-to-B sensor-mock run."""
    if cell_metres <= 0:
        raise ValueError('cell_metres must be positive')
    truth, start, goal = load_text_map(path)
    return {'truth': truth, 'start': start, 'goal': goal,
            'people': lambda tick: (), 'closed': lambda tick: set(),
            'cell_metres': cell_metres, 'name': 'map-file-demo'}


def export_path_trace(frames, start, output):
    """Save actual executed positions and planning modes for debugging."""
    rows = [{'tick': frame['tick'], 'stage': frame['stage'],
             'stage_index': frame['stage_index'], 'position': frame['position'],
             'active_goal': frame['active_goal'], 'mode': frame['mode'],
             'command_target': frame['command_target'],
             'known_cells': frame['known_cells']} for frame in frames]
    Path(output).parent.mkdir(parents=True, exist_ok=True)
    Path(output).write_text(json.dumps({'start': start, 'frames': rows}, indent=2) + '\n',
                            encoding='utf-8')
    return rows


def run_live(scenario=None, max_ticks=260, event_path='.runtime/live_perception_events.db',
             hotspot_path=None, mission=None):
    """Yield one frame after each sensor update and one checked navigation step."""
    scenario = scenario or default_scenario()
    truth = scenario['truth']
    start, goal = scenario['start'], scenario['goal']
    cell_metres = scenario['cell_metres']
    sensor_cells = int(7 / cell_metres)
    # Webots robot rectangle half-diagonal + person radius + explicit margin.
    clearance_cells = ceil((hypot(1.08, 0.92) / 2 + 0.36 + 0.10) / cell_metres)
    height, width = len(truth), len(truth[0])
    known, attributes = initialize_unknown_map(width, height)
    explorer = FrontierExplorer()
    position = start
    trail = [start]
    risk_model = HumanRiskPredictor()
    door_model = DoorPredictor()
    temporal = TemporalTraversabilityLayer(attributes)
    history = deque(maxlen=WINDOW)
    store = EventStore(event_path)
    map_id = scenario['name'] + '-' + uuid4().hex
    stages = mission or [{'kind': 'delivery', 'goal': goal}]
    stage_index = 0
    stage_start = 0
    completed_tasks = []
    for tick in range(max_ticks):
        stage = stages[stage_index]
        observed_truth = [row[:] for row in truth]
        closed = scenario['closed'](tick)
        for x, y in closed:
            observed_truth[y][x] = 100
        visible = set()
        for y in range(max(0, position[1] - sensor_cells), min(height, position[1] + sensor_cells + 1)):
            for x in range(max(0, position[0] - sensor_cells), min(width, position[0] + sensor_cells + 1)):
                distance = hypot(x - position[0], y - position[1])
                if distance <= sensor_cells and line_of_sight(observed_truth, position, (x, y)):
                    visible.add((x, y))
                    known[y][x] = observed_truth[y][x]
                    observation_confidence = 0.98 * exp(-0.5 * (distance / sensor_cells) ** 2)
                    old = attributes.values[y][x][CONFIDENCE]
                    attributes.values[y][x][CONFIDENCE] = 1 - (1 - old) * (1 - observation_confidence)

        people = scenario['people'](tick)
        dynamic_obstacle_hits = [point for point in people if point in visible]
        camera_people = [point for point in dynamic_obstacle_hits
                         if 1.5 <= hypot(point[0] - position[0], point[1] - position[1]) * cell_metres <= 4]
        for point in camera_people:
            store.record_human_detection('demo-robot', 'live-demo', map_id, point,
                                         distance=hypot(point[0] - position[0], point[1] - position[1]) * cell_metres)
        apply_new_events(store, attributes, map_id, consumer='live_demo')
        nearest = min(dynamic_obstacle_hits, key=lambda point: hypot(point[0] - position[0], point[1] - position[1]),
                      default=None)
        range_metres = hypot(nearest[0] - position[0], nearest[1] - position[1]) * cell_metres if nearest else 7
        history.append((float(bool(camera_people)), float(nearest is not None),
                        min(range_metres / 7, 1), float(1.5 <= range_metres <= 4)))
        risk = 0.0
        if len(history) == WINDOW:
            risk = risk_model.predict(np.asarray(history, dtype=np.float32).T)
        if camera_people and risk >= 0.5:
            for x, y in camera_people:
                attributes.values[y][x][HUMAN_PROBABILITY] = max(
                    attributes.values[y][x][HUMAN_PROBABILITY], risk)

        temporal.update(tick * 0.5, {point: known[point[1]][point[0]] >= 50
                                     for point in visible})
        candidates = [point for point in visible
                      if len(attributes.values[point[1]][point[0]]) > OBSERVATION_COUNT
                      and attributes.values[point[1]][point[0]][OBSERVATION_COUNT] >= 6
                      and attributes.values[point[1]][point[0]][SWITCH_COUNT] > 0]
        if candidates and tick % 6 == 0:
            temporal.predict(door_model, candidates)
        confirmed_doors = confirm_temporal_doors(known, attributes, candidates)

        planning = [row[:] for row in known]
        planning, _ = inflate_map(planning, inflation_cells=max(1, int(0.75 / cell_metres)),
                                  protected_points={position})
        for px, py in dynamic_obstacle_hits:
            for y in range(max(0, py - clearance_cells), min(height, py + clearance_cells + 1)):
                for x in range(max(0, px - clearance_cells), min(width, px + clearance_cells + 1)):
                    if hypot(x - px, y - py) <= clearance_cells and (x, y) != position:
                        planning[y][x] = 100
        explorer.update_map(planning, attributes)
        explorer.update_position(position)
        active_goal = stage['goal'] if stage['kind'] == 'delivery' else None
        move = explorer.next_move(active_goal)
        if move is not None:
            target = move['target']
            if (planning[target[1]][target[0]] < 50
                    and all(hypot(target[0] - px, target[1] - py) > clearance_cells
                            for px, py in dynamic_obstacle_hits)):
                position = target
            if position != trail[-1]:
                trail.append(position)
        known_cells = sum(value != -1 for row in known for value in row)
        completed = (position == active_goal if stage['kind'] == 'delivery' else
                     tick - stage_start + 1 >= stage['max_ticks'] or
                     known_cells >= stage.get('known_cells', width * height))
        yield {'tick': tick, 'position': position, 'map': [row[:] for row in known],
               'mode': move['mode'] if move else 'stop',
               'command_target': move['target'] if move else None,
               'stage': stage['kind'], 'stage_index': stage_index,
               'active_goal': active_goal,
               'completed_tasks': completed_tasks + ([stage_index] if completed else []),
               'people': people, 'risk': risk, 'camera_people': len(camera_people),
               'camera_people_cells': camera_people, 'lidar_obstacle_cells':
               [point for point in dynamic_obstacle_hits if point not in camera_people],
               'known_cells': known_cells,
               'trail': list(trail),
               'detected_doors': sorted(confirmed_doors),
               'open_doors': sorted(point for point in confirmed_doors if known[point[1]][point[0]] < 50),
               'closed_doors': sorted(point for point in confirmed_doors if known[point[1]][point[0]] >= 50),
               'door_candidates': len(candidates),
               'max_door_belief': max((attributes.values[y][x][DOOR_BELIEF]
                                       for x, y in candidates), default=0)}
        if completed:
            completed_tasks.append(stage_index)
            stage_index += 1
            stage_start = tick + 1
            if stage_index == len(stages):
                break
    if hotspot_path is not None:
        export_human_encounter_regions(store.read_events(), known, attributes,
                                       map_id, hotspot_path)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--save-gif', help='save the live simulation as an animated GIF')
    parser.add_argument('--webots-layout', action='store_true',
                        help='use a crop rasterised from the Webots final warehouse layout')
    parser.add_argument('--complex-mission', action='store_true',
                        help='explore a larger map, then complete four delivery targets')
    parser.add_argument('--map', help='run a new MAP v1 file with S and G')
    parser.add_argument('--export-path', help='save every executed position and planning mode as JSON')
    parser.add_argument('--cell-metres', type=float, default=0.5,
                        help='cell size for --map, in metres')
    args = parser.parse_args()
    if sum(bool(value) for value in (args.webots_layout, args.complex_mission, args.map)) > 1:
        parser.error('--webots-layout, --complex-mission and --map are mutually exclusive')
    mission = None
    if args.complex_mission:
        from tests.complex_mission_scenario import build_complex_mission
        scenario, mission = build_complex_mission()
    elif args.map:
        scenario = map_file_scenario(args.map, args.cell_metres)
    elif args.webots_layout:
        from tests.webots_layout_scenario import build_webots_scenario
        scenario = build_webots_scenario()
    else:
        scenario = default_scenario()
    fig, axis = plt.subplots(figsize=(12, 7))
    colors = ListedColormap(['#9aa8ae', '#f4f2ed', '#17252b'])
    image = axis.imshow(np.zeros(np.asarray(scenario['truth']).shape), vmin=0, vmax=2, cmap=colors)
    travelled, = axis.plot([], [], color='#22a86e', linewidth=2.5)
    robot, = axis.plot([], [], 'bo', markersize=10)
    true_people = axis.scatter([], [], c='#909090', s=65)
    camera_people = axis.scatter([], [], c='#e34545', s=65)
    lidar_obstacles = axis.scatter([], [], c='#17252b', s=65)
    open_doors = axis.scatter([], [], c='#e5a128', s=35, marker='s')
    closed_doors = axis.scatter([], [], c='#7345a8', s=35, marker='s')
    goals = [stage['goal'] for stage in mission if stage['kind'] == 'delivery'] if mission else [scenario['goal']]
    for index, goal in enumerate(goals, 1):
        axis.plot(goal[0], goal[1], 'g*', markersize=14)
        if mission:
            axis.text(goal[0] + 1, goal[1], str(index), color='#147c43', weight='bold')
    axis.set_title('Unknown-map navigation | gray: actual person | red: camera detection | black: LiDAR obstacle')

    def draw(frame):
        observed = np.asarray(frame['map'])
        image.set_data(np.where(observed == -1, 0, np.where(observed >= 50, 2, 1)))
        travelled.set_data([point[0] for point in frame['trail']],
                           [point[1] for point in frame['trail']])
        robot.set_data([frame['position'][0]], [frame['position'][1]])
        true_people.set_offsets(np.asarray(frame['people']).reshape(-1, 2))
        camera_people.set_offsets(np.asarray(frame['camera_people_cells']).reshape(-1, 2))
        lidar_obstacles.set_offsets(np.asarray(frame['lidar_obstacle_cells']).reshape(-1, 2))
        open_doors.set_offsets(np.asarray(frame['open_doors']).reshape(-1, 2))
        closed_doors.set_offsets(np.asarray(frame['closed_doors']).reshape(-1, 2))
        axis.set_xlabel(f"tick {frame['tick']} | task {frame['stage_index']} {frame['stage']} | "
                        f"known {frame['known_cells']} cells | camera people {frame['camera_people']}")
        return image, travelled, robot, true_people, camera_people, lidar_obstacles, open_doors, closed_doors

    def frames_for_animation():
        return run_live(scenario, max_ticks=650 if mission else 350,
                        hotspot_path='.runtime/' + scenario['name'] + '_hotspots.json',
                        mission=mission)

    if args.export_path:
        frames = list(frames_for_animation())
        export_path_trace(frames, scenario['start'], args.export_path)
        frame_source = frames
    else:
        frame_source = frames_for_animation
    animation = FuncAnimation(fig, draw,
                              frames=frame_source,
                              interval=100,
                              repeat=False, cache_frame_data=False)
    if args.save_gif:
        animation.save(args.save_gif, writer='pillow', fps=10)
        print(args.save_gif)
    else:
        plt.show()
    return animation


if __name__ == '__main__':
    main()
