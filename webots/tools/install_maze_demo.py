"""Register and build one static maze using the existing demonstration framework."""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
NAME = 'demo_maze'
SPEC = {
    'title': 'Single delivery navigation maze',
    'hall': [24, 18],
    'lanes_y': [-5.5],
    'feed_x': -8.2,
    'docks': [{'id': 'D01', 'name': 'Maze receiving', 'at': [8.2, -5.5], 'entry': -1}],
    'parking': [-5.1, -7.2],
    'crossings': [],
    'sequence': ['standard'],
    'people': [], 'trucks': [], 'spills': [], 'furniture': [],
    'partitions': [
        {'id': 'maze_divider', 'axis': 'y', 'at': 3.2, 'span': [-9, 4.5]},
        {'id': 'maze_branch_a', 'axis': 'x', 'at': -3.5, 'span': [-4, 3.2]},
        {'id': 'maze_branch_b', 'axis': 'x', 'at': 0.5, 'span': [-4, 3.2]},
        {'id': 'maze_branch_c', 'axis': 'x', 'at': 4.5, 'span': [-4, 3.2]},
    ],
}


def main():
    config = ROOT / 'config' / 'demonstrations.json'
    world = ROOT / 'worlds' / (NAME + '.wbt')
    original = json.loads(config.read_text(encoding='utf-8'))
    if NAME in original and original[NAME] != SPEC:
        raise SystemExit('A different demo_maze configuration already exists; refusing to overwrite it.')

    # Use the production builder and shared geometry; never edit controller files.
    from build_final_world import build
    from layout import DEMONSTRATIONS, use_compact_layout
    DEMONSTRATIONS[NAME] = SPEC
    use_compact_layout(NAME)
    generated = build()
    if world.exists() and world.read_text(encoding='utf-8') != generated:
        raise SystemExit('Existing demo_maze.wbt differs from this repository builder; inspect before replacing it.')
    if NAME not in original:
        original[NAME] = SPEC
        config.write_text(json.dumps(original, indent=2) + '\n', encoding='utf-8')
    if not world.exists():
        world.write_bytes(generated.encode('utf-8'))
    print('Registered demo_maze; existing demonstration entries preserved.')
    print('World:', world)


if __name__ == '__main__':
    main()
