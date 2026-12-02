"""Register the dedicated traffic-learning world; never change shared controllers."""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
NAME = 'demo_adaptive_traffic'
SPEC = {
    'title': 'Adaptive traffic learning laboratory',
    'hall': [24, 18],
    'lanes_y': [-5.4],
    'feed_x': -8.2,
    'docks': [{'id': 'D01', 'name': 'Returns', 'at': [-7, 6.2], 'entry': 1}],
    'parking': [-3.9, -6.6],
    'crossings': [
        {'id': 'SHORT', 'x': -3.9, 'w': 3.6, 'mode': 'open'},
        {'id': 'BYPASS', 'x': 2.0, 'w': 3.6, 'mode': 'open'},
    ],
    'sequence': ['standard'] * 8,
    'people': [
        {'id': 'WRK_1', 'start': [-3.9, -1.4], 'zone': [-5.0, -2.8, -3.0, 3.0], 'speed': .65},
        {'id': 'WRK_2', 'start': [-5.2, -2.8], 'zone': [-6.1, -1.9, -3.8, -1.2], 'speed': .72},
    ],
    'trucks': [], 'spills': [], 'partitions': [], 'furniture': [],
}


def main():
    path = ROOT / 'config/demonstrations.json'
    configs = json.loads(path.read_text(encoding='utf-8'))
    if NAME in configs:
        if configs[NAME] != SPEC:
            raise SystemExit(f'{NAME} already exists with different settings; review manually.')
        print(f'{NAME} already registered; no changes.')
        return
    if not (ROOT / 'worlds' / (NAME + '.wbt')).is_file():
        raise SystemExit('Copy the supplied world into webots/worlds first.')
    configs[NAME] = SPEC
    path.write_text(json.dumps(configs, indent=2) + '\n', encoding='utf-8')
    print(f'Registered {NAME} in {path}. No shared controller files changed.')


if __name__ == '__main__':
    main()
