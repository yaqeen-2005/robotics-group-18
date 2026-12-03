"""Register the dedicated traffic-learning world; never change shared controllers."""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
NAME = 'demo_adaptive_traffic'
OLD_SPEC = {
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


# Both routes remain open. Their approach-to-approach lengths differ by
# only 1.5 m on the offline inflated grid, rather than 10.5 m.
BALANCED_SPEC = dict(OLD_SPEC,
    title='Adaptive traffic learning laboratory - balanced routes',
    feed_x=-5.2,
    docks=[{'id': 'D01', 'name': 'Returns', 'at': [-5.2, 6.2], 'entry': 1}],
    parking=[-0.4, -6.6],
    crossings=[
        {'id': 'SHORT', 'x': -4.0, 'w': 3.6, 'mode': 'open'},
        {'id': 'BYPASS', 'x': 0.4, 'w': 3.6, 'mode': 'open'},
    ],
    people=[
        {'id': 'WRK_1', 'start': [-4.0, -0.4], 'zone': [-5.0, -3.0, -1.9, 1.9], 'speed': .42},
        {'id': 'WRK_2', 'start': [-4.1, -3.3], 'zone': [-5.1, -2.9, -4.4, -2.0], 'speed': .38},
        {'id': 'WRK_3', 'start': [-4.1, 3.3], 'zone': [-5.1, -2.9, 2.0, 4.5], 'speed': .45},
    ],
)


# Keep the quiet route genuinely longer: 14 m versus 17 m on the
# offline standard-cargo clearance grid. Only the bypass entrance moves.
FINAL_SPEC = dict(BALANCED_SPEC,
    title='Adaptive traffic learning laboratory - longer quiet bypass',
    crossings=[BALANCED_SPEC['crossings'][0].copy(),
               dict(BALANCED_SPEC['crossings'][1], x=1.15)],
)


# Extended laboratory: two long separated corridors and traffic only on the short side.
EXTENDED_SPEC = dict(FINAL_SPEC,
    title='Adaptive traffic learning laboratory - extended corridors',
    hall=[40, 40], lanes_y=[-15.0], feed_x=-11.0,
    docks=[{'id': 'D01', 'name': 'Returns', 'at': [-11.0, 15.0], 'entry': 1}],
    parking=[-3.0, -16.0],
    crossings=[
        {'id': 'SHORT', 'x': -8.0, 'w': 3.6, 'mode': 'open'},
        {'id': 'BYPASS', 'x': -3.0, 'w': 4.0, 'mode': 'open'},
    ],
    partitions=[{'id': 'ROUTE_DIVIDER', 'axis': 'y', 'at': -5.5, 'span': [-10.5, 10.5]}],
    people=[
        {'id': f'WRK_{i}', 'start': [-8.0, (a+b)/2],
         'zone': [-9.25, -6.75, a, b], 'speed': .42}
        for i, (a,b) in enumerate([(-10.,-6.6),(-6.,-2.4),(-1.8,1.8),(2.4,6.),(6.6,10.)],1)
    ],
)


# Previous station positions.
WALL_SPEC = dict(EXTENDED_SPEC,
    lanes_y=[-16.5], feed_x=-13.25,
    docks=[dict(EXTENDED_SPEC['docks'][0], at=[-13.25, 16.5])],
)

# Keep the same hall, passages, worker zones, parking and station y coordinates.
# P01 has a rear conveyor, so its centre cannot share D01's x coordinate.
SPEC = dict(WALL_SPEC, feed_x=-16.2,
            docks=[dict(WALL_SPEC['docks'][0], at=[-18.45, 16.5])])


def generate_world():
    from build_final_world import build
    return build()


def main():
    path = ROOT / 'config/demonstrations.json'
    configs = json.loads(path.read_text(encoding='utf-8'))
    prior = configs.get(NAME)
    if prior not in (None, OLD_SPEC, BALANCED_SPEC, FINAL_SPEC, EXTENDED_SPEC, WALL_SPEC, SPEC):
        raise SystemExit(f'{NAME} has custom settings; review before updating. No files written.')
    # Use the local repository's world generator to retain its current interfaces.
    from build_final_world import build
    from layout import DEMONSTRATIONS, use_compact_layout
    DEMONSTRATIONS[NAME] = SPEC
    use_compact_layout(NAME)
    world_text = generate_world()
    target = ROOT / 'worlds' / (NAME + '.wbt')
    configs[NAME] = SPEC
    # Build succeeded before either file is touched.
    path.write_text(json.dumps(configs, indent=2) + '\n', encoding='utf-8')
    target.write_bytes(world_text.encode('utf-8'))
    print(f'Updated {NAME} configuration and {target}. No shared controllers changed.')


if __name__ == '__main__':
    main()
