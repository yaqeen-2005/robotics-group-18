import json
import tempfile
import unittest
from math import hypot
from pathlib import Path

from common.map_initialization import initialize_unknown_map
from tests.live_perception_demo import map_file_scenario, run_live
from tests.webots_layout_scenario import MIN_X, MIN_Y, build_webots_scenario
from layout import fixtures, segment_distance


class WebotsLayoutDemoTest(unittest.TestCase):
    def test_new_map_file_runs_from_start_to_goal(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'new_map.txt'
            path.write_text('MAP v1 7 7\n' +
                            '#######' + '#.....#' + '#.S...#' + '#.....#' +
                            '#...G.#' + '#.....#' + '#######' + '\n')
            scenario = map_file_scenario(path)
            frames = list(run_live(scenario, max_ticks=30,
                                   event_path=Path(directory) / 'events.db'))
        self.assertEqual(frames[-1]['position'], scenario['goal'])
        self.assertLess(frames[0]['known_cells'], 49)

    def test_empty_map_initialization_is_independent(self):
        grid, attributes = initialize_unknown_map(3, 2)
        self.assertEqual(grid, [[-1] * 3, [-1] * 3])
        grid[0][0] = 0
        attributes.values[0][0][0] = 1
        self.assertEqual(grid[1][0], -1)
        self.assertEqual(attributes.values[1][0][0], 0)

    def test_webots_layout_route_and_hotspot_export(self):
        scenario = build_webots_scenario()
        with tempfile.TemporaryDirectory() as directory:
            frames = list(run_live(scenario, max_ticks=350,
                                   event_path=Path(directory) / 'events.db',
                                   hotspot_path=Path(directory) / 'hotspots.json'))
            report = json.loads((Path(directory) / 'hotspots.json').read_text())
        self.assertEqual(frames[-1]['position'], scenario['goal'])
        self.assertLess(frames[0]['known_cells'], len(scenario['truth']) * len(scenario['truth'][0]))
        self.assertTrue(any(frame['open_doors'] for frame in frames))
        self.assertTrue(any(frame['closed_doors'] for frame in frames))
        self.assertTrue(report['regions'])
        objects = fixtures()
        for before, after in zip(frames, frames[1:]):
            start = (before['position'][0] + MIN_X, before['position'][1] + MIN_Y)
            end = (after['position'][0] + MIN_X, after['position'][1] + MIN_Y)
            self.assertFalse(any(item.intersects(start, end, 0.75) for item in objects))
            self.assertTrue(all(segment_distance(person, before['position'], after['position']) > 1.17
                                for person in after['people']))
        for frame in frames:
            x, y = frame['position']
            self.assertLess(scenario['truth'][y][x], 50)
            self.assertNotIn((x, y), scenario['closed'](frame['tick']))
            self.assertTrue(all(hypot(x - px, y - py) * scenario['cell_metres'] > 1.17
                                for px, py in frame['people']))


if __name__ == '__main__':
    unittest.main()
