import tempfile
import unittest
from math import hypot
from pathlib import Path

from tests.complex_mission_scenario import build_complex_mission
from tests.live_perception_demo import export_path_trace, run_live


class ComplexMissionTest(unittest.TestCase):
    def test_explore_then_four_deliveries_through_three_walls(self):
        scenario, mission = build_complex_mission()
        with tempfile.TemporaryDirectory() as directory:
            frames = list(run_live(scenario, max_ticks=650, mission=mission,
                                   event_path=Path(directory) / 'events.db'))
            rows = export_path_trace(frames, scenario['start'], Path(directory) / 'path.json')
            self.assertTrue((Path(directory) / 'path.json').exists())
            self.assertEqual(rows[-1]['position'], scenario['goal'])
        positions = [frame['position'] for frame in frames]
        self.assertEqual(frames[-1]['completed_tasks'], list(range(len(mission))))
        self.assertEqual(frames[0]['stage'], 'explore')
        explored = [frame for frame in frames if frame['stage_index'] == 0]
        self.assertGreaterEqual(explored[-1]['known_cells'], mission[0]['known_cells'])
        self.assertEqual({wall for (wall, _), cells in scenario['doors'].items()
                          if any(position in cells for position in positions)}, {22, 43, 64})
        self.assertTrue(any(position in scenario['doors'][(22, 'middle')]
                            for position in positions))
        self.assertTrue(any(position in scenario['doors'][(64, 'middle')]
                            for position in positions))
        self.assertTrue(any(frame['open_doors'] for frame in frames))
        self.assertTrue(any(frame['closed_doors'] for frame in frames))
        self.assertFalse(any(positions[index - 1] == positions[index + 1] != positions[index]
                             and positions[index] == positions[index + 2]
                             for index in range(1, len(positions) - 2)))
        for frame in frames:
            x, y = frame['position']
            self.assertLess(scenario['truth'][y][x], 50)
            self.assertNotIn((x, y), scenario['closed'](frame['tick']))
            self.assertTrue(all(hypot(x - px, y - py) * scenario['cell_metres'] > 1.17
                                for px, py in frame['people']))


if __name__ == '__main__':
    unittest.main()
