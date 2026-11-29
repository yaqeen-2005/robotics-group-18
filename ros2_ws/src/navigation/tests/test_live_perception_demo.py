import unittest
from math import hypot

from tests.door_human_demo import DOOR_GROUPS
from tests.live_perception_demo import GOAL, run_live


class LivePerceptionDemoTest(unittest.TestCase):
    def test_reveals_map_and_crosses_multiple_passages(self):
        frames = list(run_live())
        positions = [frame['position'] for frame in frames]
        crossed = sum(any(position in cells for position in positions)
                      for cells in DOOR_GROUPS.values())

        self.assertLess(frames[0]['known_cells'], frames[-1]['known_cells'])
        self.assertEqual(positions[-1], GOAL)
        self.assertGreaterEqual(crossed, 2)
        self.assertEqual(frames[-1]['trail'][-1], GOAL)
        self.assertTrue(any(frame['detected_doors'] for frame in frames))
        self.assertTrue(all(hypot(frame['position'][0] - person[0],
                                  frame['position'][1] - person[1]) > 2
                            for frame in frames for person in frame['people']))


if __name__ == '__main__':
    unittest.main()
