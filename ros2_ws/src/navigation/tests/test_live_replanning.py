import unittest

from common.live_navigator import LiveNavigator
from common.path_smoothing import _clear


class LiveReplanningTest(unittest.TestCase):
    def test_new_obstacle_cancels_an_optimised_segment(self):
        navigator = LiveNavigator((1.5, 2), (5, 2))
        navigator.pending = [(2, 2), (3, 2)]
        navigator.active_path = [(2, 2), (3, 2), (4, 2), (5, 2)]
        navigator.active_waypoints = [(2, 2), (5, 2)]
        navigator.manager.current_path = list(navigator.active_path)
        grid = [[0] * 7 for _ in range(5)]
        grid[2][3] = 100

        result = navigator.step(grid, observed_people=set())

        self.assertTrue(result['planned'])
        self.assertEqual(navigator.pending, [])
        self.assertTrue(_clear(result['grid'], (1.5, 2), result['robot']))
        self.assertNotEqual(result['robot'], (3, 2))


if __name__ == '__main__':
    unittest.main()
