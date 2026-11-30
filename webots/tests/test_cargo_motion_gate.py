import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'controllers' / 'pallet_robot'))
from cargo_motion_gate import CargoMotionGate


class CargoMotionGateTests(unittest.TestCase):
    def setUp(self):
        self.gate = CargoMotionGate()

    def step(self, load, stationary=True, **kwargs):
        return self.gate.update(0.6, 0.5, 10.0, confirmed_load=load,
                                stationary=stationary, **kwargs)

    def test_initial_unknown_blocks(self):
        self.assertEqual(self.step(None), (0, 0))
        self.assertIsNone(self.gate.active_load)

    def test_empty_then_fragile(self):
        self.assertEqual(self.step('empty'), (0, 0))
        self.assertEqual(self.step('empty', False), (0.6, 0.5))
        self.assertEqual(self.step('fragile', False), (0, 0))
        self.assertEqual(self.step('fragile', False), (0, 0))
        self.assertIsNone(self.gate.active_load)
        self.assertEqual(self.step('fragile'), (0, 0))
        self.assertEqual(self.step('fragile', False), (0.25, 0.2))

    def test_release(self):
        self.step('fragile')
        self.step('fragile', False)
        self.assertEqual(self.step(None, False), (0, 0))
        self.assertEqual(self.step('empty', False), (0, 0))
        self.assertEqual(self.step('empty'), (0, 0))
        self.assertEqual(self.step('empty', False), (0.6, 0.5))

    def test_lift_blocks_and_rearms(self):
        self.step('wide')
        self.step('wide', False)
        self.assertEqual(self.step('wide', lift_moving=True), (0, 0))
        self.assertEqual(self.step('wide', False), (0, 0))
        self.assertEqual(self.step('wide'), (0, 0))
        self.assertEqual(self.step('wide', False), (0.4, 0.3))

    def test_invalid_load(self):
        self.step('standard')
        self.step('standard', False)
        for value in ('bad', {}, 123):
            self.assertEqual(self.step(value), (0, 0))
            self.assertIsNone(self.gate.active_load)

    def test_extra_load_types(self):
        for cargo, limits in [('long', (0.4, 0.3)), ('heavy', (0.25, 0.2))]:
            self.assertEqual(self.step(cargo), (0, 0))
            self.assertEqual(self.step(cargo, False), limits)
            self.assertEqual(self.gate.active_load, cargo)

    def test_safety_stop(self):
        self.step('empty')
        self.step('empty', False)
        self.assertEqual(self.step('empty', False, safety_stop=True), (0, 0))

    def test_same_motion_profile_different_load_requires_stop(self):
        self.step('wide')
        self.step('wide', False)
        self.assertEqual(self.step('long', False), (0, 0))
        self.assertIsNone(self.gate.active_load)


if __name__ == '__main__':
    unittest.main()
