"""Controlled tests using the actual project A* implementation."""
from pathlib import Path
import sys
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.extend(map(str,(ROOT/'controllers/pallet_robot',ROOT.parent/'ros2_ws/src/navigation')))
from adaptive_traffic import TrafficDelayMap, TraversalObserver, plan_with_delays
from astar.a_star import plan_path
from common.cell_attributes import CellAttributeMap


def two_routes():
    grid = [[100]*9 for _ in range(5)]
    for x in range(9):
        grid[1][x] = grid[4][x] = 0
    for y in range(1,5):
        grid[y][0] = grid[y][8] = 0
    return grid,(0,1),(8,1)


class AdaptiveTrafficTests(unittest.TestCase):
    def test_unknown_is_distinct_from_observed_clear(self):
        m = TrafficDelayMap()
        self.assertIsNone(m.stats((0,0))['stop_probability'])
        m.record((0,0),0)
        m.record((0,0),0)
        self.assertEqual(m.stats((0,0))['stop_probability'],0)

    def test_minimum_visits_and_quiet_passes(self):
        m = TrafficDelayMap(window=4)
        m.record((1,2),12)
        self.assertEqual(m.delay((1,2)),0)
        m.record((1,2),4)
        self.assertEqual(m.delay((1,2)),8)
        for _ in range(4):
            m.record((1,2),0)
        self.assertEqual(m.delay((1,2)),0)

    def test_bad_samples(self):
        m = TrafficDelayMap()
        for v in (-1,float('nan'),float('inf')):
            with self.assertRaises(ValueError):
                m.record((0,0),v)

    def test_world_alignment_and_resolution(self):
        m = TrafficDelayMap(min_visits=1)
        m.record((-1,2),10)
        grid = m.delay_grid((2,4),(-2,4),.5)
        np.testing.assert_array_equal(grid,[[5,5,0,0],[5,5,0,0]])

    def test_observer_counts_once_on_exit(self):
        m = TrafficDelayMap(min_visits=1)
        o = TraversalObserver(m,max_gap_s=1.)
        for t,x,stop in ((0,.5,False),(1,1.1,True),(2,1.1,True),(3,1.2,False),(4,2.1,False)):
            o.observe(t,(x,.5),eligible=True,traffic_stop=stop)
        self.assertEqual(m.stats((1,0))['visits'],1)
        self.assertEqual(m.delay((1,0)),2.)
        self.assertEqual(m.stats((0,0))['visits'],0)

    def test_observer_counts_clear_visit(self):
        m = TrafficDelayMap(min_visits=1)
        o = TraversalObserver(m,max_gap_s=1.)
        for t,x in enumerate((.5,1.1,1.8,2.1)):
            o.observe(t,(x,0),eligible=True,traffic_stop=False)
        self.assertEqual(m.stats((1,0))['visits'],1)
        self.assertEqual(m.delay((1,0)),0)

    def test_observer_discards_interrupted_and_missing_data(self):
        for interruption in ('gap','reset','ineligible','jump','backwards'):
            with self.subTest(interruption=interruption):
                m = TrafficDelayMap(min_visits=1)
                o = TraversalObserver(m,max_gap_s=1.)
                o.observe(0,(.5,0),eligible=True,traffic_stop=False)
                o.observe(1,(1.1,0),eligible=True,traffic_stop=True)
                if interruption=='reset':
                    o.reset()
                elif interruption=='ineligible':
                    o.observe(1.5,(1.1,0),eligible=False,traffic_stop=True)
                elif interruption=='jump':
                    o.observe(1.5,(7,0),eligible=True,traffic_stop=False)
                elif interruption=='backwards':
                    o.observe(.5,(1.1,0),eligible=True,traffic_stop=True)
                o.observe(5,(2.1,0),eligible=True,traffic_stop=False)
                self.assertEqual(m.stats((1,0))['visits'],0)

    def test_baseline_unchanged_without_evidence(self):
        g,s,d = two_routes()
        self.assertEqual(plan_with_delays(g,s,d,TrafficDelayMap()),plan_path(g,s,d))

    def test_route_changes_then_recovers(self):
        g,s,d = two_routes()
        m = TrafficDelayMap(window=4)
        for _ in range(2):
            m.record((4,1),30)
        route = plan_with_delays(g,s,d,m)
        self.assertIn((4,4),route)
        self.assertNotIn((4,1),route)
        for _ in range(4):
            m.record((4,1),0)
        self.assertIn((4,1),plan_with_delays(g,s,d,m))

    def test_never_crosses_blocked_or_unknown_cells(self):
        g,s,d = two_routes()
        g[4][4] = -1
        m = TrafficDelayMap(min_visits=1)
        m.record((4,1),1000)
        route = plan_with_delays(g,s,d,m)
        self.assertIn((4,1),route)
        self.assertTrue(all(g[y][x]==0 for x,y in route))
        g[1][4] = 100
        self.assertEqual(plan_with_delays(g,s,d,m),[])

    def test_existing_attributes_preserved(self):
        g,s,d = two_routes()
        values = [[[1.,0.,0.,0.] for _ in row] for row in g]
        values[4][4][2] = 1.
        attrs = CellAttributeMap(9,5,values)
        m = TrafficDelayMap(min_visits=1)
        m.record((4,1),30)
        before = repr(values)
        plan_with_delays(g,s,d,m,attributes=attrs)
        self.assertEqual(repr(values),before)
        # Existing large human penalty on the long route outweighs the learned delay.
        self.assertIn((4,1),plan_with_delays(g,s,d,m,attributes=attrs,weights={'human':100}))

    def test_cargo_speed_changes_tradeoff(self):
        g,s,d = two_routes()
        m = TrafficDelayMap(min_visits=1)
        m.record((4,1),20)
        self.assertIn((4,4),plan_with_delays(g,s,d,m,speed=.6))
        self.assertIn((4,1),plan_with_delays(g,s,d,m,speed=.25))


if __name__=='__main__':
    unittest.main()
