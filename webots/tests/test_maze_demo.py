"""Offline geometry and dispatcher tests; no ground truth is fed to the robot."""
import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from scipy import ndimage

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / p) for p in ('tools', 'controllers/final_warehouse', 'controllers/pallet_robot')]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT.parent / 'ros2_ws/src/navigation'))
from build_final_world import build
from delivery import Delivery, approach
from layout import CFG, PROFILES, fixtures, gates, use_compact_layout
from mission_map import SurveyGrid
from operations import Dispatch


class MazeDemoTests(unittest.TestCase):
    def setUp(self):
        state = patch.dict(CFG)
        state.start()
        self.addCleanup(state.stop)
        use_compact_layout('demo_maze')
        self.start = (-5.1, -5.5)  # P01 approach
        self.goal = (5.1, -5.5)    # D01 approach
        self.radius = Delivery().geometry(dict(deck_size_m=PROFILES['standard']['deck_size']))
        step = .16
        walls = fixtures()
        evidence = {(x,y): 1 if any(f.distance(((x+.5)*step,(y+.5)*step)) <= step/2 for f in walls) else -8
                    for x in range(-75,75) for y in range(-56,56)}
        self.survey = SurveyGrid(SimpleNamespace(evidence=evidence,resolution=step), [])
        self.free = self.survey.mask(self.radius)

    def connected(self, mask, a, b):
        labels, _ = ndimage.label(mask)
        ax, ay = self.survey.cell(a)
        bx, by = self.survey.cell(b)
        return labels[ay, ax] != 0 and labels[ay, ax] == labels[by, bx]

    def cut(self, mask, x, ymin, ymax):
        result = mask.copy()
        for row in range(result.shape[0]):
            for col in range(result.shape[1]):
                px, py = self.survey.xy((col,row))
                if abs(px-x) <= self.survey.res and ymin <= py <= ymax:
                    result[row,col] = False
        return result

    def test_single_standard_order_and_no_dynamic_hazards(self):
        self.assertEqual(len(CFG['dispatch']['lanes_y']), 2)
        self.assertEqual(len(CFG['docks']), 1)
        self.assertFalse(gates() or CFG['people'] or CFG['trucks'] or CFG['spills'])
        dispatcher = Dispatch(18000)
        job = dispatcher.allocate(0, 0, True)
        self.assertEqual((job.profile, job.dock['id']), ('standard','D01'))
        self.assertEqual(approach(dict(pickup=job.pickup), True), self.start)
        self.assertEqual(approach(dict(dropoff=job.dock['at'], entry=-1), False), self.goal)
        other = dispatcher.allocate(1, 0, True)
        self.assertEqual((other.profile, other.dock['id']), ('standard','D01'))
        self.assertNotIn('sequence_rank', job.public())
        self.assertIsNone(dispatcher.allocate(0, 100, True))
        for index in range(4):
            now = 100. + 20*index
            job.phase, job.completed_at = 'delivered', now
            cleared_at = now + CFG['dispatch']['outtake_s']
            self.assertFalse(dispatcher.release(job, cleared_at, False))
            self.assertTrue(dispatcher.release(job, cleared_at + CFG['dispatch']['fade_s'], True))
            due = dispatcher.due[0]
            self.assertIsNone(dispatcher.allocate(0, due, False))
            replacement = dispatcher.allocate(0, due, True)
            self.assertIsNotNone(replacement)
            self.assertEqual(replacement.profile, 'standard')
            self.assertGreater(replacement.serial, job.serial)
            job = replacement
        self.assertIs(dispatcher.jobs[1], other)

    def test_production_planner_finds_route_via_only_opening(self):
        path, known = self.survey.route(self.start,self.goal,self.radius)
        self.assertTrue(path and known)
        self.assertEqual(path[-1], self.goal)
        self.assertTrue(any(y > 4.5 for x,y in path))
        self.assertFalse(self.survey.clear(self.start,self.goal,self.radius))
        self.assertFalse(self.connected(self.cut(self.free,3.2,4.5,9), self.start,self.goal))
        self.assertTrue(self.connected(self.free,CFG['parking'],self.start))
        for y in CFG['dispatch']['lanes_y']:
            path, known = self.survey.route((CFG['dispatch']['x']+3.1,y),self.goal,self.radius)
            self.assertTrue(path and known)
            self.assertTrue(any(py > 4.5 for px,py in path))

    def test_three_reachable_branches_have_no_exit_towards_goal(self):
        for ymin,ymax in [(-9,-3.5),(-3.5,.5),(.5,4.5)]:
            tip = (1.4,(ymin+ymax)/2)
            with self.subTest(branch=tip):
                self.assertLess(math.dist(tip,self.goal), math.dist(self.start,self.goal))
                self.assertTrue(self.connected(self.free,self.start,tip))
                # Close only the branch entrance; its interior must remain free but isolated.
                closed = self.cut(self.free,-2.5,ymin,ymax)
                self.assertTrue(self.connected(closed,tip,tip))
                self.assertFalse(self.connected(closed,tip,self.goal))
                self.assertTrue(self.connected(closed,self.start,self.goal))

    def test_checked_in_world_matches_builder(self):
        self.assertEqual(build(), (ROOT/'worlds/demo_maze.wbt').read_text(encoding='utf8'))
