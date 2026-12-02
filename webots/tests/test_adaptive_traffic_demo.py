"""Offline checks for the traffic demo only; no ground truth enters the robot."""
import math
from pathlib import Path
import re
import sys
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.extend(map(str,(ROOT/'tools',ROOT/'controllers/final_warehouse',
                         ROOT/'controllers/pallet_robot',ROOT.parent/'ros2_ws/src/navigation')))
from install_adaptive_traffic_demo import NAME, SPEC
from layout import CFG, DEMONSTRATIONS, PROFILES, approach, fixtures, stations, use_compact_layout
from build_final_world import build
from operations import Dispatch
from traffic import make_traffic
from common.clearance import clearance_radius
from astar.a_star import plan_path
from adaptive_traffic import TrafficDelayMap, plan_with_delays


class AdaptiveTrafficDemoTests(unittest.TestCase):
    def setUp(self):
        state = patch.dict(CFG)
        state.start()
        self.addCleanup(state.stop)
        use_compact_layout(NAME)

    def test_world_matches_existing_generator(self):
        self.assertEqual(DEMONSTRATIONS[NAME], SPEC)
        world = ROOT/'worlds'/(NAME+'.wbt')
        text = world.read_text(encoding='utf-8')
        self.assertEqual(build(), text)
        for asset in re.findall(r'"(\.\./[^"\n]+\.(?:png|jpg|proto))"', text):
            self.assertTrue((world.parent/asset).is_file(), asset)
        self.assertEqual(len(CFG['people']), 2)
        self.assertFalse(CFG['spills'] or CFG['trucks'])
        self.assertTrue(all(c['mode']=='open' for c in CFG['crossings']))

    def test_eight_standard_orders_with_existing_dispatch(self):
        dispatch = Dispatch(18000)
        now = 0.
        for i in range(1,9):
            job = dispatch.allocate(0,now,True)
            self.assertIsNotNone(job)
            self.assertEqual((job.serial,job.profile,job.dock['id']), (i,'standard','D01'))
            self.assertIsNone(dispatch.allocate(0,now,True))
            # Exercise the real release logic with simulated confirmed delivery.
            job.phase,job.completed_at,job.receipt_checked_at='delivered',now,now
            self.assertTrue(dispatch.release(job,now+CFG['dispatch']['outtake_s']+.01,True))
            now = dispatch.due[0]
        self.assertIsNone(dispatch.allocate(0,now,True))

    def test_worker_traffic_remains_in_short_route_zones(self):
        for seed in (18000,18001,18002):
            trucks,workers = make_traffic(seed)
            starts = [w.pos for w in workers]
            travelled = [0.] * len(workers)
            for _ in range(1200):
                for i,w in enumerate(workers):
                    prior=w.pos
                    w.step(.064,((100,100),.8),trucks,[],[q.pos for q in workers if q is not w])
                    travelled[i] += math.dist(prior,w.pos)
                    self.assertTrue(w.clear(w.pos,w.pos))
                    self.assertLess(w.pos[0],-.9)
            self.assertTrue(all(d>3 for d in travelled), (seed,starts,travelled))

    def geometry(self):
        # This known-geometry raster is solely an offline design check.
        pitch=.25
        origin=(-48,-36)
        radius=clearance_radius(PROFILES['standard']['deck_size'])+pitch/math.sqrt(2)
        obstacles=fixtures()
        grid=[[100 if any(f.distance(((x+origin[0]+.5)*pitch,(y+origin[1]+.5)*pitch)) <= radius
                          for f in obstacles) else 0 for x in range(96)] for y in range(72)]
        def cell(xy): return tuple(math.floor(v/pitch)-o for v,o in zip(xy,origin))
        start,goal=map(lambda s:cell(approach(s)),stations())
        return grid,start,goal,origin,pitch

    def test_two_routes_and_learned_delays(self):
        grid,s,g,origin,pitch=self.geometry()
        def block_passage(x):
            return [(i,j) for j in range(len(grid)) for i in range(len(grid[0]))
                    if abs((j+origin[1]+.5)*pitch)<.25 and abs((i+origin[0]+.5)*pitch-x)<1.8]
        short_only=plan_path(grid,s,g,blocked_cells=block_passage(2.))
        long_only=plan_path(grid,s,g,blocked_cells=block_passage(-3.9))
        self.assertTrue(short_only and long_only)
        self.assertLess(len(short_only),len(long_only))
        self.assertEqual(plan_path(grid,s,g,blocked_cells=block_passage(2.)+block_passage(-3.9)),[])
        model=TrafficDelayMap(window=4)
        def path(): return plan_with_delays(grid,s,g,model,origin=origin,resolution=pitch,speed=.45)
        def uses_short(route):
            return any(abs((j+origin[1]+.5)*pitch)<.25 and (i+origin[0]+.5)*pitch<0 for i,j in route)
        self.assertTrue(uses_short(path()))
        for x in range(-6,-2):
            for _ in range(2): model.record((x,0),60.)
        self.assertFalse(uses_short(path()))
        for x in range(-6,-2):
            for _ in range(4): model.record((x,0),0.)
        self.assertTrue(uses_short(path()))
        print(f'Offline inflated-grid routes: short {(len(short_only)-1)*pitch:.2f} m; bypass {(len(long_only)-1)*pitch:.2f} m')


if __name__=='__main__':
    unittest.main()
