"""Offline checks for the traffic demo only; no ground truth enters the robot."""
import math
import numpy as np
from pathlib import Path
import re
import sys
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.extend(map(str,(ROOT/'tools',ROOT/'controllers/final_warehouse',
                         ROOT/'controllers/pallet_robot',ROOT.parent/'ros2_ws/src/navigation')))
from install_adaptive_traffic_demo import NAME, SPEC, WALL_SPEC, generate_world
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
        self.assertEqual(generate_world(), text)
        for asset in re.findall(r'"(\.\./[^"\n]+\.(?:png|jpg|proto))"', text):
            self.assertTrue((world.parent/asset).is_file(), asset)
        self.assertEqual(len(CFG['people']), 5)
        self.assertFalse(CFG['spills'] or CFG['trucks'])
        self.assertTrue(all(c['mode']=='open' for c in CFG['crossings']))

    def test_station_and_outfeed_footprint_inside_hall(self):
        hx,hy=(v/2 for v in CFG['hall'])
        feed=CFG['dispatch']
        self.assertGreaterEqual(feed['wall_x']-.15,-hx)
        self.assertAlmostEqual(feed['source_x']-.95,-19.95)
        for key in SPEC.keys()-{'feed_x','docks'}:
            self.assertEqual(SPEC[key], WALL_SPEC[key], key)
        self.assertGreaterEqual(feed['source_x']-.95,-hx)
        for station in stations():
            x,y=station['at']
            self.assertEqual(x,-16.2 if station['id']=='P01' else -18.45)
            self.assertGreaterEqual(x-1.15,-hx)
            self.assertEqual(abs(y),16.5)
            self.assertLess(abs(y)+2.5,hy)
            self.assertLess(abs(approach(station)[0]),hx)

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
                    self.assertLess(w.pos[0], -5.5)
                    self.assertTrue(w.spec['zone'][0] <= w.pos[0] <= w.spec['zone'][1])
                    self.assertTrue(w.spec['zone'][2] <= w.pos[1] <= w.spec['zone'][3])
            self.assertTrue(all(d>3 for d in travelled), (seed,starts,travelled))

    def geometry(self):
        # This known-geometry raster is solely an offline design check.
        pitch=.25
        width,height=(round(v/pitch) for v in CFG['hall'])
        origin=(-width//2,-height//2)
        radius=clearance_radius(PROFILES['standard']['deck_size'])+pitch/math.sqrt(2)
        xs,ys=np.meshgrid((np.arange(width)+origin[0]+.5)*pitch,
                          (np.arange(height)+origin[1]+.5)*pitch)
        blocked=np.zeros((height,width),dtype=bool)
        for f in fixtures():
            dx,dy=xs-f.x,ys-f.y
            c,s=math.cos(f.angle),math.sin(f.angle)
            blocked |= np.hypot(np.maximum(0,abs(c*dx+s*dy)-f.length/2),
                                np.maximum(0,abs(-s*dx+c*dy)-f.width/2)) <= radius
        grid=np.where(blocked,100,0).tolist()
        def cell(xy): return tuple(math.floor(v/pitch)-o for v,o in zip(xy,origin))
        start,goal=map(lambda s:cell(approach(s)),stations())
        return grid,start,goal,origin,pitch

    def test_two_routes_and_learned_delays(self):
        grid,s,g,origin,pitch=self.geometry()
        def block_passage(x,w):
            return [(i,j) for j in range(len(grid)) for i in range(len(grid[0]))
                    if abs((j+origin[1]+.5)*pitch)<.25 and abs((i+origin[0]+.5)*pitch-x)<w/2]
        short_block=block_passage(-8.,3.6)
        long_block=block_passage(-3.,4.)
        short_only=plan_path(grid,s,g,blocked_cells=long_block)
        long_only=plan_path(grid,s,g,blocked_cells=short_block)
        self.assertTrue(short_only and long_only)
        short_m=(len(short_only)-1)*pitch
        long_m=(len(long_only)-1)*pitch
        self.assertAlmostEqual(short_m,44.25)
        self.assertAlmostEqual(long_m,53.75)
        self.assertTrue(1.20 <= long_m/short_m <= 1.35)
        self.assertEqual(plan_path(grid,s,g,blocked_cells=short_block+long_block),[])
        model=TrafficDelayMap(window=4)
        def path(): return plan_with_delays(grid,s,g,model,origin=origin,resolution=pitch,speed=.45)
        def uses_short(route):
            return any(abs((j+origin[1]+.5)*pitch)<.25 and (i+origin[0]+.5)*pitch<-5.5 for i,j in route)
        self.assertTrue(uses_short(path()))
        # Synthetic stress case; not actual observed pedestrian waits.
        for x in range(-12,-6):
            for y in range(-10,10):
                for _ in range(2): model.record((x,y),4.)
        self.assertFalse(uses_short(path()))
        for x in range(-12,-6):
            for y in range(-10,10):
                for _ in range(4): model.record((x,y),0.)
        self.assertTrue(uses_short(path()))
        print(f'Offline inflated-grid routes: short {short_m:.2f} m; bypass {long_m:.2f} m')


if __name__=='__main__':
    unittest.main()
