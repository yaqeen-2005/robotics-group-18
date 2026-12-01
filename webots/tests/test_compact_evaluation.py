"""Fast design checks. The physics/unknown-map trials run through smoke_autonomy."""
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.extend(map(str,(ROOT/'tools',ROOT/'controllers/final_warehouse',ROOT/'controllers/pallet_robot',
                         ROOT,ROOT.parent/'ros2_ws/src/navigation')))
from build_final_world import build
from compact_experiments import cases
from delivery import Delivery
from layout import CFG, PROFILES, DEMONSTRATIONS, fixtures, gates, use_compact_layout
from operations import Dispatch
from delivery import select_order
from mission_map import SurveyGrid


class CompactTests(unittest.TestCase):
    def setUp(self):
        state = patch.dict(CFG)
        state.start()
        self.addCleanup(state.stop)
        use_compact_layout()

    def test_committed_world_matches_generator(self):
        self.assertEqual(build(),(ROOT/'worlds/compact_control.wbt').read_text(encoding='utf8'))
        self.assertEqual(len(CFG['docks']),2)

    def test_all_demonstrations_rebuild_and_ship_their_textures(self):
        import re
        for name in DEMONSTRATIONS:
            with self.subTest(name=name):
                use_compact_layout(name)
                world = ROOT/'worlds'/(name+'.wbt')
                text = world.read_text(encoding='utf8')
                self.assertEqual(build(),text)
                for asset in re.findall(r'"(\.\./[^"]+\.(?:png|jpg|proto))"',text):
                    self.assertTrue((world.parent/asset).is_file(),asset)

    def test_catalogue_jobs_share_dock_and_have_fixed_order(self):
        use_compact_layout('demo_clearance')
        dispatch = Dispatch(1)
        jobs = [dispatch.allocate(i,0,True) for i in range(5)]
        self.assertEqual({j.profile for j in jobs},set(PROFILES))
        self.assertEqual({j.dock['id'] for j in jobs},{'D01'})
        for j in jobs:
            j.phase = 'ready'
        for i,j in enumerate(jobs):
            picked = select_order([v.public() for v in reversed(jobs)],lambda _:0)
            self.assertEqual(picked['id'],j.ident)
            j.phase='delivered'
            dispatch.jobs[i]=None
            self.assertIsNone(dispatch.allocate(i,100,True))

    def test_micro_gates_and_second_pickup_script(self):
        use_compact_layout('compact_evaluation')
        self.assertTrue(gates() and all(g['mode']=='timed' for g in gates()))
        self.assertTrue(CFG['people'] and CFG['trucks'] and CFG['spills'])
        use_compact_layout('demo_gate')
        dispatch = Dispatch(1)
        for serial in (1,2):
            job = dispatch.allocate(0,100,True)
            self.assertEqual(job.serial,serial)
            dispatch.jobs[0]=None
        self.assertIsNone(dispatch.allocate(0,100,True))
        self.assertEqual(CFG['close_on_pickup'],2)

    def test_workers_start_in_their_assigned_walk_and_yield_zones(self):
        for world in DEMONSTRATIONS:
            use_compact_layout(world)
            for person in CFG['people']:
                xmin,xmax,ymin,ymax = person['zone']
                x,y = person['start']
                with self.subTest(world=world,worker=person['id']):
                    self.assertTrue(xmin<=x<=xmax and ymin<=y<=ymax)
                    self.assertTrue(xmin<xmax and ymin<ymax)

    def test_demo_passage_order_matches_planning_envelopes(self):
        use_compact_layout('demo_clearance')
        walls = [f for f in fixtures() if f.kind=='barrier']
        step = .16
        evidence = {(x,y): 1 if any(f.distance(((x+.5)*step,(y+.5)*step))<step/2 for f in walls) else -1
                    for x in range(-95,95) for y in range(-20,20)}
        survey = SurveyGrid(SimpleNamespace(evidence=evidence,resolution=step),[])
        for name in [*PROFILES,'fixed']:
            policy = Delivery('fixed' if name=='fixed' else 'full')
            radius = policy.geometry(None if name=='fixed' else dict(deck_size_m=PROFILES[name]['deck_size']))
            openings = [g['id'] for g in CFG['crossings']
                        if survey.clear((g['x'],-1.6),(g['x'],1.6),radius)]
            expected = 'RESERVE' if name=='fixed' else 'BULK' if name in ('wide','long') else 'STANDARD'
            self.assertEqual(openings[0],expected,name)

    def test_clearance_and_closure_on_actual_divider(self):
        step = .16
        walls = [f for f in fixtures() if f.kind in ('barrier','gate_post')]
        # Restrict this measured slice to the space between perimeter walls.
        evidence = {(x,y): 1 if any(w.distance(((x+.5)*step,(y+.5)*step))<step/2 for w in walls) else -1
                    for x in range(-72,72) for y in range(-20,20)}
        a,b = (-3.9,-1.7),(-3.9,1.7)
        survey = SurveyGrid(SimpleNamespace(evidence=evidence,resolution=step),[])
        policy = Delivery()
        for name in ['empty',*PROFILES]:
            job = None if name=='empty' else dict(deck_size_m=PROFILES[name]['deck_size'])
            radius = policy.geometry(job)
            self.assertEqual(survey.clear(a,b,radius),name not in ('wide','long'),name)
            path,known = survey.route(a,b,radius)
            self.assertTrue(path and known,name)
        for gate in gates():
            for x,y in evidence:
                if abs((x+.5)*step-gate['x'])<=gate['w']/2 and abs((y+.5)*step)<.16:
                    evidence[x,y]=1
        closed = SurveyGrid(SimpleNamespace(evidence=evidence,resolution=step),[])
        self.assertEqual(closed.route(a,b,policy.geometry(None)),([],False))

    def test_handling_comparator_really_changes_the_limit(self):
        job = dict(profile='fragile',deck_size_m=PROFILES['fragile']['deck_size'])
        normal,full = Delivery('uniform'),Delivery()
        self.assertEqual(normal.geometry(job),full.geometry(job))
        self.assertEqual((normal.speed_profile(job),full.speed_profile(job)),('standard','fragile'))
        self.assertEqual({p for _,p,_ in cases('clearance')},set(PROFILES))
