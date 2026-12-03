"""Exercise live observation logic and the actual SurveyGrid routing integration."""
import csv
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.extend(map(str,(ROOT,ROOT/'controllers/pallet_robot',ROOT.parent/'ros2_ws/src/navigation')))
from live_traffic import LiveTraffic, enabled
from mission_map import SurveyGrid
from common.clearance import segment_clear


class LiveTrafficTests(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.out = Path(directory.name)
        self.live = LiveTraffic(self.out)
        self.addCleanup(self.live.close)

    def tick(self,t,x,**updates):
        fields = dict(phase='Travel to delivery',order='A',eligible=True,
                      perception_fresh=True,person_stop=False,person_near=False,
                      other_stop=False,actual_v=.2,actual_w=0.)
        fields.update(updates)
        self.live.observe(t,(x,.5),**fields)

    def test_demo_only_default_and_baseline_override(self):
        with patch.dict('os.environ',{},clear=True):
            self.assertTrue(enabled('demo_adaptive_traffic.wbt'))
            self.assertFalse(enabled('final_warehouse.wbt'))
        self.assertFalse(enabled('demo_adaptive_traffic.wbt','0'))
        self.assertTrue(enabled('demo_traffic.wbt','1'))

    def test_actual_stationary_person_stop_and_clear_visit(self):
        self.tick(0,.9)
        self.tick(.25,1.05,person_stop=True,person_near=True,actual_v=.1)
        self.tick(.5,1.05,person_stop=True,person_near=True,actual_v=0.)
        self.tick(.75,1.05,person_near=True,actual_v=0.)
        self.tick(1.,1.05,actual_v=0.)
        # Feed continuous plausible motion, not a teleport.
        for i,x in enumerate((1.2,1.4,1.6,1.8,2.05),1):
            self.tick(1.+i*.25,x)
        stats=self.live.model.stats((1,0))
        self.assertEqual(stats['visits'],1)
        self.assertAlmostEqual(stats['mean_delay_s'],.5)
        self.live.reset()
        self.tick(3.,.9)
        for i,x in enumerate((1.05,1.25,1.45,1.65,1.85,2.05),1):
            self.tick(3.+i*.25,x)
        self.assertAlmostEqual(self.live.model.delay((1,0)),.25)
        self.assertEqual(self.live.model.stats((1,0))['stop_probability'],.5)
        with (self.out/'traffic_visits.csv').open() as f:
            rows=list(csv.DictReader(f))
        self.assertEqual(len(rows),2)
        self.assertEqual(rows[-1]['recent_visits'],'2')

    def test_stationary_without_person_stop_not_charged(self):
        self.tick(0,.9)
        self.tick(.25,1.05,actual_v=0.,person_near=True)
        self.tick(.5,1.05,actual_v=0.,person_near=True)
        for i,x in enumerate((1.25,1.45,1.65,1.85,2.05),1):
            self.tick(.5+i*.25,x)
        self.assertEqual(self.live.model.stats((1,0))['mean_delay_s'],0.)

    def test_invalid_contexts_discard_partial_visit(self):
        for reason in (dict(perception_fresh=False),dict(other_stop=True),dict(eligible=False),
                       dict(phase='Dock at delivery'),dict(order='B'),dict(actual_v=float('nan'))):
            with self.subTest(reason=reason):
                self.live.reset()
                self.tick(0,.9)
                self.tick(.25,1.05,person_stop=True,person_near=True,actual_v=0.)
                self.tick(.5,1.05,**reason)
                for i,x in enumerate((1.25,1.45,1.65,1.85,2.05),1):
                    self.tick(.5+i*.25,x)
                self.assertEqual(self.live.model.stats((1,0))['visits'],0)

    def test_pose_discontinuity_discards_partial_visit(self):
        self.tick(0,.9)
        self.tick(.25,1.05,person_stop=True,actual_v=0.)
        self.tick(.5,1.8)
        self.tick(.75,2.05)
        self.assertEqual(self.live.model.stats((1,0))['visits'],0)

    def test_survey_route_uses_delay_and_smoothing_preserves_detour(self):
        mapper=SimpleNamespace(evidence={(x,y):-1 for x in range(18) for y in range(12)},resolution=.5)
        start,goal=(1.25,2.75),(7.25,2.75)
        baseline=SurveyGrid(mapper,[])
        adapted=SurveyGrid(mapper,[],traffic=self.live)
        original,known=baseline.route(start,goal,.1)
        self.assertTrue(known)
        self.assertEqual(adapted.route(start,goal,.1),(original,known))
        self.live.begin(0.,'Travel to delivery','A')
        for _ in range(2):
            self.live.model.record((4,2),60.)
        path,known=adapted.route(start,goal,.1,speed=.45)
        self.assertTrue(known)
        self.assertNotEqual(path,original)
        mask=self.live.smoothing_mask(adapted.mask(.1),adapted.origin,adapted.res)
        self.assertFalse(segment_clear(mask,adapted.cell(start),adapted.cell(goal)))
        self.assertTrue(all(segment_clear(mask,adapted.cell(a),adapted.cell(b))
                            for a,b in zip([start,*path],path)))
        with (self.out/'traffic_plans.csv').open() as f:
            rows=list(csv.DictReader(f))
        self.assertEqual(rows[-1]['speed_m_s'],'0.45')
        self.assertEqual(rows[-1]['predicted_delay_s'],'0.0')

    def test_survey_hard_clearance_remains_active(self):
        mapper=SimpleNamespace(evidence={(x,y):1 if x==9 else -1 for x in range(18) for y in range(12)},resolution=.5)
        adapted=SurveyGrid(mapper,[],traffic=self.live)
        self.live.begin(0.,'Travel to delivery','A')
        self.live.model.record((2,2),1000.)
        self.assertEqual(adapted.route((1.25,2.75),(7.25,2.75),.1),([],False))

if __name__=='__main__':
    unittest.main()
