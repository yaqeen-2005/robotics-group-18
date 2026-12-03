"""Regression for confirmed waits lost on subsequent non-traffic interruptions."""
import csv
import unittest
from types import SimpleNamespace
import test_adaptive_traffic_live as fixtures


class RetainedTrafficTests(unittest.TestCase):
    setUp = fixtures.LiveTrafficTests.setUp
    tick = fixtures.LiveTrafficTests.tick

    def wait(self, t, x):
        self.tick(t, x, person_stop=True, person_near=True, actual_v=0.)
        self.tick(t+.25, x, person_stop=True, person_near=True, actual_v=0.)

    def test_interrupted_wait_retained_once_and_no_unobserved_time(self):
        self.tick(0., .9)
        self.wait(.25, 1.05)
        self.tick(.75, 1.05, other_stop=True, actual_v=0.)
        self.tick(10., 1.05, other_stop=True, actual_v=0.)
        self.wait(11., 1.05)
        self.tick(11.5, 1.05, other_stop=True)
        self.live.reset()
        self.live.reset()
        self.tick(12., 1.2)
        for i,x in enumerate((1.4,1.6,1.8,2.05),1):
            self.tick(12.+i*.25,x)
        self.assertEqual(self.live.model.stats((1,0))['visits'],0)
        self.assertEqual(self.live.model.cost_stats((1,0)),(1,1))
        self.assertEqual(self.live.model.delay((1,0)),0.)
        with (self.out/'traffic_partial_visits.csv').open() as f:
            rows=list(csv.DictReader(f))
        self.assertEqual(len(rows),1)
        self.assertAlmostEqual(float(rows[0]['confirmed_wait_s']),.5)

    def test_two_distinct_partial_visits_activate_cost(self):
        for i,order in enumerate(('A','B')):
            t=10.*i
            fields=dict(phase='Travel to delivery',order=order,eligible=True,
                        perception_fresh=True,person_stop=True,person_near=True,
                        other_stop=False,actual_v=0.,actual_w=0.)
            self.live.observe(t,(1.1,.5),**fields)
            self.live.observe(t+.25,(1.1,.5),**fields)
            self.live.begin(t+.5,'Dock at delivery',order)
        self.assertEqual(self.live.model.stats((1,0))['visits'],0)
        self.assertEqual(self.live.model.cost_stats((1,0)),(2,2))
        self.assertAlmostEqual(self.live.model.delay((1,0)),.25)
        self.assertAlmostEqual(self.live.model.delay_grid((1,3),(0,0),1.)[0,1],.25)

    def test_quiet_partial_not_counted_and_clear_visits_age_out_delay(self):
        self.tick(0.,1.1)
        self.tick(.25,1.1,other_stop=True)
        self.live.begin(.5,'Dock at delivery','A')
        self.assertEqual(self.live.model.cost_stats((1,0)),(0,0))
        self.live.model.record_partial((1,0),2.)
        self.live.model.record_partial((1,0),4.)
        self.assertEqual(self.live.model.delay((1,0)),3.)
        for _ in range(12):
            self.live.model.record((1,0),0.)
        self.assertEqual(self.live.model.cost_stats((1,0)),(12,0))
        self.assertEqual(self.live.model.delay((1,0)),0.)

    def test_retained_waits_change_real_planner_route(self):
        mapper = SimpleNamespace(evidence={(x,y):-1 for x in range(18) for y in range(12)},resolution=.5)
        start, goal = (1.25,2.75),(7.25,2.75)
        survey = fixtures.SurveyGrid(mapper, [], traffic=self.live)
        self.live.begin(0.,'Travel to delivery','A')
        original, known = survey.route(start,goal,.1)
        self.assertTrue(known)
        self.live.model.record_partial((4,2),60.)
        self.assertEqual(survey.route(start,goal,.1),(original,known))
        self.live.model.record_partial((4,2),60.)
        adapted, known = survey.route(start,goal,.1)
        self.assertTrue(known)
        self.assertNotEqual(adapted,original)
        mask = self.live.smoothing_mask(survey.mask(.1),survey.origin,survey.res)
        self.assertTrue(all(fixtures.segment_clear(mask,survey.cell(a),survey.cell(b))
                            for a,b in zip([start,*adapted],adapted)))

    def test_pose_jump_does_not_credit_unobserved_wait(self):
        self.tick(0.,1.1,person_stop=True,actual_v=0.)
        self.tick(.25,1.1,person_stop=True,actual_v=0.)
        self.tick(.5,3.1,person_stop=True,actual_v=0.)
        with (self.out/'traffic_partial_visits.csv').open() as f:
            rows=list(csv.DictReader(f))
        self.assertEqual(len(rows),1)
        self.assertEqual(rows[0]['tile_x'],'1')
        self.assertAlmostEqual(float(rows[0]['confirmed_wait_s']),.25)

if __name__=='__main__':
    unittest.main()
