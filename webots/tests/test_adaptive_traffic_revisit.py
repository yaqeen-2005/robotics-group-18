"""Regression for safe occasional revisits and paired routing evidence."""
import csv
import unittest
from types import SimpleNamespace
import test_adaptive_traffic_live as fixtures

class RevisitTests(unittest.TestCase):
    setUp = fixtures.LiveTrafficTests.setUp

    def plan(self, order, **kw):
        self.live.begin(1., 'Travel to delivery', order)
        args = dict(origin=(0,0),resolution=1.,speed=.45,attributes=None,known=True,execute=True)
        args.update(kw)
        return self.live.plan([[0]*9 for _ in range(5)],(1,2),(7,2),**args)

    def rows(self):
        with (self.out/'traffic_decisions.csv').open() as f:
            return list(csv.DictReader(f))

    def seed(self):
        self.live.begin(0., "Travel to delivery", "seed")
        for _ in range(2):
            self.live.model.record((4,2),60.)

    def test_paired_comparison_proves_avoidance_even_when_selected_delay_zero(self):
        self.seed()
        self.assertNotIn((4,2),self.plan('A'))
        row=self.rows()[-1]
        self.assertEqual(row['paths_differ'],'1')
        self.assertEqual(float(row['baseline_delay_s']),60.)
        self.assertEqual(float(row['selected_delay_s']),0.)

    def test_fourth_delivery_revisit_once_and_no_preview_side_effect(self):
        self.seed()
        for order in ('A','B','C'):
            self.assertNotIn((4,2),self.plan(order))
        self.assertNotIn((4,2),self.plan('D',execute=False))
        self.assertNotIn((4,2),self.plan('D',known=False))
        self.assertNotIn((4,2),self.plan('D',allow_probe=False))
        self.assertIn((4,2),self.plan('D'))
        self.assertNotIn((4,2),self.plan('D'))
        self.assertEqual([r['mode'] for r in self.rows()].count('revisit'),1)

    def test_clear_observations_restore_short_route(self):
        self.seed()
        for _ in range(12):
            self.live.model.record((4,2),0.)
        self.assertIn((4,2),self.plan('A'))
        self.assertEqual(self.rows()[-1]['paths_differ'],'0')

    def test_survey_execution_flag_reaches_live_planner(self):
        mapper=SimpleNamespace(evidence={(x,y):-1 for x in range(18) for y in range(12)},resolution=.5)
        survey=fixtures.SurveyGrid(mapper,[],traffic=self.live)
        for order in ('A','B','C','D'):
            self.live.begin(0.,'Travel to delivery',order)
            self.live.model.record((4,2),60.)
            path,known=survey.route((1.25,2.75),(7.25,2.75),.1,execute=True)
            self.assertTrue(known and path)
        self.assertEqual(self.rows()[-1]['mode'],'revisit')
        self.assertTrue(all(survey.clear(a,b,.1) for a,b in zip([(1.25,2.75),*path],path)))

if __name__=='__main__':
    unittest.main()
