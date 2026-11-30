"""Dispatch fairness and swept cargo clearance in the final delivery controller."""
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.extend(str(p) for p in (ROOT/'webots/controllers/pallet_robot', ROOT/'webots',
                                 ROOT/'ros2_ws/src/navigation'))
from delivery import Delivery, select_order
from mission_map import SurveyGrid


class DeliveryTests(unittest.TestCase):
    def test_unmapped_dock_before_eta_but_after_overdue(self):
        jobs = [dict(id=i, status='ready', deliveries_waited=0, dropoff=(i,0),entry=1)
                for i in (1,2)]
        survey = SimpleNamespace(observed=lambda xy: xy[0]<5)
        for waited,expected in ((0,2),(3,1)):
            policy = Delivery()
            policy.phase = 'Dispatch'
            policy.eta = lambda job,pose,survey: job['id']*10
            jobs[0]['deliveries_waited'] = waited
            policy.step(0,(0,0,0),dict(output_pallets=jobs),survey,None,0,True,True)
            self.assertEqual(policy.job['id'],expected)

    def test_preview_uses_observations_and_pose(self):
        survey = SurveyGrid(SimpleNamespace(evidence={(0,0):-1,(1,0):1,(2,0):-1},resolution=.2),[])
        view = ''.join(survey.preview((.1,.1)))
        self.assertIn('@#.',view)

    def test_frontier_estimate_accounts_for_wall_and_keeps_unknown_out_of_route(self):
        # Two surveyed rooms separated by a wall. Only the far end is unsurveyed.
        evidence = {(x,y): 1 if x==20 else -1 for x in range(40) for y in range(24)}
        survey = SurveyGrid(SimpleNamespace(evidence=evidence,resolution=.2),[])
        start,goal = (3.1,1.1),(5.1,1.1)
        remaining = survey.frontier_distances(survey.cell(goal),.18)
        x,y = survey.cell(start)
        self.assertGreater(remaining[y,x],2.)
        self.assertEqual(survey.route(start,goal,.18),([],False))

    def test_parking_waits_for_measured_stop_before_next_dispatch(self):
        policy = Delivery()
        policy.phase = 'Return to parking'
        packet = dict(parking=(0.,0.,0.),output_pallets=[],carried_order=None)
        for still,expected in ((False,'Return to parking'),(True,'Park at bay')):
            req = policy.step(1.,(0.,0.,0.),packet,None,None,0.,still,True)
            self.assertTrue(req.stop)
            self.assertEqual(policy.phase,expected)

    def test_near_corner_is_kept_until_next_segment_has_clearance(self):
        policy = Delivery()
        policy.goal = (2., 2.)
        corner = (.12, 0.)
        policy.path = [corner, policy.goal]
        survey = SimpleNamespace(clear=lambda start,end,radius: end==corner)
        req, done = policy.navigate(1.,(0.,0.,0.),policy.goal,.8,survey)
        self.assertFalse(done)
        self.assertEqual(policy.path[0],corner)
        self.assertGreater(req.v,0.)

    def test_dispatch_age_counts_completed_deliveries(self):
        jobs = [dict(id=i, status='ready', deliveries_waited=0) for i in (1,2)]
        estimate = lambda job: 5 if job['id']==2 else 30
        jobs[0]['deliveries_waited'] = 2
        self.assertEqual(select_order(jobs,estimate)['id'],2)
        jobs[0]['deliveries_waited'] += 1
        self.assertEqual(select_order(jobs,estimate)['id'],1)
        jobs[0]['status'] = 'in_transit'
        self.assertEqual(select_order(jobs,estimate)['id'],2)

    def test_load_changes_route_through_same_observed_wall(self):
        # Wall with a 2 m central opening and an alternative 3.8 m opening.
        evidence = {(x,y): (1 if x==50 and not (30<=y<50 or 65<=y<103) else -1)
                    for x in range(100) for y in range(115)}
        survey = SurveyGrid(SimpleNamespace(evidence=evidence,resolution=.1),[])
        start,goal=(2.05,4.05),(8.05,4.05)
        policy=Delivery()
        empty,wide=policy.geometry(None),policy.geometry({'deck_size_m':[1.2,1.8]})
        self.assertTrue(survey.clear(start,goal,empty))
        self.assertFalse(survey.clear(start,goal,wide))
        path,known=survey.route(start,goal,wide)
        self.assertTrue(known)
        self.assertGreater(max(y for _,y in path),6.5)
