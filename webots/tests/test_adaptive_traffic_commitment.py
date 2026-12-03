"""Regression tests for per-leg traffic exclusions, independent of occupancy."""
import math
from types import SimpleNamespace
from unittest.mock import Mock
import unittest
import test_adaptive_traffic_live as fixtures
from delivery import Delivery

class TrafficCommitmentTests(unittest.TestCase):
    def setUp(self):
        self.policy = Delivery()
        self.policy.phase = 'Travel to delivery'
        self.policy.job = {'id':'A'}
        self.policy.goal = (12.,2.)
        self.policy.path = [(12.,2.)]
        self.survey = SimpleNamespace(traffic=object(),
            risks=SimpleNamespace(person_block_xy=(5.,2.),person_until=11.),
            clear=lambda *a:True, observed=lambda *a:False,
            route=Mock(return_value=([(3.,8.)],False)))

    def block(self):
        self.policy.remember_blockage((2.5,2.,0.),(12.,2.),.8,10.,self.survey)

    def test_known_goal_blocked_and_commitment_survives_replan(self):
        p=self.policy
        self.block()
        self.assertEqual(p.traffic_avoid,[((5.,2.),0.,130.)])
        p.invalidate()
        p.navigate(140.,(2.5,2.,0.),p.goal,.8,self.survey)
        self.assertIn('traffic_avoid',self.survey.route.call_args.kwargs)
        self.assertTrue(p.traffic_avoid) # expiry alone must not abandon a viable detour

    def test_no_alternative_wait_then_retry(self):
        p=self.policy
        self.block()
        p.invalidate()
        self.survey.route.return_value=([],False)
        for now in (11.,40.,129.):
            request,done=p.navigate(now,(2.5,2.,0.),p.goal,.8,self.survey)
            self.assertTrue(request.stop)
            self.assertTrue(p.traffic_avoid)
        p.navigate(131.,(2.5,2.,0.),p.goal,.8,self.survey)
        self.assertFalse(p.traffic_avoid)

    def test_same_leg_resume_preserves_memory_new_order_clears(self):
        p=self.policy
        self.block()
        p.phase_to('Stopped',11.)
        p.phase_to('Travel to delivery',12.)
        self.assertTrue(p.traffic_avoid)
        p.phase_to('Dock at delivery',13.)
        self.assertFalse(p.traffic_avoid)

    def test_no_fresh_person_no_traffic_exclusion(self):
        self.survey.risks.person_until=9.
        self.block()
        self.assertFalse(self.policy.traffic_avoid)

    def test_two_passages_and_retreat(self):
        # Wall at x=8, gaps centred y=3 and y=10, observed free otherwise.
        mapper=SimpleNamespace(resolution=.5,evidence={
            (x,y):(8 if x==16 and not (3<=y<=9 or 17<=y<=23) else -8)
            for x in range(33) for y in range(28)})
        survey=fixtures.SurveyGrid(mapper,[])
        start,goal=(2.75,3.25),(13.25,3.25)
        baseline,known=survey.route(start,goal,.65)
        self.assertTrue(known)
        self.assertLess(max(y for x,y in baseline),5.)
        for current in (start,(6.75,3.25)):
            alt,known=survey.route(current,goal,.65,
                traffic_avoid=[((8.25,3.25),0.,130.)])
            self.assertTrue(known)
            self.assertGreater(max(y for x,y in alt),8.)
            self.assertTrue(all(survey.clear(a,b,.65)
                for a,b in zip([current,*alt],alt)))

if __name__=='__main__':
    unittest.main()
