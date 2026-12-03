"""Regression tests for failed exploration approaches in a real travel leg."""
import math
import unittest
from types import SimpleNamespace
from unittest.mock import Mock
import test_adaptive_traffic_live as fixtures
from delivery import Delivery

class FrontierCommitmentTests(unittest.TestCase):
    def setUp(self):
        self.mission = Delivery()
        self.mission.phase = 'Travel to delivery'
        self.mission.job = {'id':'A'}
        self.mission.goal = (12.,2.)
        self.mission.frontier = True
        self.mission.last_frontier = (8.,2.)
        self.mission.path = [(8.,2.)]
        self.survey = SimpleNamespace(traffic=object(),clear=lambda *a: True,
            observed=lambda *a: False,route=Mock(return_value=([(4.,8.)],False)))

    def block(self):
        self.mission.remember_blockage((2.,2.,0.),(8.,2.),.8,10.,self.survey)
        self.mission.invalidate()

    def test_lidar_block_persists_after_old_and_new_timeout(self):
        self.block()
        self.mission.navigate(150.,(2.,2.,0.),self.mission.goal,.8,self.survey)
        self.assertEqual(len(self.mission.frontier_cooldowns),1)
        self.assertEqual(self.survey.route.call_args.kwargs['frontier_avoid'],self.mission.frontier_cooldowns)
        self.assertEqual(self.mission.path,[(4.,8.)])

    def test_recovery_preserves_exclusion_new_phase_clears(self):
        self.block()
        self.mission.phase_to('Stopped',11.)
        self.mission.phase_to('Travel to delivery',12.)
        self.mission.navigate(13.,(2.,2.,0.),(12.,2.),.8,self.survey)
        self.assertTrue(self.mission.frontier_cooldowns)
        self.mission.phase_to('Dock at delivery',14.)
        self.assertFalse(self.mission.frontier_cooldowns)

    def test_camera_does_not_erase_prior_lidar_failure(self):
        self.block()
        previous=self.mission.frontier_cooldowns[0]
        self.mission.last_frontier=(8.,8.)
        self.survey.risks=SimpleNamespace(person_block_xy=(5.,8.),person_until=21.)
        self.mission.remember_blockage((3.,8.,0.),(8.,8.),.8,20.,self.survey)
        self.assertIn(previous,self.mission.frontier_cooldowns)
        self.assertTrue(self.mission.traffic_avoid)
        self.assertEqual(len(self.mission.frontier_cooldowns),2)

    def test_retry_only_when_no_alternative(self):
        self.block()
        self.survey.route.return_value=([],False)
        request,_=self.mission.navigate(100.,(2.,2.,0.),self.mission.goal,.8,self.survey)
        self.assertTrue(request.stop)
        self.assertTrue(self.mission.frontier_cooldowns)
        request,_=self.mission.navigate(131.,(2.,2.,0.),self.mission.goal,.8,self.survey)
        self.assertTrue(request.stop)
        self.assertFalse(self.mission.frontier_cooldowns)

    def test_unknown_goal_two_openings_alternative_frontier(self):
        # Vertical divider at x=8, two openings, goal lies beyond observed map.
        evidence={(x,y):(8 if x==16 and not (3<=y<=9 or 17<=y<=23) else
                          0 if x>=22 else -8)
                  for x in range(33) for y in range(28)}
        survey=fixtures.SurveyGrid(SimpleNamespace(resolution=.5,evidence=evidence),[])
        start,goal=(6.75,3.25),(13.25,3.25)
        path,known=survey.route(start,goal,.65,explore=True)
        self.assertFalse(known)
        self.assertTrue(path)
        self.assertLess(path[-1][1],5.)
        alternative,known=survey.route(start,goal,.65,explore=True,
            frontier_avoid=[(path[-1],(8.25,3.25),130.)])
        self.assertFalse(known)
        self.assertTrue(alternative)
        self.assertGreater(max(y for x,y in alternative),8.)
        self.assertTrue(all(survey.clear(a,b,.65) for a,b in zip([start,*alternative],alternative)))

if __name__=='__main__': unittest.main()
