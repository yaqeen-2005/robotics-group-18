"""Failed frontier approaches are temporarily avoided, never learned as delay."""
import unittest
import math
from types import SimpleNamespace
from unittest.mock import Mock
import test_adaptive_traffic_live as fixtures
from delivery import Delivery


class FrontierRecoveryTests(unittest.TestCase):
    def setUp(self):
        self.policy = Delivery()
        self.policy.goal = (12.,5.)
        self.policy.frontier = True
        self.policy.last_frontier = (8.,2.)
        self.policy.path = [(8.,2.)]
        self.survey = SimpleNamespace(traffic=object(),clear=lambda *args:True,
                                      observed=lambda *args:False,route=Mock(return_value=([],False)))

    def test_abandoned_frontier_remembered_before_arrival_and_survives_invalidate(self):
        p=self.policy
        p.remember_blockage((2.,2.,0.),(8.,2.),.8,10.,self.survey)
        p.invalidate()
        self.assertEqual(p.frontier_cooldowns,[((8.,2.),(3.5,2.),70.)])
        p.navigate(35.,(2.,2.,0.),p.goal,.8,self.survey)
        self.assertEqual(self.survey.route.call_args.kwargs['frontier_avoid'],p.frontier_cooldowns)
        self.assertNotIn('detour',self.survey.route.call_args.kwargs)

    def test_no_alternative_waits_stationary_then_retries_after_expiry(self):
        p=self.policy
        p.remember_blockage((2.,2.,0.),(8.,2.),.8,10.,self.survey)
        p.invalidate()
        for now in (10.,20.,35.,55.,69.):
            request,done=p.navigate(now,(2.,2.,0.),p.goal,.8,self.survey)
            self.assertTrue(request.stop)
            self.assertFalse(done)
            self.assertEqual(p.detail,'Waiting for blocked frontier cooldown')
        p.navigate(71.,(2.,2.,0.),p.goal,.8,self.survey)
        self.assertFalse(p.frontier_cooldowns)
        self.assertNotIn('frontier_avoid',self.survey.route.call_args.kwargs)

    def test_baseline_unchanged(self):
        self.survey.traffic=None
        self.policy.remember_blockage((2.,2.,0.),(8.,2.),.8,10.,self.survey)
        self.assertFalse(self.policy.frontier_cooldowns)

    def test_real_grid_alternative_frontier_selected(self):
        # Two observed branches extend towards unknown space beyond x=8.
        evidence={(x,y):(-1 if x<8 and (y<4 or y>8 or x<3) else
                        0 if x>=8 else 1) for x in range(14) for y in range(13)}
        survey=fixtures.SurveyGrid(SimpleNamespace(evidence=evidence,resolution=1.),[])
        start,goal=(1.5,5.5),(12.5,2.5)
        path,known=survey.route(start,goal,.1,explore=True)
        self.assertFalse(known)
        self.assertTrue(path)
        first=path[-1]
        alternate,known=survey.route(start,goal,.1,explore=True,
                    frontier_avoid=[(first,(5.5,2.5),60.)])
        self.assertFalse(known)
        self.assertTrue(alternate)
        self.assertGreaterEqual(math.dist(alternate[-1],first),2.5)
        self.assertTrue(all(survey.clear(a,b,.1) for a,b in zip([start,*alternate],alternate)))

    def test_blocked_corner_exit_remembers_frontier(self):
        p=self.policy
        p.path=[(2.,2.),(8.,2.)]
        self.survey.clear=lambda a,b,r: b!=(8.,2.)
        request,done=p.navigate(10.,(2.,2.,0.),p.goal,.8,self.survey)
        self.assertTrue(p.frontier_cooldowns)
        self.assertIn('frontier_avoid',self.survey.route.call_args.kwargs)
        self.assertTrue(request.stop)

    def test_phase_change_clears_temporary_memory(self):
        p=self.policy
        p.remember_blockage((2.,2.,0.),(8.,2.),.8,10.,self.survey)
        p.phase_to('Dock at pickup',11.)
        self.assertFalse(p.frontier_cooldowns)

if __name__=='__main__':
    unittest.main()
