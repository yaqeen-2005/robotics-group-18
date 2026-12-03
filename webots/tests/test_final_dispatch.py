"""Dispatch fairness and swept cargo clearance in the final delivery controller."""
from pathlib import Path
import sys
import math
from types import SimpleNamespace
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.extend(str(p) for p in (ROOT/'webots/controllers/pallet_robot', ROOT/'webots',
                                 ROOT/'ros2_ws/src/navigation'))
from delivery import Delivery, line_up_at_dock, select_order
from docking import DOCK_CAMERA_PITCH, DOCK_CAMERA_X, NEAR_STANDOFF, dock_command
from motion_controller import MotionController
from mission_map import SurveyGrid


class DeliveryTests(unittest.TestCase):
    def test_heavy_delivery_from_off_centre_traffic_approach(self):
        # Measured pose when D01's markers became visible during the failed run.
        x,y,yaw = 12.9664,-.8644,-.1855
        motion = MotionController('fragile')  # handling profile of the heavy pallet
        dt = .032
        aligned = False
        centre = (16.,0.)
        for _ in range(2500):
            if not aligned:
                req,aligned = line_up_at_dock((x,y,yaw),centre,-1)
                v,w = req.v,req.w
            else:
                # Project the real D01 marker pair into the simulated camera.
                def marker(side, lateral):
                    dx,dy=16.+NEAR_STANDOFF-x,lateral-y
                    forward = dx*math.cos(yaw)+dy*math.sin(yaw)-DOCK_CAMERA_X
                    left = -dx*math.sin(yaw)+dy*math.cos(yaw)
                    up = -.08
                    c, s = math.cos(DOCK_CAMERA_PITCH), math.sin(DOCK_CAMERA_PITCH)
                    return SimpleNamespace(getModel=lambda:'D01_NEAR_'+side,getPosition=lambda:(
                        c*forward+s*up, left, -s*forward+c*up))
                camera=SimpleNamespace(getRecognitionObjects=lambda:[marker('L',.24),marker('R',-.24)])
                v,w,done = dock_command(camera,'D01')
                if done:
                    break
            v,w = motion.update(v,w,dt)
            x += dt*v*math.cos(yaw)
            y += dt*v*math.sin(yaw)
            yaw += dt*w
            # Every chassis corner alongside the rails must fit the 1.04 m opening.
            for dx in (-.53,.57):
                for dy in (-.475,.475):
                    cx = x+dx*math.cos(yaw)-dy*math.sin(yaw)
                    if abs(cx-16.)<=1.15:
                        self.assertLess(abs(y+dx*math.sin(yaw)+dy*math.cos(yaw)),.52)
        else:
            self.fail('Heavy pallet did not align and reach D01')
        self.assertLess(math.dist((x,y),centre),.022)

    def test_coarse_markers_cannot_complete_docking(self):
        def command(prefix, standoff, distance):
            forward = standoff + distance - DOCK_CAMERA_X
            c, s = math.cos(DOCK_CAMERA_PITCH), math.sin(DOCK_CAMERA_PITCH)
            markers = [SimpleNamespace(getModel=lambda side=side: prefix+side,
                                       getPosition=lambda y=y: (c*forward, y, -s*forward))
                       for side,y in [('L', .24), ('R', -.24)]]
            return dock_command(SimpleNamespace(getRecognitionObjects=lambda: markers),'D01')

        self.assertGreater(command('D01_', .70, 2.)[0], 0.)
        self.assertEqual(command('D01_', .70, 0.), (0., .35, False))
        self.assertEqual(command('D01_NEAR_', NEAR_STANDOFF, 0.), (0., 0., True))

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

    def test_replan_from_reached_corner_with_blocked_exit(self):
        from unittest.mock import Mock
        policy = Delivery()
        pose = (-8.08,-.72,1.465)
        goal = (-8.9,5.5)
        retreat = (-8.08,-1.04)
        policy.goal = goal
        policy.path = [pose[:2],goal]
        survey = SimpleNamespace(clear=lambda a,b,r:b!=goal,
                                 route=Mock(return_value=([retreat,goal],True)))
        command,done = policy.navigate(646.,pose,goal,.871,survey)
        survey.route.assert_called_once()
        self.assertEqual(policy.path[0],retreat)
        self.assertFalse(done)
        self.assertNotEqual(command.w,0.)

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

    def test_new_known_route_supersedes_an_exploration_waypoint(self):
        from unittest.mock import Mock
        policy = Delivery()
        goal = policy.goal = (-8.9,5.5)
        policy.frontier = True
        policy.path = [(-2.96,-1.)]
        near = (-7.92,0.)
        survey = SimpleNamespace(clear=lambda *args:True,observed=lambda xy:True,
                                 route=Mock(return_value=([near,goal],True)))
        policy.navigate(4.,(-8.,-4.,1.57),goal,.871,survey)
        self.assertEqual(policy.path,[near,goal])
        self.assertFalse(policy.frontier)
