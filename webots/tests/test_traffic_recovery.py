import math
from pathlib import Path
import sys
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'controllers/final_warehouse'))
from layout import CFG, FORK_OFFSET, SEAT_Z, use_compact_layout
from spill_recovery import Checkpoint, SpillRecovery
from traffic import make_traffic
from traffic_recovery import TrafficRecovery


class DeadlockTests(unittest.TestCase):
    def setUp(self):
        original=patch.dict(CFG)
        original.start()
        self.addCleanup(original.stop)
        use_compact_layout('demo_traffic')
        self.trucks,self.people=make_traffic(18000)

    def test_recorded_worker_and_loaded_truck_escape_stationary_amr(self):
        robot=((-6.2831,-3.3953),.75)
        truck=self.trucks[0]
        truck.phase,truck.loaded,truck.forks='floor_haul',True,.32
        truck.pos,truck.yaw=(-8.4,-5.7024),math.pi/2
        truck.route=[((-8.4,5.),math.pi/2),((-4.,5.),0.)]
        person=self.people[0]
        person.pos,person.target,person.dwell=(-5.1592,-3.9139),robot[0],0.
        recovery=TrafficRecovery()
        log=Mock()
        separated=False
        for tick in range(1,201):
            truck.step(.16,robot,[person.pos],[])
            person.step(.16,robot,[truck],[],[],[(truck.cargo[:2],.85)])
            recovery.update(tick*.16,robot,[person],[truck],[],[],[],log)
            self.assertAlmostEqual(math.dist(truck.pos,truck.cargo[:2]),FORK_OFFSET)
            separated |= math.dist(robot[0],person.pos)>2.5 and math.dist(truck.pos,(-8.4,-5.7024))>3
        self.assertTrue(separated)
        self.assertGreater(math.dist(truck.pos,(-8.4,-5.7024)),3.)

    def test_repeated_worker_relocation_and_no_teleport_into_blocked_zone(self):
        person=self.people[0]
        recovery=TrafficRecovery()
        log=Mock()
        for attempt in range(2):
            before=person.pos
            for tick in range(25*attempt,25*(attempt+1)):
                person.waiting='robot'
                recovery.update(tick,((18.,0.),.8),[person],[],[],[],[],log)
            self.assertGreaterEqual(math.dist(before,person.pos),3+2*attempt)
        self.assertEqual([c.args[0] for c in log.call_args_list].count('traffic_relocated'),2)
        self.assertFalse(recovery.redirect_worker(person,[(person.pos,100.)],[],[],[],3.,True))

    def test_forklift_relocation_keeps_stock_and_remaining_route(self):
        truck=self.trucks[0]
        truck.pos,truck.route,truck.forks,truck.loaded=(3.,-6.),[((3.,6.),math.pi/2)],.32,True
        goal=truck.route[-1]
        self.assertTrue(TrafficRecovery.relocate_truck(truck,[],[],[],3.,[]))
        self.assertEqual(truck.route[-1],goal)
        self.assertAlmostEqual(math.dist(truck.pos,truck.cargo[:2]),FORK_OFFSET)
        self.assertAlmostEqual(truck.cargo[2],SEAT_Z+.32)
        self.assertEqual(truck.trips,0)

    def test_blocked_short_leg_can_relocate_to_reserved_side_berth(self):
        truck=self.trucks[0]
        truck.pos=(4.,1.)
        goal=((4.,1.4),math.pi/2)
        truck.route=[goal]
        self.assertTrue(TrafficRecovery.relocate_truck(truck,[(goal[0],.9)],[],[],5.,[]))
        self.assertGreaterEqual(math.dist(truck.pos,goal[0]),3.5)
        self.assertEqual(truck.route[-1],goal)
        self.assertTrue(truck.dispatcher.diversions[truck.spec['id']])

    @patch('spill_recovery.restore')
    def test_robot_restores_clear_loaded_checkpoint_after_stop_acknowledgement(self,restore):
        rescue=SpillRecovery()
        pose=lambda x,z: ([x,-4.,z],[0,0,1,0])
        safe=Checkpoint(7.,pose(-9.,.14),'A',pose(-9.,.7),.9)
        rescue.history.append(safe)
        f=SimpleNamespace(now=10.,dt=.064,mission='Stopped / A / No travel progress after replanning',
            autonomous=True,motion=dict(received_at=10.,wheel_m_s=0.),body=Mock(),items={'A':Mock()},
            spills=SimpleNamespace(sites={},present=set()),dispatch=SimpleNamespace(deliveries=1,jobs=[]),
            log=Mock(),freight=lambda:[],gates=[])
        f.body.getVelocity.return_value=[0.]*6
        pos=(-6.,-4.,.14)
        with patch('spill_recovery.snapshot',side_effect=[pose(-6.,.14),pose(-6.,.7)]):
            rescue.update(f,pos,.9,[], 'A')
        self.assertEqual(rescue.pending,'stuck_reset')
        rescue.update(f,pos,.9,[], 'A')
        restore.assert_not_called()
        f.motion['rescue_stop']=True
        self.assertEqual(rescue.update(f,pos,.9,[((pos[0],pos[1]),.36)],'A'),safe)
        self.assertEqual([c.args for c in restore.call_args_list],[(f.body,safe.body),(f.items['A'],safe.cargo)])
        self.assertEqual((rescue.epoch,rescue.spill_rescues),(1,0))
        f.now=16.
        f.mission='Stopped / A / No reachable route or frontier'
        self.assertFalse(rescue.request_stuck_reset(f,pos,.9,[], 'A'))
