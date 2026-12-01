"""Exercise an autonomous keepout stop with a loaded dry checkpoint."""
from pathlib import Path
import sys
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'controllers/final_warehouse'))
from spill_recovery import Checkpoint, SpillRecovery


class SpillTests(unittest.TestCase):
    @patch('spill_recovery.restore')
    @patch('spill_recovery.wet_tyres',return_value=(False,True))
    def test_stationary_wet_wheel_recovers_same_pallet(self, wet, restore):
        rescue = SpillRecovery()
        point = Checkpoint(1., ([-4.,0.,.14],[0,0,1,0]), 'A',
                           ([-4.,0.,.7],[0,0,1,0]), 1.2)
        rescue.history.append(point)
        spill = dict(id='wet',center=[0,0],size=[1,1])
        facility = SimpleNamespace(spills=SimpleNamespace(sites={'wet':spill},present={'wet'},report=Mock()),
            body=Mock(),items={'A':Mock()},dt=.016,autonomous=True,log=Mock(),gates=[],freight=lambda:[],
            motion=dict(wheel_m_s=0.),dispatch=SimpleNamespace(jobs=[SimpleNamespace(ident='A',phase='in_transit')]))
        for t in (5.,8.1,8.3):
            facility.now = facility.motion['received_at'] = t
            facility.motion['rescue_stop'] = t==8.3
            rescue.update(facility,(0,0,.14),1.,[],None)
        facility.spills.report.assert_called_once_with('wet',True)
        self.assertEqual(rescue.epoch,1)
        restore.assert_any_call(facility.body,point.body)
        restore.assert_any_call(facility.items['A'],point.cargo)
