import json
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'controllers' / 'pallet_robot'))
from warehouse_cargo import WarehouseCargoState
from cargo_motion_gate import CargoMotionGate


def order(ident='ORDER_0001', profile='fragile', status='ready'):
    return dict(id=ident, profile=profile, status=status)


def status(seq, now, *orders):
    return dict(type='warehouse_status', schema_version=1, frame='warehouse',
                seq=seq, simulation_time_s=now, output_pallets=list(orders), gates=[])


class FakeReceiver:
    def __init__(self, packets):
        self.packets = list(packets)

    def getQueueLength(self):
        return len(self.packets)

    def getString(self):
        return self.packets[0]

    def nextPacket(self):
        self.packets.pop(0)


class WarehouseCargoTests(unittest.TestCase):
    def setUp(self):
        self.state = WarehouseCargoState()
        self.gate = CargoMotionGate()

    def ingest(self, seq, now, *orders):
        self.state.ingest(status(seq, now, *orders), now)

    def load(self, now, height=0):
        return self.state.load(now, height)[0]

    def drive(self, now, height=0, stopped=True, lift=False):
        return self.gate.update(.60, .50, 10., confirmed_load=self.load(now, height),
                                stationary=stopped, lift_moving=lift)

    def test_startup_waits_then_empty(self):
        self.assertEqual(self.drive(0), (0, 0))
        self.ingest(0, .1, order())
        self.assertEqual(self.load(.1), 'empty')
        self.assertEqual(self.drive(.1), (0, 0))
        self.assertEqual(self.drive(.2, stopped=False), (.6, .5))

    def test_raised_unconfirmed_pickup_blocks(self):
        self.ingest(0, 1, order())
        self.assertIsNone(self.load(1, .25))
        self.assertEqual(self.drive(1, .25), (0, 0))
        self.assertEqual(self.load(1, 0), 'empty')

    def test_pickup_and_delivery_retreat(self):
        self.ingest(0, 1, order())
        self.drive(1)
        self.assertEqual(self.drive(1.1, .2, lift=True), (0, 0))
        self.ingest(1, 1.2, order(status='in_transit'))
        self.assertEqual(self.drive(1.2, .3, lift=True), (0, 0))
        self.assertEqual(self.drive(1.3, .3), (0, 0))
        self.assertEqual(self.drive(1.4, .3, stopped=False), (.25, .2))
        # Lower at dock; dispatch still says in transit until robot backs out.
        self.assertEqual(self.drive(1.5, .15, lift=True), (0, 0))
        self.assertEqual(self.drive(1.6, 0), (0, 0))
        self.assertEqual(self.drive(1.7, 0, stopped=False), (.25, .2))
        self.ingest(2, 1.8, order(status='delivered'))
        self.assertEqual(self.drive(1.8, stopped=False), (0, 0))
        self.assertEqual(self.drive(1.9), (0, 0))
        self.assertEqual(self.drive(2.0, stopped=False), (.6, .5))

    def test_all_profiles_and_aliases(self):
        for profile, limits in [('standard', (.45,.4)), ('wide',(.4,.3)),
                                ('long',(.4,.3)), ('heavy',(.25,.2)), ('fragile',(.25,.2))]:
            with self.subTest(profile=profile):
                self.setUp()
                self.ingest(0, 1, order(profile=profile, status='in_transit'))
                self.assertEqual(self.drive(1, .3), (0,0))
                self.assertEqual(self.drive(1.1, .3, stopped=False), limits)

    def test_stale_stops_and_fresh_rearms(self):
        self.ingest(0, 1, order(status='in_transit'))
        self.drive(1, .3)
        self.assertEqual(self.drive(1.1, .3), (.25,.2))
        self.assertEqual(self.drive(2.3, .3, stopped=False), (0,0))
        self.ingest(1, 2.4, order(status='in_transit'))
        self.assertEqual(self.drive(2.4, .3, stopped=False), (0,0))
        self.assertEqual(self.drive(2.5, .3), (0,0))
        self.assertEqual(self.drive(2.6, .3, stopped=False), (.25,.2))

    def test_missing_order_cannot_reset_to_empty(self):
        self.ingest(0, 1, order(status='in_transit'))
        self.ingest(1, 1.5)
        self.assertIsNone(self.load(1.5))
        self.ingest(2, 2)
        self.assertIsNone(self.load(2))
        self.ingest(3, 2.5, order(status='delivered'))
        self.assertEqual(self.load(2.5), 'empty')

    def test_multiple_active_orders_block(self):
        self.ingest(0, 1, order(status='in_transit'), order('ORDER_0002', 'wide','in_transit'))
        self.assertIsNone(self.load(1,.3))

    def test_wrong_profile_or_identity_blocks(self):
        self.ingest(0, 1, order(status='in_transit'))
        self.ingest(1, 1.5, order(profile='standard', status='in_transit'))
        self.assertIsNone(self.load(1.5,.3))
        self.ingest(2, 2, order('ORDER_0002', 'fragile', 'in_transit'))
        self.assertIsNone(self.load(2,.3))

    def test_replay_does_not_overwrite_or_refresh(self):
        self.ingest(1, 1, order(status='in_transit'))
        self.ingest(0, 1.5)
        self.assertEqual(self.load(1.5,.3),'fragile')
        self.assertIsNone(self.load(2.3,.3))

    def test_invalid_status_blocks_and_recovers(self):
        self.ingest(0, 1)
        self.ingest(1, 1.1, order(profile='bogus'))
        self.assertIsNone(self.load(1.1))
        self.ingest(2, 1.2)
        self.assertEqual(self.load(1.2),'empty')
        self.assertIsNone(self.load(1.2,float('nan')))

    def test_receiver_drains_and_preserves_replies(self):
        reply = dict(type='command_result', ok=True)
        rx = FakeReceiver([json.dumps(status(0, 1)), json.dumps(reply),
                           json.dumps(status(1, 1.1, order(status='in_transit')))])
        self.assertEqual(self.state.poll(rx, 1.1), [reply])
        self.assertEqual(rx.getQueueLength(),0)
        self.assertEqual(self.load(1.1,.3),'fragile')
        self.state.poll(FakeReceiver(['not json']),1.2)
        self.assertIsNone(self.load(1.2,.3))

    def test_nonfinal_schema_and_old_timestamps_block(self):
        msg = status(0,1)
        del msg['gates']
        self.state.ingest(msg,1)
        self.assertIsNone(self.load(1))
        self.state.ingest(status(1,1),3)
        self.assertIsNone(self.load(3))
        self.state.ingest(status(2,5),3)
        self.assertIsNone(self.load(3))


if __name__ == '__main__':
    unittest.main()
