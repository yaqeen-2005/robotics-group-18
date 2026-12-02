"""Raw evidence is retained even when a traversal cannot become a training sample."""
import csv
import unittest
import test_adaptive_traffic_live as fixtures

class TrafficDiagnosticsTests(unittest.TestCase):
    setUp = fixtures.LiveTrafficTests.setUp
    tick = fixtures.LiveTrafficTests.tick
    def test_raw_evidence_survives_interruption(self):
        self.tick(0,.9)
        self.tick(.25,1.05,person_stop=True,person_near=True,actual_v=0.)
        self.tick(.5,1.05,person_stop=True,person_near=True,actual_v=0.)
        self.tick(.75,1.05,person_stop=True,person_near=True,actual_v=0.,eligible=False)
        self.assertEqual(self.live.model.stats((1,0))['visits'],0)
        with (self.out/'traffic_events.csv').open() as f:
            rows=list(csv.DictReader(f))
        self.assertEqual([r['accepted_stationary'] for r in rows],['1','1','0'])
        self.assertEqual(rows[-1]['reason'],'not eligible')
        self.assertEqual(float(rows[-1]['prior_delay_s']),.25)

    def test_stale_perception_rejection_is_visible(self):
        self.tick(0,.9,person_stop=True,actual_v=0.,perception_fresh=False)
        with (self.out/'traffic_events.csv').open() as f:
            rows=list(csv.DictReader(f))
        self.assertEqual(rows[0]['reason'],'stale perception')
        self.assertEqual(rows[0]['accepted_stationary'],'0')
