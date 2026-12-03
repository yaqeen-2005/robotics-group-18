"""Safety and integration checks for the pedestrian-specific occupancy layer."""
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.extend(map(str, (ROOT, ROOT/'controllers/pallet_robot',
    ROOT.parent/'ros2_ws/src/navigation', ROOT.parent/'ros2_ws/src/camera')))
from localization.mapping import OccupancyMapper
from mission_map import SurveyGrid, TrackedMap
from mission_perception import EncounterMap
from models.human_detection import HumanDetection


def mapper(n=1, resolution=.2):
    return OccupancyMapper(dict(translation_m=[0.,0.,.13], yaw_rad=0.,
        horizontal_resolution=n, horizontal_fov_rad=.2, min_range_m=.01,
        max_range_m=5.), resolution)


def scan(g, t, ranges, tagged=()):
    moving=set()
    free,hits=g.update((0.,0.,0.),ranges,clear_to_max=True,
                       dynamic_indices=tagged,dynamic_hits=moving)
    g.update_dynamic_layer(t,free,hits,moving)
    return free,hits,moving


class DynamicMappingTests(unittest.TestCase):
    def test_person_stays_out_of_static_evidence_but_blocks_ray(self):
        g=mapper()
        free,hits,moving=scan(g,0,[2.1],(0,))
        target=g.cell(2.1,0.)
        self.assertEqual(hits,{target})
        self.assertEqual(moving,hits)
        self.assertNotIn(target,free)
        self.assertNotIn(target,g.evidence)
        self.assertNotIn(g.cell(3.,0.),g.evidence)
        self.assertGreater(g.planning_evidence()[target],0)
        snap=g.snapshot((0,0.,0.,0.))
        self.assertIn(list(target),snap['dynamic_obstacles']['active'])
        self.assertFalse(snap['dynamic_obstacles']['static_positive'])

    def test_expired_previously_free_cell_becomes_unknown_until_ray_clears(self):
        g=mapper()
        target=g.cell(2.1,0.)
        g.evidence[target]=-8
        scan(g,0,[2.1],(0,))
        self.assertEqual(g.evidence[target],-8)
        g.update_dynamic_layer(3,[],[],[])
        self.assertEqual(g.planning_evidence()[target],0)
        self.assertIn(list(target),g.snapshot((3,0.,0.,0.))['dynamic_obstacles']['unconfirmed_clear'])
        scan(g,4,[4.2])
        self.assertNotIn(target,g.dynamic_cells)
        self.assertLess(g.planning_evidence()[target],0)

    def test_existing_wall_not_erased_even_after_timeout(self):
        g=mapper()
        target=g.cell(2.1,0.)
        scan(g,0,[2.1])
        self.assertEqual(g.evidence[target],3)
        scan(g,1,[2.1],(0,))
        g.update_dynamic_layer(5,[],[],[])
        self.assertEqual(g.evidence[target],3)
        self.assertEqual(g.planning_evidence()[target],3)
        self.assertIn(list(target),g.snapshot((5,0.,0.,0.))['dynamic_obstacles']['static_positive'])

    def test_static_hit_in_same_cell_wins_over_tagged_beam(self):
        g=mapper(2, resolution=1.)
        # Both endpoints have positive y when the pose is shifted from the grid boundary.
        moving=set()
        free,hits=g.update((0.,.5,0.),[2.1,2.1],dynamic_indices=(0,),dynamic_hits=moving)
        self.assertEqual(hits,moving)
        self.assertEqual(len(hits),1)
        target=next(iter(hits))
        self.assertGreater(g.evidence[target],0)
        g.update_dynamic_layer(0,free,hits,moving)
        g.update_dynamic_layer(1,{target},{target},set())
        self.assertIn(target,g.dynamic_cells)

    def test_unknown_or_expired_dynamic_cells_are_not_executable(self):
        g=mapper(resolution=.5)
        for x in range(20):
            for y in range(10):
                g.evidence[x,y]=-8
        target=(10,5)
        g.update_dynamic_layer(0,[],[],[target])
        s=SurveyGrid(g,[])
        i,j=s.cell((5.25,2.75))
        self.assertEqual(s.raw[j,i],100)
        self.assertFalse(s.mask(.1)[j,i])
        g.update_dynamic_layer(3,[],[],[])
        s=SurveyGrid(g,[])
        self.assertEqual(s.raw[j,i],-1)
        self.assertFalse(s.mask(.1)[j,i])
        g.update_dynamic_layer(4,[target],[],[])
        s=SurveyGrid(g,[])
        self.assertTrue(s.mask(.1)[j,i])

    def test_tracked_mapper_uses_separate_layer_and_keeps_raw_hit(self):
        lidar=SimpleNamespace(getHorizontalResolution=lambda:1,getFov=lambda:.2,
            getMinRange=lambda:.01,getMaxRange=lambda:5.)
        tracked=TrackedMap((0.,0.,0.),[(lidar,0.,0.,0.)],resolution=.2)
        self.assertTrue(tracked.observe(0.,[[2.1]],dynamic_indices={0}))
        cell=tracked.grid.cell(2.1,0.)
        self.assertNotIn(cell,tracked.grid.evidence)
        self.assertTrue(tracked.observations[cell])
        self.assertEqual(tracked.grid.dynamic_scan_summary,(1,0,1,0,0))
        self.assertTrue(tracked.observe(1.,[[4.2]],dynamic_indices=set()))
        self.assertNotIn(cell,tracked.grid.dynamic_cells)
        self.assertEqual(tracked.grid.dynamic_scan_summary,(0,1,0,0,0))
        self.assertLess(tracked.grid.evidence[cell],0)

    def test_camera_association_does_not_tag_background_depth(self):
        camera=SimpleNamespace(getImage=lambda:bytes(100*20*4),getWidth=lambda:100,
            getHeight=lambda:20,getFov=lambda:1.)
        risks=EncounterMap.__new__(EncounterMap)
        risks.camera=camera
        risks.detector=SimpleNamespace(detect=lambda _: [HumanDetection((35,0,65,19),.95)])
        angles=(-.25,-.10,-.03,0.,.03,.10,.25)
        frame=SimpleNamespace(ranges_m=(2.,4.,2.,2.,2.,2.05,2.),angles_rad=angles)
        associated,indices=risks.camera_sample(0,frame)
        self.assertEqual(associated,[(0.,2.)])
        self.assertEqual(indices,{2,3,4,5})
        risks.detector=None
        self.assertIsNone(risks.camera_sample(1,frame))

    def test_no_camera_or_tags_preserves_static_mapping(self):
        g=mapper()
        target=g.cell(2.1,0.)
        g.update((0.,0.,0.),[2.1])
        g.update((0.,0.,0.),[2.1])
        self.assertEqual(g.evidence[target],6)
        self.assertEqual(g.planning_evidence(),g.evidence)
        self.assertFalse(g.dynamic_cells)
        self.assertNotIn('dynamic_obstacles',g.snapshot((1,0.,0.,0.)))

if __name__=='__main__':
    unittest.main()
