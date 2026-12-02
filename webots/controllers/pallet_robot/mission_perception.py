"""Associate actual Webots camera frames with scan bearings and retain observed risks."""
from collections import deque
import json
import math

import numpy as np
from scipy import ndimage

from common.cell_attributes import (BLOCKAGE_PROBABILITY, CONFIDENCE, HUMAN_PROBABILITY,
    SWITCH_COUNT, DOOR_BELIEF, BLOCK_RATE, CellAttributeMap)
from common.door_confirmation import confirm_temporal_doors
from common.event_attributes import apply_new_events
from common.event_store import EventStore, point
from common.human_activity_report import export_human_encounter_regions
from common.temporal_traversability import TemporalTraversabilityLayer


class EncounterMap:
    pitch = .50

    def __init__(self, root, out, camera, start):
        # Storage for observations around deployment, initially entirely unknown.
        self.origin = np.floor(np.array(start[:2])/self.pitch).astype(int) - 256
        self.values = np.zeros((512,512,10), dtype=np.float32)
        self.values[:,:,8] = -1
        self.grid = np.full((512,512), -1, dtype=np.int8)
        self.attributes = CellAttributeMap(512,512,self.values)
        self.temporal = TemporalTraversabilityLayer(self.attributes)
        self.store = EventStore(out/'encounters.sqlite')
        self.run = out.name
        self.out, self.camera = out, camera
        self.last_cell = None
        self.history = deque(maxlen=8)
        self.next_camera = 0.
        self.detector = self.human = self.door = None
        self.person_until = -1.
        self.person_block_xy = None
        self.traffic_sample_time = -math.inf
        try:
            import torch
            from models.human_detection import HumanDetector
            from ml.human_risk import HumanRiskPredictor
            from ml.door_belief import DoorPredictor
            torch.set_num_threads(1)
            self.detector = HumanDetector(str(root/'controllers/yolo_person_probe/yolo26n.pt'))
            self.human, self.door = HumanRiskPredictor(), DoorPredictor()
        except (ImportError, OSError) as exc:
            print('[Perception] Camera/CNN unavailable:', exc, flush=True)
        self.camera.enable(256)
        (out/'perception.json').write_text(json.dumps(dict(origin_cell=self.origin.tolist(),
            resolution_m=self.pitch, camera_model=self.detector is not None)))

    def cell(self, xy):
        return tuple(np.floor(np.asarray(xy)/self.pitch).astype(int)-self.origin)

    def inside(self, cell):
        return all(0 <= v < 512 for v in cell)

    def event(self, kind, xy, job=None):
        cell = self.cell(xy)
        if self.inside(cell):
            self.store.record_event(kind,'AMR01',self.run,self.run,point(*cell),task_id=job)
            apply_new_events(self.store,self.attributes,self.run)

    def camera_sample(self, now, frame, front_ranges=None):
        """Associate current camera boxes with current front-scan returns.

        Keep the existing narrow centre-bearing association for risk events.
        Require stronger range support before withholding a static map hit.
        """
        if not self.detector:
            return None
        image = self.camera.getImage()
        if not image:
            return None
        width, height = self.camera.getWidth(), self.camera.getHeight()
        bgr = np.frombuffer(image,np.uint8).reshape(height,width,4)[:,:,:3].copy()
        ranges = np.asarray(frame.ranges_m if front_ranges is None else front_ranges)
        angles = np.asarray(frame.angles_rad)
        matches, indices = [], set()
        for detection in self.detector.detect(bgr):
            query = detection.to_lidar_query(width,self.camera.getFov(),now)
            bearing = query['bearing_radians']
            near = (abs(angles-bearing)<.045) & np.isfinite(ranges)
            support = ranges[near]
            if not support.size:
                continue
            r = float(np.median(support))
            if not 1.5 <= r <= 4.:
                continue
            matches.append((bearing,r))
            # Require at least two agreeing centre rays, then tag only
            # depth-consistent rays inside the box and within a narrow angle.
            # Never suppress every return in the box or anything behind it.
            consistent = near & (abs(ranges-r)<=.18)
            if np.count_nonzero(consistent)>=2:
                left, _, right, _ = query['box_xyxy']
                focal = width/(2*math.tan(self.camera.getFov()/2))
                lo = math.atan((width/2-right)/focal)
                hi = math.atan((width/2-left)/focal)
                selected = ((angles>=lo) & (angles<=hi) &
                            (abs(angles-bearing)<=.18) & np.isfinite(ranges) &
                            (abs(ranges-r)<=.18))
                indices.update(int(i) for i in np.flatnonzero(selected))
        return matches, indices

    def observe(self, now, mapper, frame, job, front_ranges=None, camera_sample=None):
        pose = mapper.pose
        pos = self.cell(pose[:2])
        if self.inside(pos) and pos != self.last_cell:
            a = self.last_cell or pos
            self.store.record_visited_segment('AMR01',self.run,self.run,a,pos,task_id=job)
            self.last_cell = pos
            apply_new_events(self.store,self.attributes,self.run)
        if self.temporal.last_sample_time is None or now-self.temporal.last_sample_time >= .5:
            raw = mapper.observations
            if raw:
                pts = np.floor((np.array(list(raw))+.5)*mapper.grid.resolution/self.pitch).astype(int)-self.origin
                occupied = np.fromiter(raw.values(), bool)
                legal = ((pts>=0) & (pts<512)).all(axis=1)
                pts, occupied = pts[legal], occupied[legal]
                cells = {tuple(c):False for c in np.unique(pts,axis=0)}
                cells.update({tuple(c):True for c in pts[occupied]})
                self.temporal.update(now,cells)
                xs, ys = pts.T
                self.grid[ys,xs] = 0
                self.grid[ys[occupied],xs[occupied]] = 100
                self.values[ys,xs,CONFIDENCE] = .95
                switches = [c for c in cells if self.values[c[1],c[0],SWITCH_COUNT] > 0]
                if self.door and switches:
                    closest = sorted(switches,key=lambda c: math.dist(c,pos))[:4]
                    self.temporal.predict(self.door,closest)
                confirm_temporal_doors(self.grid,self.attributes,switches)
        if not self.detector or now < self.next_camera:
            return
        self.next_camera = now + 1.
        if camera_sample is None:
            camera_sample = self.camera_sample(now, frame, front_ranges)
        if camera_sample is None:
            return
        associated, _ = camera_sample
        ranges = np.asarray(frame.ranges_m if front_ranges is None else front_ranges)
        matches = []
        blocking = []
        for bearing, r in associated:
            x, y = .52+r*math.cos(bearing), r*math.sin(bearing)
            c, s = math.cos(pose[2]), math.sin(pose[2])
            cell = self.cell((pose[0]+c*x-s*y,pose[1]+s*x+c*y))
            if self.inside(cell):
                matches.append((r,cell))
                self.store.record_human_detection('AMR01',self.run,self.run,cell,distance=r,task_id=job)
                if r < 2.1 and abs(bearing) < .65:
                    self.person_until = now + 1.15
                    blocking.append((r, (pose[0]+c*x-s*y, pose[1]+s*x+c*y)))
        if blocking:
            self.person_block_xy = min(blocking)[1]
        valid = ranges[np.isfinite(ranges)]
        # A successful camera inference with usable range data supports a traffic observation.
        if valid.size:
            self.traffic_sample_time = now
        r = min(matches)[0] if matches else float(valid.min()) if valid.size else math.inf
        self.history.append((bool(matches),math.isfinite(r),min(1.,r/7.),1.5<=r<=7.))
        if matches:
            apply_new_events(self.store,self.attributes,self.run)
            if self.human and len(self.history)==8:
                risk = self.human.predict(np.array(self.history).T)
                for _, (x,y) in matches:
                    self.values[y,x,HUMAN_PROBABILITY] = max(self.values[y,x,HUMAN_PROBABILITY],risk)

    def for_plan(self, survey, radius):
        h,w = survey.raw.shape
        xs = np.floor((np.arange(w)+survey.origin[0]+.5)*survey.res/self.pitch).astype(int)-self.origin[0]
        ys = np.floor((np.arange(h)+survey.origin[1]+.5)*survey.res/self.pitch).astype(int)-self.origin[1]
        values = self.values[np.clip(ys,0,511)[:,None],np.clip(xs,0,511)[None,:]].copy()
        values[(ys<0)|(ys>=512),:] = 0
        values[:,(xs<0)|(xs>=512)] = 0
        values[:,:,CONFIDENCE] = (survey.raw==0)
        values[:,:,BLOCKAGE_PROBABILITY] = np.maximum(values[:,:,BLOCKAGE_PROBABILITY],
            .38*np.clip((radius+.50-survey.distance)/.50,0.,1.))
        spread = max(1,round(1./survey.res))
        values[:,:,HUMAN_PROBABILITY] = ndimage.maximum_filter(values[:,:,HUMAN_PROBABILITY],size=spread)
        self.costly = (values[:,:,HUMAN_PROBABILITY]>.18) | (values[:,:,BLOCKAGE_PROBABILITY]>.18) | (
            values[:,:,DOOR_BELIEF]*values[:,:,BLOCK_RATE]>.25)
        return CellAttributeMap(w,h,values.tolist())

    def smoothing_mask(self, survey, free):
        return free & ~self.costly

    def export(self):
        export_human_encounter_regions(self.store.read_events(), self.grid, self.attributes, self.run,
                                       self.out/'human_regions.json')
