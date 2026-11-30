"""Live warehouse-frame map, built solely from range scans and wheel increments."""
from collections import deque
import math

import numpy as np
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

from astar.a_star import plan_path
from common.clearance import segment_clear, shortcut
from exploration.frontier import find_frontiers
from localization.live_mapping import LiveMapper
from localization.mapping import OccupancyMapper


def integrate(pose, before, after):
    angle = pose[2] - before[2]
    c, s = math.cos(angle), math.sin(angle)
    dx, dy = after[0]-before[0], after[1]-before[1]
    return (pose[0]+c*dx-s*dy, pose[1]+s*dx+c*dy,
            math.remainder(pose[2]+after[2]-before[2], math.tau))


class TrackedMap(LiveMapper):
    """Share the team's scan matcher, inverse sensor model and calibrated odometry."""
    def __init__(self, start, scanners, resolution=.16):
        def scanner(device, x, y, yaw):
            return OccupancyMapper(dict(translation_m=[x, y, .13], yaw_rad=yaw,
                horizontal_resolution=device.getHorizontalResolution(), horizontal_fov_rad=device.getFov(),
                min_range_m=device.getMinRange(), max_range_m=device.getMaxRange()), resolution)
        self.scanners = [scanner(*mount) for mount in scanners]
        self.grid = self.scanners[0]
        for device in self.scanners[1:]:
            device.evidence = self.grid.evidence
        self.pose = tuple(start)
        self.previous = (0., 0., 0.)
        self.history = deque(maxlen=6500)
        self.journal = deque(maxlen=160)
        self.last_scan = -math.inf
        self.last_pose = None
        self.frames = 0
        self.observations = {}

    def predict(self, now, odometry):
        self.pose = integrate(self.pose, self.previous, odometry)
        self.previous = odometry
        if not self.history or now - self.history[-1][0] >= .064 - 1e-6:
            self.history.append((now, self.pose))

    def observe(self, now, scans):
        if now - self.last_scan < .42:
            return False
        moved = (self.last_pose is not None and (math.dist(self.pose[:2], self.last_pose[:2]) > .12
                 or abs(math.remainder(self.pose[2]-self.last_pose[2], math.tau)) > .08))
        if moved:
            self.pose = self.align(self.pose, scans[0])
        undo = {}
        self.observations.clear()
        for device, scan in zip(self.scanners,scans):
            free, hits = device.update(self.pose, scan, clear_to_max=True, undo=undo)
            self.observations.update(dict.fromkeys(free, False))
            self.observations.update(dict.fromkeys(hits, True))
        # The occupied chassis is itself evidence of a traversed patch of floor.
        cx, cy = self.grid.cell(*self.pose[:2])
        reach = math.ceil(.48/self.grid.resolution)
        for dy in range(-reach, reach+1):
            for dx in range(-reach, reach+1):
                if math.hypot(dx,dy)*self.grid.resolution <= .46:
                    pt = cx+dx, cy+dy
                    undo.setdefault(pt, self.grid.evidence.get(pt))
                    self.grid.evidence[pt] = -8
        self.journal.append((now, undo))
        self.frames += 1
        self.last_scan, self.last_pose = now, self.pose
        return True

    def restore_estimate(self, time_s, odometry):
        if not self.history or time_s < self.history[0][0]-.08:
            return False
        self.pose = min(self.history, key=lambda item: abs(item[0]-time_s))[1]
        if self.journal and time_s < self.journal[0][0] and len(self.journal) == self.journal.maxlen:
            self.grid.evidence.clear()
            self.journal.clear()
        while self.journal and self.journal[-1][0] > time_s:
            for cell, value in self.journal.pop()[1].items():
                if value is None:
                    self.grid.evidence.pop(cell, None)
                else:
                    self.grid.evidence[cell] = value
        self.previous = odometry
        self.last_scan, self.last_pose = -math.inf, None
        self.history.clear()
        return True


class SurveyGrid:
    """Planning snapshot bounded by observations, with a separately updated spill mask."""
    def __init__(self, mapper, spills, risks=None):
        evidence = mapper.evidence
        keys = np.asarray(list(evidence), dtype=int)
        self.res = mapper.resolution
        self.origin = keys.min(axis=0) - 2
        width, height = keys.max(axis=0) - self.origin + 3
        self.raw = np.full((height, width), -1, dtype=np.int8)
        x, y = (keys - self.origin).T
        values = np.fromiter(evidence.values(), dtype=np.int16)
        self.raw[y, x] = np.where(values < 0, 0, np.where(values > 0, 100, -1))
        self.distance = ndimage.distance_transform_edt(self.raw == 0) * self.res
        self.spills = spills
        yy, xx = np.ogrid[:height, :width]
        for spill in spills:
            cx, cy = spill['center']
            w, h = spill['size']
            dx = np.maximum(0.,abs((xx+self.origin[0]+.5)*self.res-cx)-w/2)
            dy = np.maximum(0.,abs((yy+self.origin[1]+.5)*self.res-cy)-h/2)
            self.distance = np.minimum(self.distance,np.hypot(dx,dy))
        self.risks = risks
        self._frontiers = None

    def xy(self, cell):
        return tuple((v + o + .5) * self.res for v, o in zip(cell, self.origin))

    def cell(self, xy):
        return tuple(int(math.floor(v/self.res)-o) for v, o in zip(xy, self.origin))

    def mask(self, radius):
        return self.distance >= radius + self.res / math.sqrt(2)

    def inside(self, cell):
        return 0 <= cell[0] < self.raw.shape[1] and 0 <= cell[1] < self.raw.shape[0]

    @staticmethod
    def travel_distances(free, origin):
        indices = np.arange(free.size,dtype=np.int32).reshape(free.shape)
        horizontal = indices[:,:-1][free[:,:-1] & free[:,1:]]
        vertical = indices[:-1][free[:-1] & free[1:]]
        a = np.concatenate((horizontal,vertical))
        b = np.concatenate((horizontal+1,vertical+free.shape[1]))
        graph = coo_matrix((np.ones(len(a)),(a,b)),shape=(free.size,free.size)).tocsr()
        return dijkstra(graph,directed=False,indices=indices[origin[1],origin[0]],unweighted=True).reshape(free.shape)

    def frontier_distances(self, dest, radius):
        """Estimate remaining travel around observed walls to rank exploration goals."""
        if not self.inside(dest):
            return None
        distance = ndimage.distance_transform_edt(self.raw != 100)*self.res
        free = distance >= radius+self.res/math.sqrt(2)
        for spill in self.spills:
            yy,xx = np.ogrid[:free.shape[0],:free.shape[1]]
            x,y = spill['center']
            w,h = spill['size']
            dx = np.maximum(0.,abs((xx+self.origin[0]+.5)*self.res-x)-w/2)
            dy = np.maximum(0.,abs((yy+self.origin[1]+.5)*self.res-y)-h/2)
            free &= np.hypot(dx,dy)>=radius+self.res/math.sqrt(2)
        if not free[dest[1],dest[0]]:
            return None
        return self.travel_distances(free,dest)*self.res

    def route(self, start, goal, radius, *, explore=False, visited=()):
        free = self.mask(radius)
        source, dest = self.cell(start), self.cell(goal)
        if not self.inside(source):
            return [], False
        entry = []
        if not free[source[1],source[0]]:
            # Scan correction can put a safe physical pose on the edge of a raster
            # cell. Validate the entire short exit against the measured cell boxes.
            yy,xx = np.nonzero(free)
            near = (xx-source[0])**2+(yy-source[1])**2 <= (.65/self.res)**2
            candidates = sorted(zip(xx[near],yy[near]),key=lambda c:math.dist(start,self.xy(c)))
            for candidate in candidates:
                if self.short_exit_clear(start,self.xy(candidate),radius):
                    source = candidate
                    entry = [self.xy(source)]
                    break
            else:
                return [],False
        labels, _ = ndimage.label(free)
        reachable = labels == labels[source[1],source[0]]
        direct = self.inside(dest) and reachable[dest[1],dest[0]]
        if not direct:
            if not explore:
                return [], False
            if self._frontiers is None:
                self._frontiers = find_frontiers(self.raw.tolist())
            if not self._frontiers:
                return [], False
            # Stage on the explored side, a full footprint away from unknown space.
            nearest = ndimage.distance_transform_edt(~reachable, return_distances=False, return_indices=True)
            fx, fy = np.array(self._frontiers).T
            ys, xs = nearest[:, fy, fx]
            keep = np.hypot(xs-fx, ys-fy)*self.res < radius + 1.1
            observed = self.raw == 0
            candidates = {(x,y) for x,y,tx,ty in zip(xs[keep],ys[keep],fx[keep],fy[keep])
                          if segment_clear(observed,(x,y),(tx,ty))}
            travel = self.travel_distances(reachable,source)*self.res
            remaining = self.frontier_distances(dest,radius)
            if remaining is not None and not any(np.isfinite(remaining[y,x]) for x,y in candidates):
                remaining = None
            def score(cell):
                xy = self.xy(cell)
                if math.dist(start, xy) < .85 or any(math.dist(xy, v) < 1.65 for v in visited):
                    return math.inf
                distance = remaining[cell[1],cell[0]] if remaining is not None else math.dist(xy,goal)
                return distance + .85*travel[cell[1],cell[0]]
            if not candidates:
                return [], False
            dest = min(sorted(candidates), key=score)
            if not math.isfinite(score(dest)):
                return [], False
        grid = np.where(free, 0, 100).tolist()
        attributes = self.risks.for_plan(self,radius) if self.risks else None
        cells = plan_path(grid, source, dest, attributes)
        if not cells:
            return [], False
        # Preserve detours chosen for encounter risk while straightening clear segments.
        roomy = self.distance >= radius + self.res/math.sqrt(2) + .23
        smooth_free = self.risks.smoothing_mask(self, roomy) if self.risks else roomy
        corners = shortcut(cells, smooth_free)
        # Consecutive points on the same straight run trace the identical swept
        # segment. Keep its endpoint so speed control does not brake at every cell.
        straight = []
        for point in corners:
            if len(straight)>=2:
                a,b = straight[-2:]
                dx,dy = b[0]-a[0],b[1]-a[1]
                ex,ey = point[0]-b[0],point[1]-b[1]
                if dx*ey==dy*ex and dx*ex+dy*ey>0:
                    straight.pop()
            straight.append(point)
        path = entry + [self.xy(c) for c in straight[1:]]
        if direct:
            path.append(tuple(goal))
        return path, bool(direct)

    def clear(self, a, b, radius):
        return (segment_clear(self.mask(radius), self.cell(a), self.cell(b))
                or (math.dist(a,b)<.7 and self.short_exit_clear(a,b,radius)))

    def short_exit_clear(self,a,b,radius):
        step = .032
        margin = radius+step/2
        lo = self.cell((min(a[0],b[0])-margin,min(a[1],b[1])-margin))
        hi = self.cell((max(a[0],b[0])+margin,max(a[1],b[1])+margin))
        if not self.inside(lo) or not self.inside(hi):
            return False
        y,x = np.nonzero(self.raw[lo[1]:hi[1]+1,lo[0]:hi[0]+1] != 0)
        cx = (x+lo[0]+self.origin[0]+.5)*self.res
        cy = (y+lo[1]+self.origin[1]+.5)*self.res
        for t in np.linspace(0,1,1+max(1,math.ceil(math.dist(a,b)/step))):
            px,py = a[0]+t*(b[0]-a[0]),a[1]+t*(b[1]-a[1])
            if np.any(np.hypot(np.maximum(0.,abs(cx-px)-self.res/2),
                               np.maximum(0.,abs(cy-py)-self.res/2)) < margin):
                return False
            for spill in self.spills:
                ex,ey = (max(0.,abs(v-c)-size/2) for v,c,size in zip((px,py),spill['center'],spill['size']))
                if math.hypot(ex,ey)<margin:
                    return False
        return True
