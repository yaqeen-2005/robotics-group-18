"""Optional traffic-delay learner and adapter for the existing risk-aware A*.

No Webots devices, ground truth, shared controller changes or model training.
Coordinates are in the localisation frame, not cropped survey-grid indices.
"""
from collections import defaultdict, deque
import math

import numpy as np
from astar.a_star import DEFAULT_WEIGHTS, plan_path
from common.cell_attributes import BLOCKAGE_PROBABILITY, CONFIDENCE, CellAttributeMap


class TrafficDelayMap:
    """Recent completed traversals of each tile; zero-delay visits count too."""

    def __init__(self, pitch=1.0, window=12, min_visits=2):
        if not math.isfinite(pitch) or pitch <= 0:
            raise ValueError('pitch must be positive and finite')
        if not isinstance(window, int) or not isinstance(min_visits, int) or not 1 <= min_visits <= window:
            raise ValueError('require 1 <= min_visits <= window')
        self.pitch = pitch
        self.window = window
        self.min_visits = min_visits
        self._visits = defaultdict(lambda: deque(maxlen=window))

    def cell(self, xy):
        return tuple(math.floor(float(v)/self.pitch) for v in xy[:2])

    def record(self, cell, delay_s):
        """Record one completed traversal, not one simulator timestep."""
        delay_s = float(delay_s)
        if not math.isfinite(delay_s) or delay_s < 0:
            raise ValueError('delay must be finite and nonnegative')
        self._visits[tuple(cell)].append(delay_s)

    def stats(self, cell):
        samples = self._visits.get(tuple(cell), ())
        n = len(samples)
        return dict(visits=n, stops=sum(v > 0 for v in samples),
                    mean_delay_s=sum(samples)/n if n else None,
                    stop_probability=sum(v > 0 for v in samples)/n if n else None)

    def delay(self, cell):
        stats = self.stats(cell)
        # Insufficient observations contribute no *learned* penalty, not proof of safety.
        return stats['mean_delay_s'] if stats['visits'] >= self.min_visits else 0.

    def delay_grid(self, shape, origin, resolution):
        """Expected seconds per fine-grid step, apportioned over a coarse tile."""
        if not math.isfinite(resolution) or resolution <= 0:
            raise ValueError('resolution must be positive and finite')
        h, w = shape
        xs = np.floor((np.arange(w)+origin[0]+.5)*resolution/self.pitch).astype(int)
        ys = np.floor((np.arange(h)+origin[1]+.5)*resolution/self.pitch).astype(int)
        result = np.zeros((h,w), dtype=float)
        for x,y in self._visits:
            delay = self.delay((x,y))
            if delay:
                result[np.ix_(ys == y, xs == x)] = delay*resolution/self.pitch
        return result


class TraversalObserver:
    """Collect samples from consecutive eligible localisation/traffic observations.

    `traffic_stop` must be an independently identified traffic-caused stop,
    not merely zero velocity. Call reset at recovery, phase change or invalid data.
    A tile is recorded on exit to an adjacent tile; the initial partial tile and
    uncompleted samples are discarded. No credit for periods without observations.
    """

    def __init__(self, model, max_gap_s=.5):
        if not math.isfinite(max_gap_s) or max_gap_s <= 0:
            raise ValueError('max_gap_s must be positive and finite')
        self.model, self.max_gap_s = model, max_gap_s
        self.reset()

    def reset(self):
        self.previous = None
        self.delay_s = 0.
        self.entered = False

    def observe(self, now, xy, *, eligible, traffic_stop):
        if not eligible or not all(math.isfinite(v) for v in (now,*xy[:2])):
            self.reset()
            return
        cell = self.model.cell(xy)
        if self.previous is not None:
            time, prior, stopped = self.previous
            dt = now-time
            if dt <= 0 or dt > self.max_gap_s or sum(abs(a-b) for a,b in zip(cell,prior)) > 1:
                self.reset()
            else:
                if stopped:
                    self.delay_s += dt
                if cell != prior:
                    if self.entered:
                        self.model.record(prior, self.delay_s)
                    self.entered = True
                    self.delay_s = 0.
        self.previous = now,cell,bool(traffic_stop)


def plan_with_delays(grid, start, goal, model, *, origin=(0,0), resolution=1.,
                     speed=.45, attributes=None, weights=None, **kwargs):
    """Add expected delay to existing A* without editing its shared implementation.

    A* expresses cost in distance-weight units. A step of length r costs D;
    seconds of delay therefore cost D * speed / r per second. The temporary
    blockage channel encodes the original blockage cost PLUS this additive cost.
    Its weight is rescaled to keep attribute values within [0,1]. No source
    attributes, masks, cargo limits or default weights are changed.
    """
    if not math.isfinite(speed) or speed <= 0:
        raise ValueError('speed must be positive and finite')
    active = DEFAULT_WEIGHTS.copy()
    if weights is not None:
        active.update(weights)
    shape = (len(grid), len(grid[0]))
    delay_s = model.delay_grid(shape,origin,resolution)
    if not np.any(delay_s):
        return plan_path(grid,start,goal,attributes,weights,**kwargs)
    distance = active['distance']
    if not math.isfinite(distance) or distance <= 0:
        raise ValueError('adaptive mode requires positive distance weight')
    if attributes is not None and (attributes.width,attributes.height) != (shape[1],shape[0]):
        raise ValueError('attribute dimensions do not match grid dimensions')
    if attributes is None:
        values = np.zeros((*shape,4), dtype=float)
        values[:,:,CONFIDENCE] = 1.
    else:
        values = np.array(attributes.values,dtype=float,copy=True)
    extra = delay_s*speed/resolution*distance
    old_weight = active['blockage']
    if not math.isfinite(old_weight) or old_weight < 0:
        raise ValueError('blockage weight must be finite and nonnegative')
    new_weight = old_weight+float(extra.max())
    values[:,:,BLOCKAGE_PROBABILITY] = (old_weight*values[:,:,BLOCKAGE_PROBABILITY]+extra)/new_weight
    active['blockage'] = new_weight
    adapted = CellAttributeMap(shape[1],shape[0],values.tolist())
    return plan_path(grid,start,goal,adapted,active,**kwargs)
