"""Opt-in native mission integration of the empirical traffic-delay learner."""
import csv
from collections import defaultdict, deque
import math
import os
from pathlib import Path

import numpy as np

from adaptive_traffic import TrafficDelayMap, plan_with_delays
from astar.a_star import plan_path

TRAVEL_PHASES = ('Travel to pickup', 'Travel to delivery', 'Return to parking')


def enabled(world, setting=None):
    """Default on only in the dedicated demo; explicit 0/1 for comparisons."""
    setting = os.getenv('G18_ADAPTIVE_TRAFFIC') if setting is None else setting
    if setting not in (None, '0', '1'):
        raise ValueError('G18_ADAPTIVE_TRAFFIC must be 0 or 1')
    return (Path(world).stem == 'demo_adaptive_traffic') if setting is None else setting == '1'


class _LoggedMap(TrafficDelayMap):
    """Keep completed-visit statistics distinct from censored delay evidence."""
    def __init__(self, log, partial_log):
        super().__init__()
        self.log, self.partial_log = log, partial_log
        self.cost_samples = defaultdict(lambda: deque(maxlen=self.window))

    def record(self, cell, delay_s):
        super().record(cell, delay_s)
        self.cost_samples[tuple(cell)].append((float(delay_s), True))
        self.log(cell, delay_s, self.stats(cell))

    def record_partial(self, cell, delay_s):
        if not math.isfinite(delay_s) or delay_s <= 0:
            return
        cell = tuple(cell)
        self._visits[cell]  # Ensure inherited delay_grid includes partial-only tiles.
        self.cost_samples[cell].append((float(delay_s), False))
        self.partial_log(cell, delay_s)

    def cost_stats(self, cell):
        samples = self.cost_samples.get(tuple(cell), ())
        return len(samples), sum(not complete for _,complete in samples)

    def delay(self, cell):
        samples = self.cost_samples.get(tuple(cell), ())
        # Interrupted waits are lower bounds, not completed traversal outcomes.
        # This is an empirical routing heuristic, not an unbiased expected delay.
        return sum(d for d,_ in samples)/len(samples) if len(samples) >= self.min_visits else 0.


class _LiveObserver:
    """Retain verified intervals across interruptions in the same tile.

    A visit is counted once, on an observed exit or the end of a travel leg.
    Missing observations invalidate completeness, but not previously measured
    positive waiting time. No elapsed time is credited across an interruption.
    """
    def __init__(self, model, max_gap_s=.5):
        self.model, self.max_gap_s = model, max_gap_s
        self.cell, self.previous = None, None
        self.delay_s, self.entered = 0., False

    def reset(self):
        # Interrupt the current traversal without losing its verified evidence.
        self.previous = None
        self.entered = False

    def finish(self, complete=False):
        if self.cell is not None:
            if complete and self.entered:
                self.model.record(self.cell, self.delay_s)
            elif self.delay_s > 0:
                self.model.record_partial(self.cell, self.delay_s)
        self.cell, self.previous = None, None
        self.delay_s, self.entered = 0., False

    def observe(self, now, xy, *, eligible, traffic_stop):
        if not eligible or not all(math.isfinite(v) for v in (now,*xy[:2])):
            self.reset()
            return
        cell = self.model.cell(xy)
        continuous = False
        if self.previous is not None:
            time, prior, stopped = self.previous
            dt = now-time
            continuous = (0 < dt <= self.max_gap_s and
                          sum(abs(a-b) for a,b in zip(cell,prior)) <= 1)
            if continuous and stopped:
                self.delay_s += dt
            if not continuous:
                self.entered = False
        if self.cell is None:
            self.cell = cell
        elif cell != self.cell:
            self.finish(complete=continuous)
            self.cell, self.entered = cell, continuous
        self.previous = now,cell,bool(traffic_stop)


class LiveTraffic:
    """One learner per simulation session; all samples use estimated pose/time.

    Only a camera/LiDAR-confirmed person stop can contribute positive delay.
    Incomplete visits with verified waiting time are retained separately.
    Unobserved intervals and planner pauses contribute no delay themselves.
    """
    def __init__(self, out):
        self.out = Path(out)
        self.visit_file = (self.out/'traffic_visits.csv').open('w', newline='', buffering=1)
        self.visits = csv.writer(self.visit_file)
        self.visits.writerow(('time_s','phase','order','tile_x','tile_y','delay_s',
                              'recent_visits','recent_stops','mean_delay_s','stop_probability'))
        self.plan_file = (self.out/'traffic_plans.csv').open('w', newline='', buffering=1)
        self.plans = csv.writer(self.plan_file)
        self.plans.writerow(('time_s','phase','order','start_x','start_y','goal_x','goal_y',
                             'speed_m_s','grid_path_m','predicted_delay_s','known_goal'))
        self.event_file = (self.out/'traffic_events.csv').open('w', newline='', buffering=1)
        self.events = csv.writer(self.event_file)
        self.events.writerow(('time_s','phase','order','tile_x','tile_y','person_stop',
                              'person_near','eligible','perception_fresh','other_stop',
                              'actual_v','actual_w','accepted_stationary','prior_delay_s',
                              'entered_tile','reason'))
        self.partial_file = (self.out/'traffic_partial_visits.csv').open('w', newline='', buffering=1)
        self.partials = csv.writer(self.partial_file)
        self.partials.writerow(('time_s','phase','order','tile_x','tile_y','confirmed_wait_s',
                                'cost_samples','partial_samples','learned_delay_s'))
        self.decision_file = (self.out/'traffic_decisions.csv').open('w', newline='', buffering=1)
        self.decisions = csv.writer(self.decision_file)
        self.decisions.writerow(('time_s','phase','order','mode','baseline_grid_m',
            'baseline_delay_s','adaptive_grid_m','adaptive_delay_s','selected_delay_s',
            'paths_differ','delivery_index'))
        self.delivery_orders = {}
        self.probed_orders = set()
        self._event_active = False
        self._event_accepted = False
        self.model = _LoggedMap(self._record, self._record_partial)
        self.observer = _LiveObserver(self.model)
        self.context = None
        self.now = 0.
        self.person_wait = False
        self.last_xy = None

    def begin(self, now, phase, order):
        context = (phase, order)
        if self.context != context:
            self.observer.finish()
            self.reset()
        self.now, self.context = now, context

    def reset(self):
        self.observer.reset()
        self.person_wait = False
        self.last_xy = None

    def _record(self, cell, delay, stats):
        self.visits.writerow((round(self.now,3), *self.context, *cell, round(delay,3),
            stats['visits'], stats['stops'], round(stats['mean_delay_s'],3),
            round(stats['stop_probability'],3)))
        if delay > 0:
            print(f'[Adaptive traffic] tile {cell}: wait {delay:.2f}s; '
                  f'{stats["visits"]} visits, mean {stats["mean_delay_s"]:.2f}s', flush=True)

    def _record_partial(self, cell, delay):
        n, partial = self.model.cost_stats(cell)
        self.partials.writerow((round(self.now,3), *self.context, *cell, round(delay,3),
                                n, partial, round(self.model.delay(cell),3)))
        print(f'[Adaptive traffic] Retained partial tile {cell}: confirmed wait {delay:.2f}s; '
              f'{n} cost samples, learned delay {self.model.delay(cell):.2f}s', flush=True)

    def observe(self, now, xy, *, phase, order, eligible, perception_fresh,
                person_stop, person_near, other_stop, actual_v, actual_w):
        self.begin(now, phase, order)
        # Preserve raw camera-stop evidence even if the traversal is later discarded.
        finite = all(math.isfinite(v) for v in (*xy,actual_v,actual_w))
        candidate = bool(person_stop or (self.person_wait and person_near))
        reason = ('not eligible' if not eligible else 'non-travel phase' if phase not in TRAVEL_PHASES
                  else 'stale perception' if not perception_fresh else 'other stop' if other_stop
                  else 'invalid measurement' if not finite else 'pose discontinuity'
                  if self.last_xy is not None and math.dist(xy,self.last_xy) > .35
                  else 'moving' if abs(actual_v) > .03 or abs(actual_w) > .10 else 'accepted')
        if candidate:
            tile = self.model.cell(xy) if all(math.isfinite(v) for v in xy) else ('','')
            accepted = reason == 'accepted'
            self.events.writerow((round(now,3),phase,order,*tile,int(person_stop),int(person_near),
                                  int(eligible),int(perception_fresh),int(other_stop),actual_v,actual_w,
                                  int(accepted),round(self.observer.delay_s,3),int(self.observer.entered),reason))
            if not self._event_active:
                print(f'[Adaptive traffic] Person-stop evidence at {tile}: {reason}',flush=True)
            if accepted and not self._event_accepted:
                print(f'[Adaptive traffic] Stationary person-stop sample accepted at {tile}',flush=True)
            self._event_active = True
            self._event_accepted |= accepted
        else:
            self._event_active = self._event_accepted = False
        eligible = (eligible and phase in TRAVEL_PHASES and perception_fresh
                    and not other_stop and all(math.isfinite(v) for v in (*xy,actual_v,actual_w)))
        if not eligible:
            self.reset()
            return
        # Reject discontinuities beyond plausible normal movement, including
        # many scan-match pose jumps that remain within the same coarse tile.
        if self.last_xy is not None and math.dist(xy,self.last_xy) > .35:
            self.reset()
        self.last_xy = tuple(xy)
        self.person_wait = bool(person_stop or (self.person_wait and person_near))
        # Count stationary time, not braking or turning time. Never override safety.
        stopped = self.person_wait and abs(actual_v) <= .03 and abs(actual_w) <= .10
        self.observer.observe(now, xy, eligible=True, traffic_stop=stopped)

    def plan(self, grid, source, dest, *, origin, resolution, speed, attributes, known,
             execute=False, allow_probe=True):
        cells = plan_with_delays(grid,source,dest,self.model,origin=origin,
                                 resolution=resolution,speed=speed,attributes=attributes)
        if cells:
            delays = self.model.delay_grid((len(grid),len(grid[0])),origin,resolution)
            delay_of = lambda path: float(sum(delays[y,x] for x,y in path[1:]))
            distance_of = lambda path: round((len(path)-1)*resolution,3)
            phase,order = self.context or ('','')
            # Compare on exactly the same occupancy, clearance and team risk map.
            # Preview/ETA requests and frontier plans never consume a revisit.
            if execute and known and phase in TRAVEL_PHASES:
                if phase == 'Travel to delivery' and order:
                    index = self.delivery_orders.setdefault(order,len(self.delivery_orders)+1)
                else:
                    index = 0
                baseline = plan_path(grid,source,dest,attributes) if np.any(delays) else cells
                if baseline:
                    baseline_delay, adaptive_delay = delay_of(baseline), delay_of(cells)
                    differs = baseline != cells
                    mode = 'adaptive'
                    # A deterministic, infrequent probe of the existing risk-aware
                    # route. Never relax clearance, risk weights or local safety.
                    if (allow_probe and index and index % 4 == 0 and order not in self.probed_orders
                            and differs and baseline_delay > adaptive_delay + 1e-6):
                        self.probed_orders.add(order)
                        mode = 'revisit'
                    selected = baseline if mode == 'revisit' else cells
                    self.decisions.writerow((round(self.now,3),phase,order,mode,
                        distance_of(baseline),round(baseline_delay,3),distance_of(cells),
                        round(adaptive_delay,3),round(delay_of(selected),3),int(differs),index))
                    if differs and baseline_delay > adaptive_delay + 1e-6:
                        print(f'[Adaptive traffic] {mode}: {order}; baseline wait '
                              f'{baseline_delay:.2f}s, adaptive wait {adaptive_delay:.2f}s',flush=True)
                    cells = selected
            xy = lambda c: tuple((v+o+.5)*resolution for v,o in zip(c,origin))
            self.plans.writerow((round(self.now,3),phase,order,*xy(source),*xy(dest),speed,
                                 distance_of(cells),round(delay_of(cells),3),int(known)))
        return cells

    def smoothing_mask(self, mask, origin, resolution):
        # A shortcut must not re-enter learned costly cells skipped by A*.
        return mask & ~(self.model.delay_grid(mask.shape,origin,resolution) > 0)

    def close(self):
        self.observer.finish()
        self.decision_file.close()
        self.partial_file.close()
        self.visit_file.close()
        self.plan_file.close()
        self.event_file.close()
