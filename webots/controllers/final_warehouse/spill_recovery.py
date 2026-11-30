"""Operator-assisted recovery, confined to the simulator. Only times cross the radio."""
from collections import deque
from dataclasses import dataclass
import math

from layout import gate_rect, wet_tyres


def outside(position, radius, site):
    dx, dy = (max(0., abs(a - b) - width / 2)
              for a, b, width in zip(position, site['center'], site['size']))
    # Leave space for a loaded turn, localisation uncertainty and raster inflation.
    # A merely dry tyre can still lie inside the planner's forbidden footprint.
    return math.hypot(dx, dy) > radius + .70


@dataclass
class Checkpoint:
    time: float
    body: tuple
    cargo_id: str | None
    cargo: tuple | None
    radius: float


def snapshot(node):
    return (node.getField('translation').getSFVec3f(), node.getField('rotation').getSFRotation())


def restore(node, state):
    node.getField('translation').setSFVec3f(state[0])
    node.getField('rotation').setSFRotation(state[1])
    node.resetPhysics()


class SpillRecovery:
    def __init__(self):
        self.history = deque(maxlen=600)
        self.stalled = 0.
        self.wet_anchor = None
        self.wet_since = None
        self.rescue_cargo = None
        self.pending = None
        self.epoch = 0
        self.restored_time = None

    def update(self, facility, pos, radius, actors, cargo_id):
        now = facility.now
        sites = [facility.spills.sites[k] for k in sorted(facility.spills.present)]
        motion = facility.motion
        if now - motion.get('received_at', -10) > 1.5:
            self.stalled = 0.
            return
        contact = [s for s in sites if any(wet_tyres(pos, facility.body.getOrientation(), [s]))]
        if not self.pending:
            if not contact and all(outside(pos, radius, s) for s in sites):
                if not self.history or now - self.history[-1].time >= .24:
                    self.history.append(Checkpoint(now, snapshot(facility.body), cargo_id,
                                        snapshot(facility.items[cargo_id]) if cargo_id else None, radius))
            # Require actual loss of traction during a drive command, so a parked
            # robot or a single tyre brushing the edge does not trigger rescue.
            tyre_speed = abs(motion['wheel_m_s'])
            slip = tyre_speed > .07 and math.hypot(*facility.body.getVelocity()[:2]) < .72 * tyre_speed
            self.stalled = self.stalled + facility.dt if contact and slip else 0.
            if not contact:
                self.wet_anchor = self.wet_since = None
                return
            if self.wet_anchor is None or math.dist(self.wet_anchor,pos[:2]) > .15:
                self.wet_anchor, self.wet_since = tuple(pos[:2]), now
            # A keepout stop can leave one wet wheel stationary indefinitely.
            if self.stalled < .32 and not (facility.autonomous and now-self.wet_since >= 3.):
                return
            self.pending = contact[0]['id']
            self.rescue_cargo = cargo_id
            if self.rescue_cargo is None and self.history:
                previous = self.history[-1].cargo_id
                if any(j and j.ident==previous and j.phase=='in_transit' for j in facility.dispatch.jobs):
                    self.rescue_cargo = previous
            facility.spills.report(self.pending, True)
            facility.log('spill_rescue_requested', id=self.pending)
            facility.next_publish = now
            return
        # Wait for the drive arbiter to acknowledge a stop and for the wheels to settle.
        if not motion.get('rescue_stop') or abs(motion['wheel_m_s']) > .018:
            return
        cargo_id = self.rescue_cargo
        if cargo_id and cargo_id not in facility.items:
            return
        others = actors + [(xyz, r) for job, xyz, r in facility.freight() if job.ident != cargo_id]
        gates = [gate_rect(g.spec) for g in facility.gates if g.phase != 'open']
        for point in reversed(self.history):
            xy = point.body[0][:2]
            clearance = max(radius, point.radius)
            if point.cargo_id != cargo_id or any(not outside(xy, clearance, s) for s in sites):
                continue
            if any(math.dist(xy, p[:2]) <= clearance + r + .12 for p, r in others):
                continue
            if any(rect.distance(xy) <= clearance + .10 for rect in gates):
                continue
            restore(facility.body, point.body)
            if cargo_id:
                restore(facility.items[cargo_id], point.cargo)
            self.epoch += 1
            self.restored_time = point.time
            facility.log('spill_rescued', id=self.pending, checkpoint_s=point.time, cargo=cargo_id)
            self.history.clear()
            self.pending = None
            self.wet_anchor = self.wet_since = self.rescue_cargo = None
            self.stalled = 0.
            facility.next_publish = now
            return point
