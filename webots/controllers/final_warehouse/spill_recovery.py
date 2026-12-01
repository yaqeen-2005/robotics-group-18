"""Operator-assisted recovery, confined to the simulator. Only times cross the radio."""
from collections import deque
from dataclasses import dataclass
import math

from layout import fixtures, gate_rect, wet_tyres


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
        self.spill_rescues = 0
        self.restored_time = None
        self.fixed = fixtures()
        self.reset_job = None
        self.reset_count = 0
        self.reset_started = -math.inf
        self.reset_cooldown = 0.

    def request_stuck_reset(self, facility, pos, radius, actors, cargo_id):
        mission = facility.mission.split(' / ')
        if not facility.autonomous or mission[0]!='Stopped' or facility.now<self.reset_cooldown:
            return False
        nearby = any(math.dist(pos[:2],xy[:2])<radius+r+1.5 for xy,r in actors)
        if mission[-1] not in ('Local clearance remained blocked','No travel progress after replanning') and not (
                nearby and mission[-1]=='No reachable route or frontier'):
            return False
        if cargo_id is None and any(j and j.phase=='in_transit' for j in facility.dispatch.jobs):
            return False
        job = (facility.dispatch.deliveries,tuple(mission[1:-1]))
        if job!=self.reset_job:
            self.reset_job,self.reset_count=job,0
        if self.reset_count>=3:
            return False
        self.pending,self.rescue_cargo='stuck_reset',cargo_id
        self.reset_started=facility.now
        self.reset_count+=1
        facility.log('stuck_reset_requested',reason=mission[-1],attempt=self.reset_count,cargo=cargo_id)
        facility.next_publish=facility.now
        return True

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
                self.request_stuck_reset(facility,pos,radius,actors,cargo_id)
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
        stuck = self.pending=='stuck_reset'
        if stuck and (not facility.autonomous or now-self.reset_started>6.):
            facility.log('stuck_reset_cancelled',attempt=self.reset_count)
            self.pending=self.rescue_cargo=None
            self.reset_cooldown=now+2.
            facility.next_publish=now
            return
        if not motion.get('rescue_stop') or abs(motion['wheel_m_s']) > .018 or (
                stuck and math.hypot(*facility.body.getVelocity()[:2])>.025):
            return
        cargo_id = self.rescue_cargo
        if cargo_id and cargo_id not in facility.items:
            return
        others = actors + [(xyz, r) for job, xyz, r in facility.freight() if job.ident != cargo_id]
        gates = [gate_rect(g.spec) for g in facility.gates if g.phase != 'open']
        fallback=None
        best_distance=-1.
        selected=None
        previous=pos[:2]
        for point in reversed(self.history):
            xy = point.body[0][:2]
            if stuck and (point.cargo_id!=cargo_id or any(rect.intersects(previous,xy,0.) for rect in gates)):
                break
            previous=xy
            clearance = max(radius, point.radius)
            if point.cargo_id != cargo_id or any(not outside(xy, clearance, s) for s in sites):
                continue
            if any(math.dist(xy, p[:2]) <= clearance + r + .12 for p, r in others):
                continue
            if any(rect.distance(xy) <= clearance + .10 for rect in gates):
                continue
            if stuck:
                if any(f.distance(xy)<clearance+.10 for f in self.fixed):
                    continue
                distance=math.dist(xy,pos[:2])
                if distance>best_distance:
                    fallback,best_distance=point,distance
                if distance<1.5*self.reset_count:
                    continue
            selected=point
            break
        point=selected or fallback
        if point:
            restore(facility.body, point.body)
            if cargo_id:
                restore(facility.items[cargo_id], point.cargo)
            self.epoch += 1
            if not stuck:
                self.spill_rescues+=1
            self.restored_time = point.time
            facility.log('robot_stuck_reset' if stuck else 'spill_rescued',
                         id=self.pending, checkpoint_s=point.time, cargo=cargo_id,
                         origin=list(pos[:2]), destination=list(point.body[0][:2]))
            self.reset_cooldown=now+3.
            self.history.clear()
            self.pending = None
            self.wet_anchor = self.wet_since = self.rescue_cargo = None
            self.stalled = 0.
            facility.next_publish = now
            return point
