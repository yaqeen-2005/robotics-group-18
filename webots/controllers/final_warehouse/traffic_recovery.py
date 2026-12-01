"""Facilities-side deadlock handling for simulated workers and stock trucks."""
import math
from collections import deque
from dataclasses import dataclass

from layout import FORK_OFFSET, PERSON_RADIUS, SEAT_Z, TRUCK_RADIUS, segment_distance
from staging import near_path, paths_conflict
from traffic import advance, can_pass, gate_blocks


@dataclass
class Blockage:
    anchor: tuple
    since: float
    retry: float
    route_attempts: int = 0
    relocations: int = 0
    relocated_to: tuple | None = None
    last_distance: float = 0.


class TrafficRecovery:
    def __init__(self):
        self.blockages = {}
        self.trails = {}

    def update(self, now, robot, people, trucks, freight, gates, spills, log):
        for actor in [*people,*trucks]:
            ident = actor.spec['id']
            is_truck = actor in trucks
            if is_truck:
                trail=self.trails.setdefault(ident,deque(maxlen=120))
                if not trail or trail[-1][2]!=actor.phase:
                    trail.clear()
                if not trail or math.dist(actor.pos,trail[-1][0])>=.5:
                    trail.append((actor.pos,actor.yaw,actor.phase))
            state = self.blockages.setdefault(ident, Blockage(actor.pos,now,now+4))
            if state.relocated_to and math.dist(actor.pos,state.relocated_to)>6:
                state.relocations, state.relocated_to, state.last_distance = 0,None,0.
            resting = not actor.waiting and (not actor.route if is_truck else actor.dwell>0)
            if math.dist(actor.pos,state.anchor)>.4 or resting:
                state.anchor,state.since,state.retry = actor.pos,now,now+4
                state.route_attempts=0
                continue
            if not actor.waiting:
                continue
            if now<state.retry:
                continue
            state.retry = now+4
            obstacles = [robot,*freight,*[(p.pos,PERSON_RADIUS) for p in people if p is not actor]]
            for truck in trucks:
                if truck is not actor:
                    obstacles.extend([(truck.pos,TRUCK_RADIUS),(truck.cargo[:2],.85)])
            teleport = state.route_attempts>0 and now-state.since>=20
            if not teleport:
                state.route_attempts+=1
            distance = max(3+2*state.relocations,state.last_distance+1.)
            if teleport and math.dist(actor.pos,robot[0])<6:
                # Increase separation from the AMR as well as displacement.
                actor_radius=TRUCK_RADIUS if is_truck else PERSON_RADIUS
                gap=math.dist(actor.pos,robot[0])+1.+state.relocations
                obstacles[0]=(robot[0],max(robot[1],gap-actor_radius))
            before = actor.pos
            if is_truck:
                if not actor.route:
                    continue
                if teleport:
                    if not actor.loaded:
                        obstacles.append((actor.cargo[:2],.85))
                    changed = self.relocate_truck(actor,obstacles,gates,spills,distance,trail)
                    if changed:
                        trail.clear()
                else:
                    changed = actor.detour([],obstacles,gates)
            else:
                changed = self.redirect_worker(actor,obstacles,trucks,gates,spills,distance,teleport)
            if not changed:
                continue
            log('traffic_relocated' if teleport else 'traffic_rerouted',id=ident,
                blocker=actor.waiting,origin=before,destination=actor.pos if teleport else
                (actor.route[0][0] if is_truck else actor.target),attempt=state.relocations+1)
            if teleport:
                state.relocations+=1
                state.last_distance=math.dist(before,actor.pos)
                state.relocated_to=state.anchor=actor.pos
                state.since=now
                state.route_attempts=0
            actor.waiting=''

    @staticmethod
    def redirect_worker(person,obstacles,trucks,gates,spills,distance,teleport):
        xmin,xmax,ymin,ymax=person.spec['zone']
        candidates=[(person.rng.uniform(xmin,xmax),person.rng.uniform(ymin,ymax)) for _ in range(80)]
        if teleport:
            candidates.sort(key=lambda dest:math.dist(person.pos,dest))
        for dest in candidates:
            if math.dist(person.pos,dest)<(distance if teleport else 1.5):
                continue
            start=dest if teleport else person.pos
            if not person.clear(start,dest) or gate_blocks(start,dest,PERSON_RADIUS,gates):
                continue
            if any(math.dist(dest,p)<r+PERSON_RADIUS+.35 or
                   (not teleport and not can_pass(start,dest,p,r+PERSON_RADIUS+.22))
                   for p,r in obstacles):
                continue
            if any(segment_distance(dest,*t.prediction())<TRUCK_RADIUS+PERSON_RADIUS+.5 for t in trucks):
                continue
            if any(segment_distance(s['center'],start,dest)<math.hypot(*s['size'])/2+PERSON_RADIUS for s in spills):
                continue
            if teleport:
                person.pos,person.target,person.leg_angle,person.stride=dest,None,0.,0.
            else:
                person.target=dest
            person.dwell=0.
            return True
        return False

    @staticmethod
    def relocate_truck(truck,obstacles,gates,spills,distance,trail):
        # Resume on the truck's reserved itinerary. Leave actual shelf approach,
        # unloading, trip counting and reservations to its normal state machine.
        mgr=truck.dispatcher
        route=truck.route
        start=truck.pos
        candidates=[]
        for index,(end,yaw) in enumerate(route):
            length=math.dist(start,end)
            for i in range(1,math.ceil(length/.5)):
                dest=advance(start,end,i*.5)
                if math.dist(dest,end)>=.5:
                    candidates.append((dest,yaw,route[index:],None))
            start=end
        # A truck blocked on its final short approach can back up along its
        # recorded journey without changing its shelf, cargo or trip count.
        past=[(p,yaw) for p,yaw,_ in trail]
        for index,(dest,yaw) in enumerate(past):
            candidates.append((dest,yaw,past[index+1:]+[(truck.pos,truck.yaw)]+route,None))
        candidates.sort(key=lambda row:math.dist(truck.pos,row[0]))
        # A short shelf approach can have neither enough remaining path nor a
        # trail. Try a clear side berth with a reservable leg back to the task.
        goal=route[0][0]
        for reach in (distance+.3,distance+2.,distance+4.):
            for i in range(16):
                angle=i*math.pi/8
                dest=(truck.pos[0]+reach*math.cos(angle),truck.pos[1]+reach*math.sin(angle))
                cell=tuple(round(v/mgr.pitch) for v in dest)
                if cell not in mgr.grid:
                    continue
                for join in (goal,truck.pos):
                    yaw=math.atan2(join[1]-dest[1],join[0]-dest[0])
                    candidates.append((dest,yaw,[(join,yaw),*route],[dest,join]))
        for dest,yaw,remaining,connector in candidates:
            if math.dist(truck.pos,dest)<distance:
                continue
            if not mgr.clean_line(dest,dest) or gate_blocks(dest,dest,TRUCK_RADIUS,gates):
                continue
            if any(math.dist(dest,p)<TRUCK_RADIUS+r+.4 for p,r in obstacles):
                continue
            if any(near_path(dest,path,2*TRUCK_RADIUS+.3) for who,path in mgr.routes() if who!=truck.spec['id']):
                continue
            if any(math.dist(dest,s['center'])<TRUCK_RADIUS+math.hypot(*s['size'])/2 for s in spills):
                continue
            if connector:
                if not mgr.clean_line(*connector) or gate_blocks(*connector,TRUCK_RADIUS,gates):
                    continue
                if any(paths_conflict(connector,path) for who,path in mgr.routes() if who!=truck.spec['id']):
                    continue
                # Dynamic occupants of a reserved leg still trigger the normal
                # stop before the truck reaches them. The berth itself is clear.
                if any(near_path(s['center'],connector,TRUCK_RADIUS+math.hypot(*s['size'])/2) for s in spills):
                    continue
            cargo=(dest[0]+FORK_OFFSET*math.cos(yaw),dest[1]+FORK_OFFSET*math.sin(yaw))
            if truck.loaded and (any(math.dist(cargo,p)<.85+r+.2 for p,r in obstacles) or
                    any(f.distance(cargo)<.95 for f in mgr.obstacles) or gate_blocks(cargo,cargo,.85,gates) or
                    any(math.dist(cargo,s['center'])<.85+math.hypot(*s['size'])/2 for s in spills)):
                continue
            truck.pos,truck.yaw,truck.route=dest,yaw,remaining
            if truck.loaded:
                truck.cargo,truck.cargo_yaw=(*cargo,SEAT_Z+truck.forks),yaw
            if connector:
                mgr.diversions.setdefault(truck.spec['id'],[]).append(connector)
            return True
        return False
