"""Warehouse order selection and delivery state machine. All positions are sensor estimates."""
import math
import random
from dataclasses import dataclass

from cargo_profiles import CARGO_PROFILES
from cargo_motion_gate import LOAD_TO_MOTION
from common.clearance import FIXED_DECK, clearance_radius
from docking import dock_command, station_offset


def approach(job, pickup):
    x,y = job['pickup' if pickup else 'dropoff']
    return x + 3.1 * (1 if pickup else job['entry']), y


def select_order(orders, estimate):
    ready = [j for j in orders if j['status']=='ready']
    if ready and all("sequence_rank" in j for j in ready):
        return min(ready,key=lambda j:j["sequence_rank"])
    # Three other completed deliveries is literally "more than two".
    overdue = [j for j in ready if j['deliveries_waited'] > 2]
    if overdue:
        return min(overdue, key=lambda j:(-j['deliveries_waited'], j['id']))
    return min(ready, key=lambda j:(estimate(j),j['id']), default=None)


@dataclass
class Request:
    v: float = 0.
    w: float = 0.
    lift: float | None = None
    stop: bool = False


def turn(error, limit=.47):
    return max(-limit,min(limit,1.55*math.remainder(error,math.tau)))


def line_up_at_dock(pose, centre, entry):
    """Join the rail centreline in open space, then face into the stand."""
    x,y,yaw = pose
    heading = math.pi if entry==1 else 0.
    # Stop before the rail tips, with room to rotate a long pallet.
    dx,dy = centre[0]+entry*2.45-x,centre[1]-y
    if math.hypot(dx,dy)>.035:
        angle = math.remainder(math.atan2(dy,dx)-yaw,math.tau)
        speed = min(.18,.7*math.hypot(dx,dy)) if abs(angle)<.16 else 0.
        return Request(v=speed,w=turn(angle,.26)),False
    error = math.remainder(heading-yaw,math.tau)
    if abs(error)>.025:
        return Request(w=turn(error,.24)),False
    return Request(stop=True),True


class Delivery:
    def __init__(self, mode='full'):
        if mode not in ('fixed','geometry','uniform','full'):
            raise ValueError('Unknown G18_COMPARISON mode')
        self.mode = mode
        self.phase = 'Manual'
        self.failed_phase = None
        self.job = None
        self.detail = ''
        self.path = []
        self.visited = []
        self.goal = None
        self.since = self.retry_at = 0.
        self.waiting_since = None
        self.egress_ok = False
        self.frontier = False
        self.next_route_check = 0.
        self.last_frontier = None
        self.selection = {}
        self.completed = []
        self.aligned = False
        self.entry_marker_seen = False
        self.parking_position_reached = False
        self.progress_pose = None
        self.progress_time = 0.
        self.progress_replanned = False
        self.rng = random.Random(18)
        self.detour = None
        self.explore_during_transport = True
        self.align_pickup_entry = False
        self.frontier_cooldowns = []
        self.frontier_leg_key = None
        self.traffic_avoid = []
        self.traffic_avoid_key = None

    def traffic_leg(self):
        return (self.job['id'] if self.job else '', self.phase)

    def persistent_frontiers(self, survey):
        return (getattr(survey, "traffic", None) is not None
                and self.phase in ("Travel to pickup", "Travel to delivery", "Return to parking"))

    def route_avoidance(self):
        options = {}
        if self.frontier_cooldowns:
            options['frontier_avoid'] = self.frontier_cooldowns
        if self.traffic_avoid:
            options['traffic_avoid'] = self.traffic_avoid
        return options

    def remember_blockage(self, pose, target, radius, now, survey):
        # Temporarily exclude a short stretch of the attempted approach. Measure
        # along the route so a distant waypoint does not mask the destination.
        x,y = pose[:2]
        dx,dy = target[0]-x,target[1]-y
        length = math.hypot(dx,dy)
        if length < .01:
            return
        heading = math.atan2(dy,dx)
        # A recent camera-confirmed person in the approach is not a wall.
        # Commit to avoiding this region for this travel leg, not just a frontier.
        risks = getattr(survey, 'risks', None)
        person = getattr(risks, 'person_block_xy', None)
        if (getattr(survey, 'traffic', None) is not None
                and self.phase in ('Travel to pickup', 'Travel to delivery', 'Return to parking')
                and person is not None and now < risks.person_until
                and math.dist((x,y),person) <= 3.5
                and (person[0]-x)*dx+(person[1]-y)*dy > 0):
            key = self.traffic_leg()
            if key != self.traffic_avoid_key:
                self.traffic_avoid.clear()
                self.traffic_avoid_key = key
            # Merge repeat detections of the same blocked approach.
            self.traffic_avoid = [item for item in self.traffic_avoid
                                  if math.dist(item[0],person) > 2.]
            self.traffic_avoid.append((tuple(person), heading, now+120.))
            self.detour = None
            # Keep other failed frontiers; a new pedestrian must not erase them.
            if self.frontier and self.last_frontier is not None:
                self.remember_frontier(pose, target, radius, now, survey)
            print(f'[Adaptive traffic] Traffic route exclusion: {person}; '
                  f'leg={key}; retry only if no alternative after 120s',flush=True)
            return
        reach = max(radius+.6, min(length, 1.5))
        while reach < length and survey.clear((x,y),(x+reach*dx/length,y+reach*dy/length),radius):
            reach += .4
        blocked = (x+reach*dx/length,y+reach*dy/length)
        self.detour = (blocked,heading,now+22.)
        # An abandoned frontier is not a completed observation. Remember it
        # separately, in world coordinates, even if we never reached it.
        if self.frontier and self.last_frontier is not None and getattr(survey,'traffic',None) is not None:
            self.remember_frontier(pose, target, radius, now, survey)

    def remember_frontier(self, pose, target, radius, now, survey):
        x,y = pose[:2]
        dx,dy = target[0]-x,target[1]-y
        length = math.hypot(dx,dy)
        if length < .01 or self.last_frontier is None:
            return
        heading = math.atan2(dy,dx)
        # Place the exclusion ahead of the chassis; the mask permits outward retreat.
        reach = max(radius+.6, min(length,1.5))
        blocked = (x+reach*dx/length,y+reach*dy/length)
        frontier = tuple(self.last_frontier)
        persistent = self.persistent_frontiers(survey)
        if persistent:
            key = self.traffic_leg()
            if self.frontier_leg_key != key:
                self.frontier_cooldowns.clear()
                self.frontier_leg_key = key
            # Avoid every failed approach, not just the most recent one. Merge
            # only genuinely overlapping target AND approach locations.
            if not any(math.dist(frontier,f)<1. and math.dist(blocked,b)<1.
                       for f,b,_ in self.frontier_cooldowns):
                self.frontier_cooldowns.append((frontier,blocked,now+120.))
                print(f'[Adaptive traffic] Frontier committed exclusion: {frontier}, approach {blocked}; leg={key}',flush=True)
            self.detour = None
        else:
            self.detour = (blocked,heading,now+22.)
            self.frontier_cooldowns = [item for item in self.frontier_cooldowns
                if item[2] > now and math.dist(item[0],frontier) >= 2.5]
            self.frontier_cooldowns.append((frontier,blocked,now+60.))
            print(f'[Adaptive traffic] Frontier cooldown: {frontier}, blocked approach {blocked}; 60s',flush=True)

    def geometry(self, job):
        if self.mode == 'fixed':
            return clearance_radius(FIXED_DECK)
        return clearance_radius(job['deck_size_m'] if job else None)

    def speed_profile(self, job):
        if self.mode == 'uniform':
            return 'standard' if job else 'empty'
        if self.mode != 'full':
            return 'fragile'
        return LOAD_TO_MOTION[job['profile']] if job else 'empty'

    def invalidate(self):
        self.path.clear()
        self.retry_at = 0.
        self.waiting_since = None
        self.egress_ok = False

    def phase_to(self, phase, now):
        self.phase, self.since, self.detail = phase, now, ''
        if phase != 'Stopped' and self.traffic_leg() != self.traffic_avoid_key:
            self.traffic_avoid.clear()
            self.traffic_avoid_key = None
        self.invalidate()
        self.goal = self.last_frontier = None
        self.detour = None
        if phase != 'Stopped' and self.traffic_leg() != self.frontier_leg_key:
            self.frontier_cooldowns.clear()
            self.frontier_leg_key = None
        self.visited.clear()
        self.progress_pose = None
        self.aligned = False
        self.entry_marker_seen = False
        self.parking_position_reached = False
        return Request(stop=True)

    def fail(self, text, now):
        if self.phase!='Stopped':
            self.failed_phase=self.phase
        response = self.phase_to('Stopped',now)
        self.detail = text
        return response

    def resume(self, packet, pose, now):
        orders = packet['output_pallets']
        self.job = next((j for j in orders if j['id']==packet['carried_order']),None)
        if self.job:
            phase = 'Leave pickup' if math.dist(pose[:2],self.job['pickup']) < 2.7 else 'Travel to delivery'
        elif packet['seated_order']:
            self.job = next((j for j in orders if j['id']==packet['seated_order']),None)
            phase = 'Leave delivery'
        elif any(j['status']=='in_transit' for j in orders):
            return self.fail('Check unsupported pallet before resuming',now)
        else:
            phase = 'Dispatch'
        return self.phase_to(phase,now)

    def eta(self, job, pose, survey):
        total = 0.
        pickup, drop = approach(job,True), approach(job,False)
        for start,goal,cargo in ((pose[:2],pickup,None),(pickup,drop,job)):
            speed = CARGO_PROFILES[self.speed_profile(cargo)].max_speed
            route,known = survey.route(start,goal,self.geometry(cargo),explore=True,speed=speed)
            points = [start,*route]
            length = sum(math.dist(a,b) for a,b in zip(points,points[1:]))
            # Unknown travel has an explicit optimistic distance plus exploration overhead.
            total += (length + (0. if known else 1.5*math.dist(points[-1],goal))) / speed
            total += (len(route)-1 if route else 0)*.7
            total += 6.2 / min(speed,.28)
        return total

    def navigate(self, now, pose, goal, radius, survey, speed=.45):
        xy = pose[:2]
        if self.traffic_leg() != self.traffic_avoid_key:
            self.traffic_avoid.clear()
            self.traffic_avoid_key = None
        if self.goal != goal:
            self.invalidate()
            self.goal = goal
            self.progress_pose = None
            if self.traffic_leg() != self.frontier_leg_key:
                self.frontier_cooldowns.clear()
        persistent = self.persistent_frontiers(survey)
        if persistent and self.frontier_leg_key != self.traffic_leg():
            self.frontier_cooldowns.clear()
            self.frontier_leg_key = self.traffic_leg()
        if not persistent:
            self.frontier_cooldowns = [item for item in self.frontier_cooldowns if item[2] > now]
        avoidance = self.route_avoidance()
        if math.dist(xy,goal)<.15:
            return Request(stop=True), True
        if (self.traffic_avoid or (persistent and self.frontier_cooldowns)) and not self.path:
            self.progress_pose = None  # intentional waiting is not a navigation stall
        if self.progress_pose is None or math.dist(xy,self.progress_pose)>.25:
            self.progress_pose,self.progress_time=xy,now
            self.progress_replanned = False
        elif now-self.progress_time>24.:
            if not self.progress_replanned:
                if self.last_frontier is not None and self.last_frontier not in self.visited:
                    self.visited.append(self.last_frontier)
                if persistent and self.frontier and self.path:
                    self.remember_frontier(pose,self.path[0],radius,now,survey)
                    avoidance = self.route_avoidance()
                    self.progress_pose,self.progress_time = xy,now
                self.invalidate()
                self.progress_replanned = True
            if now-self.progress_time>50.:
                return self.fail('No travel progress after replanning',now),False
        while self.path and math.dist(xy,self.path[0]) < .15:
            if len(self.path)>1 and not survey.clear(xy,self.path[1],radius):
                # Approaching the precise corner can make the next leg safe.
                # Once there, a blocked outgoing leg requires a fresh route.
                if math.dist(xy,self.path[0]) < .025:
                    if self.frontier and getattr(survey,'traffic',None) is not None:
                        self.remember_blockage(pose,self.path[1],radius,now,survey)
                        avoidance = self.route_avoidance()
                    self.path.clear()
                break
            self.path.pop(0)
        if self.path and not survey.clear(xy,self.path[0],radius):
            self.remember_blockage(pose,self.path[0],radius,now,survey)
            avoidance = self.route_avoidance()
            self.path.clear()
            self.waiting_since = now
            self.retry_at = now + 1.8
        if self.path and self.frontier and now >= self.next_route_check:
            self.next_route_check = now + 3.
            if survey.observed(goal) and not (self.detour and now < self.detour[2]):
                route, known = survey.route(xy,goal,radius,speed=speed,execute=True, **avoidance)
                if known and route:
                    self.path = route
                    self.frontier = False
                    self.last_frontier = None
        if not self.path:
            if now < self.retry_at:
                self.detail = 'Waiting for clearance'
                return Request(stop=True), False
            if self.last_frontier and math.dist(xy,self.last_frontier)<.65:
                self.visited.append(self.last_frontier)
            detour = self.detour if self.detour and now < self.detour[2] else None
            options = dict(detour=detour, rng=self.rng) if detour else {}
            options.update(avoidance)
            self.path, direct = survey.route(xy, goal, radius, explore=self.explore_during_transport,
                visited=self.visited, speed=speed, execute=True, **options)
            self.frontier = not direct
            self.next_route_check = now + 3.
            self.last_frontier = self.path[-1] if self.path and self.frontier else None
            if self.path and self.traffic_avoid:
                print(f'[Adaptive traffic] Alternative {"route" if direct else "frontier"}: '
                      f'{self.path[-1]}; exclusions={len(self.traffic_avoid)}',flush=True)
            if not self.path:
                if self.traffic_avoid:
                    # Only release one exclusion if no reachable route/frontier
                    # exists AND its retry time has passed. Never expire mid-route.
                    oldest = min(self.traffic_avoid,key=lambda item:item[2])
                    if now >= oldest[2]:
                        self.traffic_avoid.remove(oldest)
                        print(f'[Adaptive traffic] No alternative; retry allowed at {oldest[0]}',flush=True)
                    self.progress_pose,self.progress_time = xy,now
                    self.progress_replanned = False
                    self.waiting_since = None
                    self.retry_at = now+1.
                    self.detail = 'Waiting for safe alternative traffic route'
                    return Request(stop=True),False
                if self.frontier_cooldowns:
                    # If all alternatives are unavailable, wait safely and retry
                    # as the map updates. Expiry bounds this intentional wait.
                    self.progress_pose,self.progress_time = xy,now
                    self.progress_replanned = False
                    self.waiting_since = None
                    self.retry_at = now+1.
                    if persistent:
                        oldest = min(self.frontier_cooldowns,key=lambda item:item[2])
                        if now >= oldest[2]:
                            self.frontier_cooldowns.remove(oldest)
                            print(f'[Adaptive traffic] No reachable alternative frontier; retry permitted: {oldest[0]}',flush=True)
                        self.detail = 'Waiting for safe alternative frontier'
                    else:
                        self.detail = 'Waiting for blocked frontier cooldown'
                    return Request(stop=True),False
                if self.waiting_since is None:
                    self.waiting_since = now
                # Survey the blind strip beside the axle. Range checks govern even in-place rotation.
                if now-self.waiting_since < 18.:
                    self.detail = 'Surveying clearance'
                    return Request(w=.38),False
                self.retry_at = now + 2.
                self.detail = 'No reachable route; stopped'
                if now-self.waiting_since > 45.:
                    return self.fail('No reachable route or frontier',now),False
                return Request(stop=True),False
        self.waiting_since = None
        target = self.path[0]
        dx,dy = target[0]-xy[0],target[1]-xy[1]
        error = math.remainder(math.atan2(dy,dx)-pose[2],math.tau)
        self.detail = 'Exploring frontier' if self.frontier else 'Following route'
        v = min(.60,1.1*math.hypot(dx,dy)) if abs(error)<.22 else 0.
        return Request(v=v,w=turn(error)),False

    def step(self, now, pose, packet, survey, camera, height, still, profile_ready):
        phase = self.phase
        if phase=='Stopped':
            return Request(stop=True)
        orders = packet['output_pallets']
        if self.job:
            updated = next((j for j in orders if j['id']==self.job['id']),None)
            if updated:
                self.job = updated
            elif phase not in ('Leave delivery','Receipt','Return to parking','Park at bay'):
                return self.fail('Active order disappeared',now)
        job = self.job
        if phase == 'Dispatch':
            if height > .015:
                return Request(lift=0. if still else None,stop=True)
            self.selection.clear()
            def cost(j):
                self.selection[j['id']] = round(self.eta(j,pose,survey),2)
                return (survey.observed(approach(j,False)), self.selection[j['id']])
            self.job = select_order(orders,cost)
            if self.job:
                return self.phase_to('Travel to pickup',now)
            self.detail = 'Awaiting ready parcel'
            return Request(stop=True)
        pickup = phase in ('Travel to pickup','Dock at pickup','Lift','Leave pickup')
        station = job['station' if pickup else 'destination'] if job else None
        has_load = job is not None and packet['carried_order']==job['id']
        if phase in ('Leave pickup','Travel to delivery','Dock at delivery') and not has_load:
            return self.fail('Pallet support lost',now)
        if phase in ('Travel to pickup','Travel to delivery','Return to parking'):
            goal = tuple(packet['parking'][:2]) if phase=='Return to parking' else approach(job,pickup)
            travelling_load = job if has_load else None
            speed = CARGO_PROFILES[self.speed_profile(travelling_load)].max_speed
            cmd,done = self.navigate(now,pose,goal,self.geometry(travelling_load),survey,speed=speed)
            if done:
                if phase=='Return to parking':
                    if not still:
                        return Request(stop=True)
                    return self.phase_to('Park at bay',now)
                return self.phase_to('Dock at pickup' if pickup else 'Dock at delivery',now)
            return cmd
        if phase=='Park at bay':
            elapsed = now-self.since
            if elapsed>75.:
                return self.fail('Parking pose alignment timed out',now)
            marker = station_offset(camera,'PARK')
            self.aligned |= marker is not None
            if not self.aligned and elapsed<24.:
                return Request(w=.32)
            dx,dy = packet['parking'][0]-pose[0],packet['parking'][1]-pose[1]
            distance = math.hypot(dx,dy)
            # Hold the positional decision during rotation through small scan corrections.
            position_limit = .15 if self.parking_position_reached else .075
            self.parking_position_reached = distance < position_limit
            if self.parking_position_reached:
                heading_error = math.remainder(packet['parking'][2]-pose[2],math.tau)
                if abs(heading_error) >= .04:
                    return Request(w=turn(heading_error,.28))
                if still:
                    self.job = None
                    return self.phase_to('Dispatch',now)
                return Request(stop=True)
            error = math.remainder(math.atan2(dy,dx)-pose[2],math.tau)
            direction = 1 if abs(error)<=math.pi/2 else -1
            if direction<0:
                error = math.remainder(error+math.pi,math.tau)
            v = direction*min(.15,distance) if abs(error)<.30 else 0.
            return Request(v=v,w=turn(error,.32))
        if phase in ('Dock at pickup','Dock at delivery'):
            if now-self.since > 100.:
                return self.fail('Station markers could not be aligned',now)
            if (not pickup or self.align_pickup_entry) and not self.aligned:
                # The recognised marker anchors pose in MissionRuntime before
                # this step. Odometry bridges a turn away from the marker.
                self.entry_marker_seen |= station_offset(camera,station) is not None
                if not self.entry_marker_seen:
                    return Request(w=.30)
                centre = job['pickup'] if pickup else job['dropoff']
                entry = 1 if pickup else job['entry']
                command,self.aligned = line_up_at_dock(pose,centre,entry)
                return command
            v,w,aligned = dock_command(camera,station)
            if aligned:
                return self.phase_to('Lift' if pickup else 'Lower',now)
            return Request(v=v,w=w)
        if phase in ('Lift','Lower'):
            if now-self.since > 15.:
                return self.fail('Physical pickup or seating was not confirmed',now)
            target = .27 if pickup else 0.
            if abs(height-target)<.006 and (
                    has_load if pickup else packet['seated_order']==job['id']):
                return self.phase_to('Leave pickup' if pickup else 'Leave delivery',now)
            return Request(lift=target if still else None,stop=True)
        if phase in ('Leave pickup','Leave delivery'):
            if pickup and not self.egress_ok:
                if now < self.retry_at or not profile_ready:
                    return Request(stop=True)
                # The straight, sensor-checked exit is the first part of the loaded route.
                route,_ = survey.route(approach(job,True),approach(job,False),
                                       self.geometry(job),explore=self.explore_during_transport,
                                       speed=CARGO_PROFILES[self.speed_profile(job)].max_speed)
                if not route:
                    self.detail = 'No safe loaded route from pickup'
                    self.retry_at = now+2.
                    if now-self.since > 25.:
                        return self.fail(self.detail,now)
                    return Request(stop=True)
                self.egress_ok = True
            entry = 1 if pickup else job['entry']
            centre = job['pickup' if pickup else 'dropoff']
            distance = entry*(pose[0]-centre[0])
            if distance >= 3.04:
                return self.phase_to('Travel to delivery' if pickup else 'Receipt',now)
            if now-self.since > 65.:
                return self.fail('Dock exit obstructed',now)
            heading = math.pi if entry==1 else 0.
            offset = station_offset(camera,station)
            error = offset[2] if offset else heading-pose[2]
            return Request(v=-min(.32,max(.07,3.1-distance)),w=turn(error,.19))
        if phase=='Receipt':
            if job['status']=='delivered':
                self.completed.append(job['id'])
                return self.phase_to('Return to parking',now)
            if now-self.since>12.:
                return self.fail('Delivery receipt timed out',now)
            return Request(stop=True)
        return self.fail('Unexpected mission state',now)
