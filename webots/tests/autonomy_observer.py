"""Trial-only facility observer. Never sends a waypoint, pose or map to the AMR."""
import json
import math
import os
from pathlib import Path
import sys
from controller import Supervisor

root = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(root/'controllers/final_warehouse'))
from final_warehouse import Facility
from layout import CFG, SLATS, fixtures


def contacts(node):
    return {tuple(round(v, 4) for v in p.point) for p in node.getContactPoints(True)}


def collision_pairs(facility, obstacles, xy):
    # A contact position shared by both bodies identifies a physical pair.
    # Ignore the floor and the normal vertical support on a receiving rail.
    nearby = [(facility.node(name),name,item.kind=='rail') for item,name in obstacles
              if item.distance(xy)<2.]
    dynamic = [(p.spec['id'],p.pos,2.) for p in facility.people]
    for truck in facility.trucks:
        name = truck.spec['id']
        dynamic.extend([(name,truck.pos,4.),(name+'_STOCK',truck.cargo,3.)])
    for gate in facility.gates:
        g = gate.spec
        if abs(xy[0]-g['x']) < g['w']/2+2 and abs(xy[1]-g['y'])<2:
            for i in range(SLATS):
                name = g['id']+(f'_SLAT_{i}' if i else '')
                nearby.append((facility.node(name),name,False))
    nearby.extend((facility.node(name),name,False) for name,pos,r in dynamic
                  if math.dist(xy,pos[:2])<r)
    parts = [('robot',contacts(facility.body))]
    for job,pos,_ in facility.freight():
        if math.dist(xy,pos[:2])>=2.5:
            continue
        if job.phase=='in_transit':
            parts.append(('pallet',contacts(facility.items[job.ident])))
        elif job.ident not in facility.mission:
            nearby.append((facility.items[job.ident],job.ident,False))
    pairs=set()
    for node,name,rail in nearby:
        points=contacts(node)
        for part,body in parts:
            if any(not (rail and part=='pallet' and abs(z-.48)<.012)
                   for _,_,z in points & body):
                pairs.add((part,name))
    return pairs

class TrialFacility(Facility):
    parked_after = 0

    def command(self, data):
        previous_phase = self.mission
        super().command(data)
        if previous_phase.startswith('Return to parking') and self.mission.startswith('Dispatch'):
            self.parked_after = self.dispatch.deliveries


sim = Supervisor()
facility = TrialFacility(sim)
obstacles = [(item,'FIX_'+item.name.replace('-','M').replace('.','_')) for item in fixtures()]
previous = set()
collisions = {'robot':0,'pallet':0}
started = False
injected = False
delivered = 0
target = int(os.environ.get('G18_TRIAL_COUNT','1'))
limit = int(os.environ.get('G18_TRIAL_SECONDS','1200'))
spill_trial = os.environ.get('G18_TRIAL_SPILL') == '1'
reason = 'simulation ended'
while sim.step(facility.step_ms) != -1:
    facility.step()
    states = [j for j in facility.dispatch.jobs if j and j.phase=='ready']
    ready_count = 1 if os.getenv('G18_FIRST_READY')=='1' else 3
    if not started and len(states)>=ready_count and facility.motion:
        facility.set_mode(True)
        started = True
    robot_xy = facility.body.getPosition()[:2]
    if started:
        pairs = collision_pairs(facility, obstacles, robot_xy)
        for part,name in sorted(pairs-previous):
            collisions[part]+=1
            facility.log('trial_collision',body=part,obstacle=name)
        previous = pairs
    if (spill_trial and not injected and 'Travel to delivery' in facility.mission
            and math.dist(robot_xy,CFG['parking'])>5.0 and robot_xy[1]>0
            and abs(facility.motion['wheel_m_s']) > .20):
        # Scenario perturbation only. Move an existing unreported spill onto
        # the upcoming loaded drive, keeping the facility's active-count rules.
        sites = sorted(facility.spills.present - facility.spills.reported)
        if sites:
            site = facility.spills.sites[sites[0]]
            pos, rot = facility.body.getPosition(),facility.body.getOrientation()
            site['center'] = [pos[0]+3.7*rot[0],pos[1]+3.7*rot[3]]
            facility.random_spills = False
            facility.log('trial_spill',id=site['id'],center=site['center'])
            injected = True
    delivered = facility.dispatch.deliveries
    if facility.parked_after>=target and math.dist(robot_xy,CFG['parking'])<.35 and (
            not spill_trial or facility.recovery.epoch > 0):
        reason = 'delivered and returned to parking'
        break
    if facility.mission.startswith('Stopped') or facility.now >= limit:
        reason = facility.mission
        break
result = dict(passed=reason=='delivered and returned to parking', reason=reason, delivered=delivered,
              requested_deliveries=target, comparison=os.getenv('G18_COMPARISON','full'),
              spill_trial=spill_trial, recovered=facility.recovery.epoch, collisions=collisions,
              seconds=facility.now, seed=facility.seed)
(root/'trial.json').write_text(json.dumps(result,indent=2))
facility.events.close()
facility.truth_file.close()
sim.simulationQuit(0 if result['passed'] else 1)
