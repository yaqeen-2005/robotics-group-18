"""Trial-only facility observer. Never sends a waypoint, pose or map to the AMR."""
import json
from collections import Counter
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

    def insert(self, job, physical):
        if not physical and CFG.get('compact') and os.getenv('G18_TRIAL_PROFILE'):
            job.profile = os.environ['G18_TRIAL_PROFILE']
            job.dock = next(d for d in CFG['docks'] if d['id']==os.environ['G18_TRIAL_DOCK'])
        super().insert(job,physical)

    def command(self, data):
        previous_phase = self.mission
        super().command(data)
        if previous_phase.startswith('Park at bay') and self.mission.startswith(('Dispatch', 'Transport complete')):
            self.parked_after = self.dispatch.deliveries


sim = Supervisor()
facility = TrialFacility(sim)
obstacles = [(item,'FIX_'+item.name.replace('-','M').replace('.','_')) for item in fixtures()]
previous = set()
collisions = {'robot':0,'pallet':0}
started = False
operator_trial = os.getenv('G18_TRIAL_OPERATOR') == '1'
injected = False
delivered = 0
target = int(os.environ.get('G18_TRIAL_COUNT','1'))
limit = int(os.environ.get('G18_TRIAL_SECONDS','1200'))
spill_trial = os.environ.get('G18_TRIAL_SPILL') == '1'
case = os.getenv('G18_COMPACT_CASE') if CFG.get('compact') else None
demo = CFG.get('demo')
demo_crossings = []
crossings = []
last_y = CFG['parking'][1]
gate_requested = False
rescue_order = None
reason = 'simulation ended'
while sim.step(facility.step_ms) != -1:
    facility.step()
    states = [j for j in facility.dispatch.jobs if j and j.phase=='ready']
    ready_count = 1 if os.getenv('G18_FIRST_READY')=='1' else len(facility.dispatch.jobs)
    if not started and len(states)>=ready_count and facility.motion:
        if not operator_trial:
            facility.set_mode(True)
        started = True
    robot_xy = facility.body.getPosition()[:2]
    if CFG.get('sequence') and CFG['crossings']:
        if (last_y<0) != (robot_xy[1]<0):
            aperture = min(CFG['crossings'],key=lambda g:abs(g['x']-robot_xy[0]))
            job = next((j for j in facility.dispatch.jobs if j and j.phase=='in_transit'),None)
            demo_crossings.append(dict(time=facility.now,opening=aperture['id'],mission=facility.mission,order=job.ident if job else None,
                                       profile=job.profile if job else 'empty',northbound=robot_xy[1]>0))
        last_y = robot_xy[1]
    if case:
        if (last_y<0) != (robot_xy[1]<0):
            gate = min(facility.gates,key=lambda g:abs(g.spec['x']-robot_xy[0]))
            crossings.append(dict(time=facility.now,gate=gate.spec['id'],southbound=robot_xy[1]<0,
                                  loaded=any(j and j.phase=='in_transit' for j in facility.dispatch.jobs)))
        last_y = robot_xy[1]
        if not gate_requested and case in ('gate','no-route') and 'Leave pickup' in facility.mission:
            for gate in facility.gates[:1 if case=='gate' else 2]:
                gate.policy = dict(gate.policy,close_chance=1.,open_chance=0.)
            gate_requested = True
            facility.log('trial_gate_requested',case=case)
        if case=='spill' and not injected and 'Travel to delivery' in facility.mission and abs(facility.motion['wheel_m_s'])>.15 and any(
                p.cargo_id and math.dist(p.body[0][:2],robot_xy)>3.5 for p in facility.recovery.history):
            site = facility.spills.sites['spill_1']
            site['center'] = list(robot_xy)
            facility.spills.present.add(site['id'])
            rescue_order = facility.dispatch.jobs[0].ident
            facility.log('trial_spill',id=site['id'],order=rescue_order,center=site['center'])
            injected = True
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
            not spill_trial or facility.recovery.spill_rescues > 0):
        reason = 'delivered and returned to parking'
        break
    stopped = facility.mission.startswith('Stopped') and not facility.recovery.pending
    if stopped and facility.recovery.reset_count and facility.now<facility.recovery.reset_cooldown:
        stopped=False  # allow checkpoint acknowledgement and mission resumption
    if case=='no-route' and stopped and (abs(facility.motion['wheel_m_s'])>=.02 or math.hypot(*facility.body.getVelocity()[:2])>=.03):
        stopped = False  # allow the measured chassis to settle after the stop command
    if stopped or facility.now >= limit:
        reason = facility.mission
        break
passed = reason=='delivered and returned to parking'
checks = {}
if CFG.get('sequence'):
    with (facility.out/'events.jsonl').open() as stream:
        events = [json.loads(line) for line in stream]
    delivered_jobs = [e for e in events if e['event']=='order_delivered']
    checks['sequence'] = [e['profile'] for e in delivered_jobs]==CFG['sequence'][:target]
    checks['no_contacts'] = not any(collisions.values())
    loaded = [c for c in demo_crossings if c['order'] and c['northbound']]
    if demo=='demo_gate':
        closed = [e['time'] for e in events if e['event']=='gate' and e['state']=='closed']
        checks['second_delivery_detour'] = ([c['opening'] for c in loaded]==['G02','BYPASS'] and
            len({c['order'] for c in loaded})==2 and any(loaded[0]['time']<t<loaded[1]['time'] for t in closed))
    if demo=='demo_spill' and not operator_trial:
        checks['recovery'] = any(e['event']=='spill_rescued' and delivered_jobs and
            e.get('cargo')==delivered_jobs[0]['id'] for e in events)
        checks['detour'] = any(c['opening']=='FAR' for c in loaded)
        restored = next((e['time'] for e in events if e['event']=='spill_rescued'),None)
        checks['no_wet_reentry'] = restored is not None and not any(e['event']=='wheel_surface'
            and e['time']>restored and (e['left_wet'] or e['right_wet']) for e in events)
    if demo=='demo_traffic':
        checks['remained_dry'] = not any(e['event']=='wheel_surface' and
            (e['left_wet'] or e['right_wet']) for e in events)
        checks['working_forklift'] = any(t.trips for t in facility.trucks)
    if demo=='demo_handling':
        import csv
        with next(root.glob('results/missions/*/motion.csv')).open(newline='') as stream:
            moving = [r for r in csv.DictReader(stream) if r['phase']=='Travel to delivery' and abs(float(r['encoder_rad_s']))>.08]
        mode = os.getenv('G18_COMPARISON','full')
        for job in delivered_jobs:
            expected = {'long':'wide','heavy':'fragile'}.get(job['profile'],job['profile'])
            if mode!='full':
                expected = 'standard' if mode=='uniform' else 'fragile'
            checks['turned_'+job['id']] = any(r['order']==job['id'] and r['motion_profile']==expected for r in moving)
    if demo=='demo_clearance':
        expected = ['BULK' if p in ('wide','long') else 'STANDARD' for p in CFG['sequence']]
        if os.getenv('G18_COMPARISON')=='fixed':
            expected = ['RESERVE']*len(expected)
        checks['loaded_routes'] = [c['opening'] for c in loaded]==expected
    passed = passed and all(checks.values())
if case:
    loaded = [c['gate'] for c in crossings if c['loaded'] and not c['southbound']]
    checks['no_contacts'] = not any(collisions.values())
    if case=='clearance':
        expected = 'G03' if os.environ['G18_TRIAL_PROFILE'] in ('wide','long') or os.environ.get('G18_COMPARISON')=='fixed' else 'G02'
        checks['loaded_crossing'] = (loaded==[expected] if expected=='G03' or os.environ['G18_TRIAL_DOCK']=='D01'
                                     else len(loaded)==1 and loaded[0] in ('G02','G03'))
        if os.environ.get('G18_COMPARISON')!='fixed':
            checks['empty_shortcut'] = any(c['southbound'] and not c['loaded'] and c['gate']=='G02' for c in crossings)
    if case=='gate':
        checks['detour'] = gate_requested and facility.gates[0].phase=='closed' and loaded==['G03']
        checks['shortcut_used_before_closure'] = any(c['southbound'] and c['gate']=='G02' for c in crossings)
    if case=='no-route':
        passed = reason.startswith('Stopped') and any(s in reason.lower() for s in ('route','progress','clearance')) and delivered==0
        checks['sealed'] = gate_requested and all(g.phase=='closed' for g in facility.gates) and not loaded
        checks['stopped'] = abs(facility.motion['wheel_m_s'])<.02 and math.hypot(*facility.body.getVelocity()[:2])<.03
    if case=='handling':
        import csv
        sys.path.insert(0,str(root/'controllers/pallet_robot'))
        from cargo_motion_gate import LOAD_TO_MOTION
        from cargo_profiles import CARGO_PROFILES
        motion_file, = root.glob('results/missions/*/motion.csv')
        with motion_file.open(newline='') as stream:
            travel = [r for r in csv.DictReader(stream) if r['phase']=='Travel to delivery' and r['cargo']==os.environ['G18_TRIAL_PROFILE']]
        mode = os.environ['G18_COMPARISON']
        expected = LOAD_TO_MOTION[os.environ['G18_TRIAL_PROFILE']] if mode=='full' else 'standard' if mode=='uniform' else 'fragile'
        limits = CARGO_PROFILES[expected]
        checks['loaded_motion'] = any(abs(float(r['command_m_s']))>.03 for r in travel)
        checks['limits'] = all(r['motion_profile']==expected and abs(float(r['command_m_s']))<=limits.max_speed+1e-6
                               and abs(float(r['command_rad_s']))<=limits.max_turn_speed+1e-6 for r in travel)
    if case=='spill':
        with (facility.out/'events.jsonl').open() as stream:
            events = [json.loads(line) for line in stream]
        checks['same_pallet'] = bool(rescue_order and any(e['event']=='spill_rescued' and e['cargo']==rescue_order for e in events)
            and any(e['event']=='order_delivered' and e['id']==rescue_order for e in events))
        restores = [e['time'] for e in events if e['event']=='spill_rescued']
        checks['no_wet_reentry'] = bool(restores) and not any(e['event']=='wheel_surface' and
            e['time']>restores[0] and (e['left_wet'] or e['right_wet']) for e in events)
    passed = passed and all(checks.values())
with (facility.out/'events.jsonl').open() as stream:
    counts = Counter(json.loads(line)['event'] for line in stream)
interventions = {name:counts[name] for name in ('traffic_relocated','robot_stuck_reset','spill_rescued')}
result = dict(passed=passed, reason=reason, delivered=delivered,
              interventions=interventions, unassisted=not any(interventions.values()),
              requested_deliveries=target, comparison=os.getenv('G18_COMPARISON','full'),
              spill_trial=spill_trial, recovered=counts['spill_rescued'], collisions=collisions,
              seconds=facility.now, seed=facility.seed)
if case:
    result.update(scenario=case,profile=os.environ['G18_TRIAL_PROFILE'],dock=os.environ['G18_TRIAL_DOCK'],
                  crossings=crossings,checks=checks,spill_trial=case=='spill')
elif demo:
    result.update(scenario=demo,crossings=demo_crossings,checks=checks)
    result['passed'] = result['passed'] and not any(collisions.values())
(root/'trial.json').write_text(json.dumps(result,indent=2))
facility.events.close()
facility.truth_file.close()
sim.simulationQuit(0 if result['passed'] else 1)
