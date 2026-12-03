"""Add opt-in live learning hooks, without replacing shared files wholesale."""
from pathlib import Path
import argparse
import difflib

ROOT = Path(__file__).resolve().parents[1]/'controllers'/'pallet_robot'
EDITS = {}

def edit(file, old, new):
    EDITS.setdefault(file, []).append((old, new))

edit('mission_perception.py', '        self.person_until = -1.\n',
     '        self.person_until = -1.\n        self.traffic_sample_time = -math.inf\n')
edit('mission_perception.py', '        valid = ranges[np.isfinite(ranges)]\n',
     '''        valid = ranges[np.isfinite(ranges)]
        # A successful camera inference with usable range data supports a traffic observation.
        if valid.size:
            self.traffic_sample_time = now
''')
edit('mission_map.py', '    def __init__(self, mapper, spills, risks=None):\n',
     '    def __init__(self, mapper, spills, risks=None, traffic=None):\n')
edit('mission_map.py', '        self.risks = risks\n', '        self.risks = risks\n        self.traffic = traffic\n')
edit('mission_map.py', '    def route(self, start, goal, radius, *, explore=False, visited=(), detour=None, rng=None):\n',
     '    def route(self, start, goal, radius, *, explore=False, visited=(), detour=None, rng=None, speed=.45):\n')
edit('mission_map.py', '        cells = plan_path(grid, source, dest, attributes)\n',
     '''        if self.traffic is not None:
            cells = self.traffic.plan(grid,source,dest,origin=self.origin,resolution=self.res,
                                      speed=speed,attributes=attributes,known=direct)
        else:
            cells = plan_path(grid, source, dest, attributes)
''')
edit('mission_map.py', '        corners = shortcut(cells, smooth_free)\n',
     '''        if self.traffic is not None:
            smooth_free = self.traffic.smoothing_mask(smooth_free,self.origin,self.res)
        corners = shortcut(cells, smooth_free)
''')
edit('delivery.py', '            route,known = survey.route(start,goal,self.geometry(cargo),explore=True)\n',
     '            route,known = survey.route(start,goal,self.geometry(cargo),explore=True,speed=speed)\n')
edit('delivery.py', '    def navigate(self, now, pose, goal, radius, survey):\n',
     '    def navigate(self, now, pose, goal, radius, survey, speed=.45):\n')
edit('delivery.py', '                route, known = survey.route(xy,goal,radius)\n',
     '                route, known = survey.route(xy,goal,radius,speed=speed)\n')
edit('delivery.py', '            self.path, direct = survey.route(xy, goal, radius, explore=True, visited=self.visited, **options)\n',
     '            self.path, direct = survey.route(xy, goal, radius, explore=True, visited=self.visited, speed=speed, **options)\n')
edit('delivery.py', '            cmd,done = self.navigate(now,pose,goal,self.geometry(job if has_load else None),survey)\n',
     '''            travelling_load = job if has_load else None
            speed = CARGO_PROFILES[self.speed_profile(travelling_load)].max_speed
            cmd,done = self.navigate(now,pose,goal,self.geometry(travelling_load),survey,speed=speed)
''')
edit('delivery.py', '                                       self.geometry(job),explore=True)\n',
     '                                       self.geometry(job),explore=True,speed=CARGO_PROFILES[self.speed_profile(job)].max_speed)\n')
edit('mission_runtime.py', 'from mission_perception import EncounterMap\n',
     'from mission_perception import EncounterMap\nfrom live_traffic import LiveTraffic, enabled as traffic_enabled\n')
edit('mission_runtime.py', '        self.last_measurement = None\n',
     '''        self.last_measurement = None
        self.traffic = (LiveTraffic(self.out) if not self.geometry_trial
                        and traffic_enabled(robot.getWorldPath()) else None)
        self.traffic_person_stop = False
        if self.traffic:
            print('[Adaptive traffic] Live learning enabled; logs:',self.out,flush=True)
''')
edit('mission_runtime.py', '        if self.risks and now < self.risks.person_until and v > 0.:\n            return True\n',
     '''        if self.risks and now < self.risks.person_until and v > 0.:
            self.traffic_person_stop = True
            self.obstacle = 'Camera-confirmed person'
            return True
''')
edit('mission_runtime.py', "        if not p or not frame or now-p['simulation_time_s']>1.25 or not math.isfinite(height):\n",
     "        if not p or not frame or now-p['simulation_time_s']>1.25 or not math.isfinite(height):\n            if self.traffic:\n                self.traffic.reset()\n")
edit('mission_runtime.py', "        if p['recovery_epoch'] != self.recovery_epoch:\n",
     "        if p['recovery_epoch'] != self.recovery_epoch:\n            if self.traffic:\n                self.traffic.reset()\n")
edit('mission_runtime.py', "            self.survey = SurveyGrid(self.mapper.grid,p['reported_spills'],None if self.geometry_trial else self.risks)\n",
     "            self.survey = SurveyGrid(self.mapper.grid,p['reported_spills'],None if self.geometry_trial else self.risks,traffic=self.traffic)\n")
edit('mission_runtime.py', '        old_phase = self.mission.phase\n',
     '''        old_phase = self.mission.phase
        if self.traffic:
            self.traffic.begin(now,old_phase,self.mission.job['id'] if self.mission.job else '')
''')
edit('mission_runtime.py', '        if active and self.unsafe(req,frame,scans,cargo,now):\n',
     '''        self.traffic_person_stop = False
        local_stop = active and self.unsafe(req,frame,scans,cargo,now)
        if local_stop:
''')
edit('mission_runtime.py', '        job = self.mission.job\n        if now>=self.next_send or self.mission.phase != self.last_phase:\n',
     '''        job = self.mission.job
        if self.traffic:
            person_near = bool(self.risks and now < self.risks.person_until)
            self.traffic.observe(now,self.mapper.pose[:2],phase=self.mission.phase,
                order=job['id'] if job else '',
                eligible=(active and not stop and not moving and old_phase==self.mission.phase
                          and self.gate.active_load==confirmed),
                perception_fresh=bool(self.risks and self.risks.detector is not None
                                      and 0 <= now-self.risks.traffic_sample_time <= 1.5),
                person_stop=self.traffic_person_stop,person_near=person_near,
                other_stop=local_stop and not self.traffic_person_stop,
                actual_v=frame.velocity[0],actual_w=frame.velocity[1])
        if now>=self.next_send or self.mission.phase != self.last_phase:
''')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='Preflight without writing')
    args = parser.parse_args()
    changes = {}
    for file, edits in EDITS.items():
        path = ROOT/file
        raw = path.read_bytes()
        # Preserve BOM (if any) and Windows newline convention.
        original = raw.decode('utf-8-sig').replace('\r\n','\n')
        updated = original
        for old,new in edits:
            if updated.count(new)==1:
                continue
            if updated.count(old)!=1:
                raise SystemExit(f'No shared files changed: cannot uniquely locate hook in {file}: {old.strip()[:110]}')
            updated = updated.replace(old,new,1)
        compile(updated,str(path),'exec')
        if original != updated:
            encoded = updated.replace('\n','\r\n' if b'\r\n' in raw else '\n').encode('utf-8')
            changes[path] = (original,updated,(b'\xef\xbb\xbf' if raw.startswith(b'\xef\xbb\xbf') else b'')+encoded)
    for needed in ('adaptive_traffic.py','live_traffic.py'):
        path = ROOT/needed
        compile(path.read_bytes(),str(path),'exec')
    if args.check:
        for path,(old,new,_) in changes.items():
            print(''.join(difflib.unified_diff(old.splitlines(True),new.splitlines(True),fromfile=str(path),tofile=str(path))))
        print(f'Preflight passed: {len(changes)} shared files would change. No files written.')
        return
    for path,(_,_,data) in changes.items():
        path.write_bytes(data)
        print('Updated',path)
    print(f'Live traffic hooks ready ({len(changes)} shared files changed). No warehouse controller changes.')

if __name__=='__main__':
    main()
