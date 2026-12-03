"""Install conservative dynamic pedestrian mapping for the native traffic demo."""
import argparse
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CHANGES = {'localization/mapping.py': [('        self.evidence = defaultdict(int)\n',
                              '        self.evidence = defaultdict(int)\n'
                              '        # Only explicitly classified hits enter this separate layer.\n'
                              '        self.dynamic_cells = {}\n'
                              '        self.dynamic_time = -math.inf\n'
                              '        self.dynamic_ttl_s = 2.0\n'
                              '        self.dynamic_scan_summary = (0, 0, 0, 0, 0)\n'),
                             ('    def update(self, pose, ranges, *, clear_to_max=False, undo=None):\n',
                              '    def update(self, pose, ranges, *, clear_to_max=False, undo=None,\n'
                              '               dynamic_indices=(), dynamic_hits=None):\n'),
                             ('        free, occupied = set(), set()\n'
                              '        for angle, distance in zip(self.bearings, ranges):\n',
                              '        free, occupied, static_hits, moving_hits = set(), set(), set(), '
                              'set()\n'
                              '        dynamic_indices = set(dynamic_indices)\n'
                              '        for index, (angle, distance) in enumerate(zip(self.bearings, '
                              'ranges)):\n'),
                             ('            if hit:\n                occupied.add(end)\n',
                              '            if hit:\n'
                              '                occupied.add(end)\n'
                              '                if index in dynamic_indices:\n'
                              '                    moving_hits.add(end)\n'
                              '                else:\n'
                              '                    static_hits.add(end)\n'
                              '        if dynamic_hits is not None:\n'
                              '            dynamic_hits.update(moving_hits)\n'),
                             ('        for cell in occupied:\n',
                              '        # A dynamic endpoint still occludes its ray. Never carve free space\n'
                              '        # behind it, or remove any existing positive static evidence.\n'
                              '        for cell in static_hits:\n'),
                             ('    def snapshot(self, timed_pose, frame="startup_odometry"):\n'
                              '        if not self.evidence:\n',
                              '    def update_dynamic_layer(self, now, free, occupied, moving):\n'
                              '        """Fresh free rays clear dynamic cells; contradictory hits take '
                              'priority."""\n'
                              '        self.dynamic_time = now\n'
                              '        cleared = self.dynamic_cells.keys() & (set(free) - set(occupied))\n'
                              '        for cell in cleared:\n'
                              '            self.dynamic_cells.pop(cell, None)\n'
                              '        for cell in moving:\n'
                              '            self.dynamic_cells[cell] = now\n'
                              '        active = sum(now-t <= self.dynamic_ttl_s for t in '
                              'self.dynamic_cells.values())\n'
                              '        self.dynamic_scan_summary = (len(moving), len(cleared), active,\n'
                              '            len(self.dynamic_cells)-active,\n'
                              '            sum(self.evidence.get(c,0)>0 for c in self.dynamic_cells))\n'
                              '\n'
                              '    def planning_evidence(self, now=None):\n'
                              '        """Conservative combined view, without changing the static map.\n'
                              '\n'
                              '        After timeout a dynamic-only cell becomes unknown until observed '
                              'clear,\n'
                              '        not free. Existing static walls always remain occupied.\n'
                              '        """\n'
                              '        if not self.dynamic_cells:\n'
                              '            return self.evidence\n'
                              '        now = self.dynamic_time if now is None else now\n'
                              '        result = dict(self.evidence)\n'
                              '        for cell, seen in self.dynamic_cells.items():\n'
                              '            if now - seen <= self.dynamic_ttl_s:\n'
                              '                result[cell] = max(1, result.get(cell, 0))\n'
                              '            else:\n'
                              '                result[cell] = max(0, result.get(cell, 0))\n'
                              '        return result\n'
                              '\n'
                              '    def snapshot(self, timed_pose, frame="startup_odometry"):\n'
                              '        evidence = self.planning_evidence(timed_pose[0])\n'
                              '        if not evidence:\n'),
                             ('        xs, ys = zip(*self.evidence)\n', '        xs, ys = zip(*evidence)\n'),
                             ('        for (x, y), score in self.evidence.items():\n',
                              '        for (x, y), score in evidence.items():\n'),
                             ('            "grid": grid,\n',
                              '            "grid": grid,\n'
                              '            **({"dynamic_obstacles": {\n'
                              '                "cell_coordinates": "absolute_grid_indices",\n'
                              '                "ttl_s": self.dynamic_ttl_s,\n'
                              '                "active": [list(c) for c,t in '
                              'sorted(self.dynamic_cells.items())\n'
                              '                           if timestamp-t <= self.dynamic_ttl_s],\n'
                              '                "unconfirmed_clear": [list(c) for c,t in '
                              'sorted(self.dynamic_cells.items())\n'
                              '                                      if timestamp-t > self.dynamic_ttl_s],\n'
                              '                "static_positive": [list(c) for c in '
                              'sorted(self.dynamic_cells)\n'
                              '                                    if self.evidence.get(c,0)>0],\n'
                              '            }} if self.dynamic_time != -math.inf else {}),\n')],
 'controllers/pallet_robot/mission_map.py': [('    def observe(self, now, scans):\n',
                                              '    def observe(self, now, scans, *, '
                                              'dynamic_indices=None):\n'),
                                             ('        if moved:\n'
                                              '            self.pose = self.align(self.pose, scans[0])\n'
                                              '        undo = {}\n',
                                              '        if moved:\n'
                                              '            # Dynamic returns are not stable scan-matching '
                                              'landmarks.\n'
                                              '            align_scan = scans[0]\n'
                                              '            if dynamic_indices:\n'
                                              '                align_scan = list(align_scan)\n'
                                              '                for index in dynamic_indices:\n'
                                              '                    align_scan[index] = math.inf\n'
                                              '            self.pose = self.align(self.pose, align_scan)\n'
                                              '        undo = {}\n'
                                              '        moving_hits, all_free, all_hits = set(), set(), '
                                              'set()\n'),
                                             ('        for device, scan in zip(self.scanners,scans):\n'
                                              '            free, hits = device.update(self.pose, scan, '
                                              'clear_to_max=True, undo=undo)\n'
                                              '            self.observations.update(dict.fromkeys(free, '
                                              'False))\n'
                                              '            self.observations.update(dict.fromkeys(hits, '
                                              'True))\n',
                                              '        for index, (device, scan) in '
                                              'enumerate(zip(self.scanners,scans)):\n'
                                              '            free, hits = device.update(self.pose, scan, '
                                              'clear_to_max=True, undo=undo,\n'
                                              '                dynamic_indices=(dynamic_indices or ()) if '
                                              'index == 0 else (),\n'
                                              '                dynamic_hits=moving_hits)\n'
                                              '            all_free.update(free)\n'
                                              '            all_hits.update(hits)\n'
                                              '            self.observations.update(dict.fromkeys(free, '
                                              'False))\n'
                                              '            self.observations.update(dict.fromkeys(hits, '
                                              'True))\n'),
                                             ('                    self.grid.evidence[pt] = -8\n'
                                              '        self.journal.append((now, undo))\n',
                                              '                    self.grid.evidence[pt] = -8\n'
                                              '                    all_free.add(pt)\n'
                                              '        if dynamic_indices is not None or '
                                              'self.grid.dynamic_cells:\n'
                                              '            self.grid.update_dynamic_layer(now, all_free, '
                                              'all_hits, moving_hits)\n'
                                              '        self.journal.append((now, undo))\n'),
                                             ('        evidence = mapper.evidence\n',
                                              '        evidence = (mapper.planning_evidence() if '
                                              "hasattr(mapper, 'planning_evidence')\n"
                                              '                    else mapper.evidence)\n')],
 'controllers/pallet_robot/mission_perception.py': [('        if not self.detector or now < '
                                                     'self.next_camera:\n'
                                                     '            return\n'
                                                     '        self.next_camera = now + 1.\n'
                                                     '        image = self.camera.getImage()\n'
                                                     '        if not image:\n'
                                                     '            return\n'
                                                     '        width, height = self.camera.getWidth(), '
                                                     'self.camera.getHeight()\n'
                                                     '        bgr = '
                                                     'np.frombuffer(image,np.uint8).reshape(height,width,4)[:,:,:3].copy()\n'
                                                     '        ranges = np.asarray(frame.ranges_m if '
                                                     'front_ranges is None else front_ranges)\n'
                                                     '        angles = np.asarray(frame.angles_rad)\n'
                                                     '        # Camera and LiDAR face forward, separated by '
                                                     '13 cm in x. Require\n'
                                                     '        # actual range support for the horizontal '
                                                     'extent of each person box.\n'
                                                     '        matches = []\n'
                                                     '        blocking = []\n'
                                                     '        for detection in self.detector.detect(bgr):\n'
                                                     '            bearing = '
                                                     "detection.to_lidar_query(width,self.camera.getFov(),now)['bearing_radians']\n"
                                                     '            support = '
                                                     'ranges[(abs(angles-bearing)<.045) & '
                                                     'np.isfinite(ranges)]\n'
                                                     '            if not support.size:\n'
                                                     '                continue\n'
                                                     '            r = float(np.median(support))\n'
                                                     '            if not 1.5 <= r <= 4.:\n'
                                                     '                continue\n',
                                                     '        if not self.detector or now < '
                                                     'self.next_camera:\n'
                                                     '            return\n'
                                                     '        self.next_camera = now + 1.\n'
                                                     '        if camera_sample is None:\n'
                                                     '            camera_sample = self.camera_sample(now, '
                                                     'frame, front_ranges)\n'
                                                     '        if camera_sample is None:\n'
                                                     '            return\n'
                                                     '        associated, _ = camera_sample\n'
                                                     '        ranges = np.asarray(frame.ranges_m if '
                                                     'front_ranges is None else front_ranges)\n'
                                                     '        matches = []\n'
                                                     '        blocking = []\n'
                                                     '        for bearing, r in associated:\n'),
                                                    ('    def observe(self, now, mapper, frame, job, '
                                                     'front_ranges=None):\n',
                                                     '    def camera_sample(self, now, frame, '
                                                     'front_ranges=None):\n'
                                                     '        """Associate current camera boxes with current '
                                                     'front-scan returns.\n'
                                                     '\n'
                                                     '        Keep the existing narrow centre-bearing '
                                                     'association for risk events.\n'
                                                     '        Require stronger range support before '
                                                     'withholding a static map hit.\n'
                                                     '        """\n'
                                                     '        if not self.detector:\n'
                                                     '            return None\n'
                                                     '        image = self.camera.getImage()\n'
                                                     '        if not image:\n'
                                                     '            return None\n'
                                                     '        width, height = self.camera.getWidth(), '
                                                     'self.camera.getHeight()\n'
                                                     '        bgr = '
                                                     'np.frombuffer(image,np.uint8).reshape(height,width,4)[:,:,:3].copy()\n'
                                                     '        ranges = np.asarray(frame.ranges_m if '
                                                     'front_ranges is None else front_ranges)\n'
                                                     '        angles = np.asarray(frame.angles_rad)\n'
                                                     '        matches, indices = [], set()\n'
                                                     '        for detection in self.detector.detect(bgr):\n'
                                                     '            query = '
                                                     'detection.to_lidar_query(width,self.camera.getFov(),now)\n'
                                                     "            bearing = query['bearing_radians']\n"
                                                     '            near = (abs(angles-bearing)<.045) & '
                                                     'np.isfinite(ranges)\n'
                                                     '            support = ranges[near]\n'
                                                     '            if not support.size:\n'
                                                     '                continue\n'
                                                     '            r = float(np.median(support))\n'
                                                     '            if not 1.5 <= r <= 4.:\n'
                                                     '                continue\n'
                                                     '            matches.append((bearing,r))\n'
                                                     '            # Require at least two agreeing centre '
                                                     'rays, then tag only\n'
                                                     '            # depth-consistent rays inside the box and '
                                                     'within a narrow angle.\n'
                                                     '            # Never suppress every return in the box '
                                                     'or anything behind it.\n'
                                                     '            consistent = near & (abs(ranges-r)<=.18)\n'
                                                     '            if np.count_nonzero(consistent)>=2:\n'
                                                     "                left, _, right, _ = query['box_xyxy']\n"
                                                     '                focal = '
                                                     'width/(2*math.tan(self.camera.getFov()/2))\n'
                                                     '                lo = math.atan((width/2-right)/focal)\n'
                                                     '                hi = math.atan((width/2-left)/focal)\n'
                                                     '                selected = ((angles>=lo) & '
                                                     '(angles<=hi) &\n'
                                                     '                            (abs(angles-bearing)<=.18) '
                                                     '& np.isfinite(ranges) &\n'
                                                     '                            (abs(ranges-r)<=.18))\n'
                                                     '                indices.update(int(i) for i in '
                                                     'np.flatnonzero(selected))\n'
                                                     '        return matches, indices\n'
                                                     '\n'
                                                     '    def observe(self, now, mapper, frame, job, '
                                                     'front_ranges=None, camera_sample=None):\n')],
 'controllers/pallet_robot/mission_runtime.py': [('        self.geometry_trial = '
                                                  "Path(robot.getWorldPath()).stem=='demo_clearance'\n",
                                                  '        self.geometry_trial = '
                                                  "Path(robot.getWorldPath()).stem=='demo_clearance'\n"
                                                  '        # Same mapping for baseline and adaptive runs in '
                                                  'the traffic demo.\n'
                                                  '        # Native planner only; do not change the ROS or '
                                                  'other demonstrations.\n'
                                                  '        self.dynamic_mapping = '
                                                  "(Path(robot.getWorldPath()).stem=='demo_adaptive_traffic'\n"
                                                  '                                and navigation is '
                                                  'None)\n'),
                                                 ('        if self.traffic:\n'
                                                  "            print('[Adaptive traffic] Live learning "
                                                  "enabled; logs:',self.out,flush=True)\n",
                                                  '        if self.traffic:\n'
                                                  "            print('[Adaptive traffic] Live learning "
                                                  "enabled; logs:',self.out,flush=True)\n"
                                                  '        if self.dynamic_mapping:\n'
                                                  "            print('[Dynamic mapping] Camera-associated "
                                                  "temporary obstacle layer enabled',flush=True)\n"
                                                  '            self.dynamic_log = '
                                                  "self.out/'dynamic_mapping.csv'\n"
                                                  '            with '
                                                  "self.dynamic_log.open('w',newline='',encoding='utf-8') as "
                                                  'stream:\n'
                                                  '                '
                                                  "csv.writer(stream).writerow(('time_s','tagged_beams','dynamic_hit_cells',\n"
                                                  '                    '
                                                  "'cleared_cells','active_cells','unconfirmed_cells','static_overlap_cells'))\n"),
                                                 ('        changed = False\n'
                                                  '        if not pending and not self.pose_lost and '
                                                  'any(math.isfinite(r) for scan in scans for r in scan):\n'
                                                  '            changed = self.mapper.observe(now,scans)\n'
                                                  '        if changed and active:\n'
                                                  '            '
                                                  "self.risks.observe(now,self.mapper,frame,self.mission.job['id'] "
                                                  'if self.mission.job else None,\n'
                                                  '                               front_ranges=scans[0])\n',
                                                  '        changed = False\n'
                                                  '        camera_sample = None\n'
                                                  '        if not pending and not self.pose_lost and '
                                                  'any(math.isfinite(r) for scan in scans for r in scan):\n'
                                                  '            dynamic_indices = None\n'
                                                  '            if self.dynamic_mapping and active and '
                                                  'now-self.mapper.last_scan>=.42:\n'
                                                  '                camera_sample = '
                                                  'self.risks.camera_sample(now,frame,scans[0])\n'
                                                  '                if camera_sample is not None:\n'
                                                  '                    dynamic_indices = camera_sample[1]\n'
                                                  '            changed = '
                                                  'self.mapper.observe(now,scans,dynamic_indices=dynamic_indices)\n'
                                                  '            if changed and self.dynamic_mapping and '
                                                  'active:\n'
                                                  '                grid = self.mapper.grid\n'
                                                  '                summary = (grid.dynamic_scan_summary if '
                                                  'grid.dynamic_time==now else (0,0,0,0,0))\n'
                                                  '                with '
                                                  "self.dynamic_log.open('a',newline='',encoding='utf-8') as "
                                                  'stream:\n'
                                                  '                    '
                                                  'csv.writer(stream).writerow((round(now,3),len(dynamic_indices '
                                                  'or ()),*summary))\n'
                                                  '        if changed and active:\n'
                                                  '            '
                                                  "self.risks.observe(now,self.mapper,frame,self.mission.job['id'] "
                                                  'if self.mission.job else None,\n'
                                                  '                               '
                                                  'front_ranges=scans[0],camera_sample=camera_sample)\n')]}

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check',action='store_true')
    args=parser.parse_args()
    pending={}
    for rel, edits in CHANGES.items():
        p=ROOT/rel
        original=p.read_text(encoding='utf-8')
        result=original
        for old,new in edits:
            if result.count(new)==1:
                continue
            if result.count(old)!=1:
                raise SystemExit(f'Unexpected source in {rel}: {old[:100]!r}; no controller files changed.')
            result=result.replace(old,new,1)
        compile(result,str(p),'exec')
        if result!=original:
            pending[p]=result
    for p,result in pending.items():
        print(('Would update ' if args.check else 'Updating ')+str(p))
        if not args.check:
            newline='\r\n' if b'\r\n' in p.read_bytes() else '\n'
            p.write_text(result,encoding='utf-8',newline=newline)
    print(f'{len(pending)} source files '+('ready' if args.check else 'updated')+'; no world changes.')

if __name__=='__main__':
    main()
