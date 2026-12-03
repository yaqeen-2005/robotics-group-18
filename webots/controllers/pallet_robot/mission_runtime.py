"""Connect the onboard devices, learned map, mission and last-stage wheel interlock."""
import csv
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path

import numpy as np

from cargo_motion_gate import CargoMotionGate
from cargo_profiles import CARGO_PROFILES
from common.clearance import FIXED_DECK, cargo_footprint
from delivery import Delivery, Request
from docking import station_offset
from mission_map import SurveyGrid, TrackedMap
from mission_perception import EncounterMap
from live_traffic import LiveTraffic, enabled as traffic_enabled
from side_ranges import SideRangeArray, seam_beams
from operator_mode import OperatorMode


class MissionRuntime:
    def __init__(self, robot, step, front, motion, root, navigation=None):
        self.robot, self.root, self.dt = robot, root, step/1000.
        self.repo = Path(os.getenv("G18_REPO",root.parent))
        self.rx = robot.getDevice('warehouse_events')
        self.rx.enable(step)
        self.tx = robot.getDevice('warehouse_commands')
        self.rear = robot.getDevice('rear_lidar')
        self.rear.enable(step*2)
        self.sides = [SideRangeArray(robot, side, step*2) for side in ('left','right')]
        self.front = front
        self.seam_sensors = []
        for prefix,sensor in [('front',front),('rear',self.rear)]:
            rays = []
            for index,name,_ in seam_beams(prefix,sensor.getHorizontalResolution(),0.):
                ray = robot.getDevice(name)
                if ray is not None:
                    ray.enable(step*2)
                    rays.append((index,ray))
            self.seam_sensors.append(rays)
        self.geometry_trial = Path(robot.getWorldPath()).stem=='demo_clearance'
        # Same mapping for baseline and adaptive runs in the traffic demo.
        # Native planner only; do not change the ROS or other demonstrations.
        self.dynamic_mapping = (Path(robot.getWorldPath()).stem=='demo_adaptive_traffic'
                                and navigation is None)
        self.navigation = navigation
        self.camera = robot.getDevice('dock_camera')
        self.camera.enable(step*4)
        self.camera.recognitionEnable(step*4)
        self.person_camera = robot.getDevice('person_camera')
        self.gate = CargoMotionGate(motion)
        self.mission = Delivery(os.getenv('G18_COMPARISON','full'))
        self.packet = self.mapper = self.risks = self.survey = None
        self.mode_epoch = -1
        self.recovery_epoch = 0
        self.next_send = self.next_log = self.next_save = 0.
        self.blocked_since = None
        self.path_failures = 0
        self.obstacle = ''
        self.last_phase = None
        self.last_spills = None
        self.next_grid = 0.
        self.next_preview = 0.
        self.rejected_epoch = None
        self.pose_lost = False
        self.recovering_ros = False
        self.active = False
        self._directions = []
        self.scanners = ((front,.52,0.,0.),(self.rear,-.52,0.,math.pi),
                         (self.sides[0],0.,.48,math.pi/2),(self.sides[1],0.,-.48,-math.pi/2))
        for sensor,sx,sy,yaw in self.scanners:
            n = sensor.getHorizontalResolution()
            angles = sensor.getFov()*(.5-(np.arange(n)+.5)/n)
            self._directions.append((np.cos(angles+yaw),np.sin(angles+yaw),sx,sy,sensor.getMinRange()))
        stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
        self.out = Path(os.getenv('G18_MISSION_RESULTS',root/'results'/'missions'))/stamp
        self.out.mkdir(parents=True)
        self.log_file = (self.out/'motion.csv').open('w',newline='',buffering=1)
        self.log = csv.writer(self.log_file)
        self.log.writerow(('time_s','phase','order','x_est_m','y_est_m','yaw_est_rad',
            'cargo','motion_profile','radius_m','command_m_s','command_rad_s',
            'encoder_m_s','encoder_rad_s','encoder_accel_m_s2','lift_m'))
        self.last_measurement = None
        self.operator = OperatorMode(self) if self.navigation is None else None
        self.traffic = (LiveTraffic(self.out) if not self.geometry_trial and traffic_enabled(robot.getWorldPath()) else None)
        self.traffic_person_stop = False
        if self.traffic:
            print('[Adaptive traffic] Live learning enabled; logs:',self.out,flush=True)
        if self.dynamic_mapping:
            print('[Dynamic mapping] Camera-associated temporary obstacle layer enabled',flush=True)
            self.dynamic_log = self.out/'dynamic_mapping.csv'
            with self.dynamic_log.open('w',newline='',encoding='utf-8') as stream:
                csv.writer(stream).writerow(('time_s','tagged_beams','dynamic_hit_cells',
                    'cleared_cells','active_cells','unconfirmed_cells','static_overlap_cells'))

    def send(self, **fields):
        self.tx.send(json.dumps(fields,allow_nan=False).encode())

    def read(self):
        while self.rx.getQueueLength():
            packet = json.loads(self.rx.getString())
            self.rx.nextPacket()
            if packet.get('type')=='warehouse_status' and 'parking' in packet:
                self.packet = packet
            elif self.operator and packet.get('type')=='command_result':
                self.operator.command_result(packet)

    def save_map(self, now):
        if not self.mapper or not self.mapper.grid.evidence:
            return
        snapshot = self.mapper.grid.snapshot((now,*self.mapper.pose),'warehouse')
        if self.operator and (self.operator.enabled or self.operator.map_announced):
            snapshot['discovered_stations'] = self.operator.stations
        if self.packet:
            x,y,yaw = self.packet['parking']
            snapshot['parking_target'] = dict(x_m=x,y_m=y,yaw_rad=yaw)
            snapshot['reported_spills'] = self.packet['reported_spills']
        path = self.out/'survey.json'
        tmp = path.with_suffix('.tmp')
        tmp.write_text(json.dumps(snapshot,separators=(',',':')))
        try:
            tmp.replace(path)
        except PermissionError:
            return  # A Windows viewer may briefly hold the previous snapshot open.
        if self.risks:
            self.risks.export()

    def dock_anchor(self):
        job = self.mission.job
        if not job:
            return
        pickup = self.mission.phase in ('Lift','Leave pickup','Dock at pickup')
        station = job['station' if pickup else 'destination']
        parking = self.mission.phase=='Park at bay'
        if parking:
            station = 'PARK'
        offset = station_offset(self.camera,station)
        if offset is None:
            return
        x,y,w = offset
        centre = self.packet['parking'] if parking else job['pickup' if pickup else 'dropoff']
        heading = math.remainder((math.pi if parking or pickup or job['entry']==1 else 0.)-w,math.tau)
        c,s = math.cos(heading),math.sin(heading)
        self.mapper.pose = (centre[0]-c*x+s*y,centre[1]-s*x-c*y,heading)

    def unsafe(self, request, frame, scans, cargo, now):
        v,w = request.v,request.w
        actual_v,actual_w = frame.velocity
        if abs(v)+abs(w)+abs(actual_v)+abs(actual_w)<.015:
            return False
        if self.risks and now < self.risks.person_until and v > 0.:
            self.traffic_person_stop = True
            self.obstacle = 'Camera-confirmed person'
            return True
        chunks = []
        for scan,(cs,sn,sx,sy,min_range) in zip(scans,self._directions):
            rr = np.asarray(scan)
            valid = np.isfinite(rr) & (rr>=min_range) & (rr<2.8)
            chunks.append((sx+rr[valid]*cs[valid],sy+rr[valid]*sn[valid]))
        x = np.concatenate([p[0] for p in chunks])
        y = np.concatenate([p[1] for p in chunks])
        profile = CARGO_PROFILES[self.gate.motion.profile_name]
        deck = cargo['deck_size_m'] if cargo else None
        transit = self.mission.phase.startswith(('Travel','Return'))
        shape = cargo_footprint(FIXED_DECK if self.mission.mode=='fixed' and transit else deck)
        front,rear_edge,half = shape[0][0],shape[2][0],shape[0][1]
        px,py,yaw = self.mapper.pose
        c,s = math.cos(yaw),math.sin(yaw)
        # A raised deck can overhang its two known support rails. Keep the
        # chassis envelope active on those returns, and full cargo checks elsewhere.
        rail = np.zeros(len(x),bool)
        phase = self.mission.phase
        rail_phases = ('Dock at delivery','Leave pickup','Dock at pickup','Leave delivery')
        if self.active and self.mission.job and phase in rail_phases:
            centre = self.mission.job['pickup' if phase in ('Leave pickup','Dock at pickup') else 'dropoff']
            job = self.mission.job
            station = job['station'] if phase in ('Leave pickup','Dock at pickup') else job['destination']
            offset = station_offset(self.camera,station) if self.operator and self.operator.job_id else None
            if offset is None:
                wx,wy = px+c*x-s*y-centre[0],py+s*x+c*y-centre[1]
            else:
                ox,oy,angle = offset
                cr,sr = math.cos(angle),math.sin(angle)
                wx,wy = cr*(x-ox)+sr*(y-oy),-sr*(x-ox)+cr*(y-oy)
            rail = (abs(wx)<1.23) & (abs(abs(wy)-.58)<.115)
        # Project in the requested direction far enough to brake from the measured speed.
        distance = .16*v + math.copysign(actual_v**2/(2*profile.max_deceleration),actual_v)
        angle = .16*w + math.copysign(actual_w**2/(2*profile.max_angular_acceleration),actual_w)
        radius = self.mission.geometry(cargo)
        for fraction in (.33,.67,1.):
            a = angle*fraction
            dx,dy = distance*fraction*math.cos(a/2),distance*fraction*math.sin(a/2)
            ca,sa = math.cos(a),math.sin(a)
            xx,yy = ca*(x-dx)+sa*(y-dy), -sa*(x-dx)+ca*(y-dy)
            hit = ((xx>rear_edge-.025)&(xx<front+.025)&(abs(yy)<half+.025)&~rail)
            hit |= rail & (xx>-.53)&(xx<.57)&(abs(yy)<.475)
            if hit.any():
                index = np.flatnonzero(hit)[0]
                self.obstacle = f'LiDAR ({x[index]:.2f}, {y[index]:.2f}) m'
                return True
            for spill in self.packet['reported_spills']:
                cx,cy = spill['center']
                sw,sh = spill['size']
                ex = max(0., abs(px+c*dx-s*dy-cx)-sw/2)
                ey = max(0., abs(py+s*dx+c*dy-cy)-sh/2)
                if math.hypot(ex,ey)<radius:
                    self.obstacle = spill['id']
                    return True
        return False

    def step(self, now, frame, height, still, moving_lift, manual, takeover, operator_key=None):
        if self.navigation is None:
            self.read()
        p = self.packet
        if not p or not frame or now-p['simulation_time_s']>1.25 or not math.isfinite(height):
            if self.traffic:
                self.traffic.reset()
            if self.navigation:
                self.navigation.cancel()
            return (*self.gate.motion.stop(),None)
        if self.mapper is None:
            self.mapper = TrackedMap(p['parking'],self.scanners)
        self.mapper.predict(now,frame.odom_pose)
        pending = bool(p['recovery_pending'])
        if p['recovery_epoch'] != self.recovery_epoch:
            if self.traffic:
                self.traffic.reset()
            self.pose_lost = not self.mapper.restore_estimate(p['recovery_checkpoint_s'],frame.odom_pose)
            if self.navigation and not self.pose_lost:
                self.navigation.restore(p['recovery_checkpoint_s'])
                self.recovering_ros = True
            self.recovery_epoch = p['recovery_epoch']
            self.mission.invalidate()
            if self.mission.phase=='Stopped' and p['autonomous'] and not self.pose_lost and not (self.operator and self.operator.job_id):
                self.blocked_since=None
                self.path_failures=0
                if self.mission.failed_phase=='Return to parking' and not p['carried_order']:
                    self.mission.phase_to('Return to parking',now)
                else:
                    self.mission.resume(p,self.mapper.pose,now)
            self.survey = None
            self.next_grid = 0.
        if takeover and p['autonomous'] and self.rejected_epoch != p['mode_epoch']:
            self.rejected_epoch = p['mode_epoch']
            self.send(op='autonomous',value=False)
        if self.operator:
            self.operator.poll(now,p,operator_key)
        operated = self.operator is not None and self.operator.enabled
        active = operated or (p['autonomous'] and self.rejected_epoch != p['mode_epoch'])
        if active and not self.active:
            self.path_failures = 0
            if not operated:
                self.mission.resume(p,self.mapper.pose,now)
            if not self.risks:
                self.risks = EncounterMap(self.root,self.out,self.person_camera,p['parking'])
        elif self.active and not active:
            self.mission.phase_to('Manual',now)
        self.active = active
        ros_ready = True
        if self.navigation:
            estimate = self.navigation.pose(now,p['parking'])
            if self.recovering_ros and estimate and math.dist(estimate[:2],self.mapper.pose[:2])<.22 and abs(
                    math.remainder(estimate[2]-self.mapper.pose[2],math.tau))<.12:
                self.recovering_ros = False
                self.mission.invalidate()
            if self.recovering_ros:
                estimate = None
            ros_ready = estimate is not None
            if self.recovering_ros and not self.pose_lost:
                ros_ready = True  # onboard scan matching resumed at the verified dry checkpoint
            if estimate and active and self.mission.phase.startswith(('Travel','Return','Dispatch')):
                self.mapper.pose = estimate
        if self.pose_lost:
            self.mission.fail('Recovery estimate unavailable; relocalisation required',now)
        # The panoramic render can produce a close ghost at a projection join.
        # Measure those same bearings against physical geometry, including thin obstacles.
        axial = [list(frame.ranges_m),self.rear.getRangeImage()]
        for scan,rays in zip(axial,self.seam_sensors):
            for index,ray in rays:
                reading = ray.getValue()
                if math.isfinite(reading) and reading>=0.:
                    scan[index] = reading
        scans = (*axial,*(s.getRangeImage() for s in self.sides))
        changed = False
        camera_sample = None
        if not pending and not self.pose_lost and any(math.isfinite(r) for scan in scans for r in scan):
            dynamic_indices = None
            if self.dynamic_mapping and active and now-self.mapper.last_scan>=.42:
                camera_sample = self.risks.camera_sample(now,frame,scans[0])
                if camera_sample is not None:
                    dynamic_indices = camera_sample[1]
            changed = self.mapper.observe(now,scans,dynamic_indices=dynamic_indices)
            if changed and self.dynamic_mapping and active:
                grid = self.mapper.grid
                summary = (grid.dynamic_scan_summary if grid.dynamic_time==now else (0,0,0,0,0))
                with self.dynamic_log.open('a',newline='',encoding='utf-8') as stream:
                    csv.writer(stream).writerow((round(now,3),len(dynamic_indices or ()),*summary))
        if changed and operated and self.operator.mode in ('mapping','ready'):
            self.operator.observe(now,self.mapper.pose,self.camera)
        if changed and active:
            self.risks.observe(now,self.mapper,frame,self.mission.job['id'] if self.mission.job else None,
                               front_ranges=scans[0],camera_sample=camera_sample)
        reports = tuple(site['id'] for site in p['reported_spills'])
        if reports != self.last_spills:
            # Recheck the next segment on the updated grid. A report on the
            # opposite side of the hall must not discard a usable frontier.
            self.next_grid = self.next_save = 0.
            self.last_spills = reports
        if active and self.mapper.frames and now>=self.next_grid:
            # The static clearance experiment compares length at a fixed minimum
            # clearance. Other worlds also price anticipated traffic and blockage.
            self.survey = SurveyGrid(self.mapper.grid,p['reported_spills'],None if self.geometry_trial else self.risks,traffic=self.traffic)
            self.next_grid = now+.70
        cargo = next((j for j in p['output_pallets'] if j['id']==p['carried_order']),None)
        load = cargo['profile'] if cargo else 'empty'
        confirmed = self.mission.speed_profile(cargo) if self.mission.mode!='full' else load
        old_phase = self.mission.phase
        if self.traffic:
            self.traffic.begin(now,old_phase,self.mission.job['id'] if self.mission.job else '')
        geometry_ready = not self.navigation or self.navigation.footprint_ready(cargo,self.mission.mode,now)
        stop = pending or self.pose_lost or (active and (not self.survey or not ros_ready
                                             or not geometry_ready or now-self.mapper.last_scan>1.4))
        if not active and not cargo and not p['seated_order']:
            stop |= any(j['status']=='in_transit' for j in p['output_pallets'])
        if stop:
            req = Request(stop=True)
        elif operated:
            if old_phase == 'Park at bay':
                self.dock_anchor()
            else:
                self.operator.anchor(self.mapper,self.camera)
            req = self.operator.step(now,self.mapper.pose,p,self.survey,self.camera,height,still,
                                     self.gate.active_load==confirmed)
            if takeover:
                req = Request(stop=True)
        elif active:
            if old_phase in ('Dock at pickup','Dock at delivery','Leave pickup','Leave delivery','Lift','Lower','Park at bay'):
                self.dock_anchor()
            req = self.mission.step(now,self.mapper.pose,p,self.survey,self.camera,height,still,
                                    self.gate.active_load==confirmed)
        else:
            req = Request(*manual,stop=takeover and manual==(0.,0.))
        if self.navigation:
            if self.navigation.path_failure:
                reason = self.navigation.path_failure
                self.navigation.path_failure = ''
                self.navigation.cancel()
                self.path_failures += 1
                self.mission.invalidate()
                self.mission.retry_at = now+1.8
                req = self.mission.fail(reason,now) if self.path_failures>=3 else Request(stop=True)
            elif old_phase!=self.mission.phase:
                self.path_failures = 0
            navigating = active and not req.stop and self.mission.phase.startswith(('Travel','Return'))
            if navigating and not self.recovering_ros and self.mission.path and self.mission.phase==old_phase:
                req = self.navigation.follow(now,self.mapper.pose,self.mission.path,p['parking'])
                if self.navigation.error:
                    req = self.mission.fail(self.navigation.error,now)
            else:
                self.navigation.cancel()
            if active and not ros_ready:
                self.mission.detail = 'Waiting for SLAM localisation'
            elif active and not geometry_ready:
                self.mission.detail = 'Waiting for costmap footprints'
        self.traffic_person_stop = False
        local_stop = active and self.unsafe(req,frame,scans,cargo,now)
        if local_stop:
            req.stop = True
            if self.blocked_since is None:
                self.blocked_since = now
                print(f'[AMR {now:.1f}s] Local stop: {self.obstacle}',flush=True)
            elif now-self.blocked_since>2. and self.mission.path:
                previous_exclusions = tuple(self.mission.traffic_avoid)
                self.mission.remember_blockage(self.mapper.pose,self.mission.path[0],
                                               self.mission.geometry(cargo),now,self.survey)
                self.risks.event('PATH_BLOCKED',self.mission.path[0])
                self.mission.invalidate()
                self.mission.retry_at = now+.6
                self.risks.event('REROUTE',self.mapper.pose[:2])
                if self.traffic and tuple(self.mission.traffic_avoid) != previous_exclusions:
                    self.blocked_since = None  # a new constrained planning attempt
            if self.blocked_since is not None and now-self.blocked_since>25.:
                req = self.mission.fail('Local clearance remained blocked',now)
            else:
                self.mission.detail = 'Waiting for local clearance: '+self.obstacle
        else:
            if (req.v or req.w) or old_phase != self.mission.phase:
                self.blocked_since = None
        moving = moving_lift or (req.lift is not None and abs(height-req.lift)>.003)
        v,w = self.gate.update(req.v,req.w,self.dt,confirmed_load=confirmed,stationary=still,
                               lift_moving=moving,safety_stop=req.stop)
        job = self.mission.job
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
            detail = ('Recovering from standstill' if p['recovery_pending']=='stuck_reset' else
                      'Spill reported; recovering' if pending else self.mission.detail)
            title = ' / '.join(filter(None,(self.mission.phase,job['id'] if active and job else '',detail)))
            extra = {}
            if self.survey and now >= self.next_preview:
                extra['map_preview'] = self.survey.preview(self.mapper.pose[:2])
                self.next_preview = now+2.
            self.send(op='drive_status',wheel_m_s=frame.velocity[0],rescue_stop=pending,mission=title,**extra)
            self.next_send = now+.16
        if self.mission.phase != self.last_phase:
            print(f'[AMR {now:.1f}s] {self.mission.phase}: {job["id"] if job else ""} {self.mission.detail}',flush=True)
            if self.mission.phase=='Travel to pickup':
                print('[AMR] Estimated delivery seconds:',self.mission.selection,flush=True)
            self.last_phase = self.mission.phase
        if now>=self.next_log:
            actual = frame.velocity[0]
            accel = (actual-self.last_measurement[1])/(now-self.last_measurement[0]) if self.last_measurement else 0.
            self.log.writerow((round(now,3),self.mission.phase,job['id'] if job else '',*self.mapper.pose,
                load,self.gate.motion.profile_name,self.mission.geometry(cargo),v,w,*frame.velocity,accel,height))
            self.last_measurement = now,actual
            self.next_log = now+.24
        if active and self.mapper.frames and (now>=self.next_save or old_phase=='Park at bay' and self.mission.phase=='Dispatch'):
            self.save_map(now)
            self.next_save = now+(3. if operated else 30.)
            if operated:
                self.operator.publish()
        return v,w,req.lift
