"""Operator-led survey and transport using the live map and observed station markers."""
from collections import deque
import json
import math
import re
import subprocess

from delivery import Request
from docking import station_offset


DOOR_WAIT_PHASES = ("Travel to pickup","Travel to delivery","Leave pickup","Leave delivery","Return to parking")
DOOR_HINT_RADIUS_M = 2.5
STATION = re.compile(r"(P\d+|D\d+|PARK)(?:_NEAR)?_[LR]$")


def write_json(path, data):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, separators=(",", ":"), allow_nan=False), encoding="utf-8")
    tmp.replace(path)


class OperatorMode:
    def __init__(self, runtime):
        self.runtime = runtime
        self.directory = runtime.out
        self.inbox = self.directory / "commands"
        self.inbox.mkdir()
        self.mode = "menu"
        self.target = None
        self.expected = None
        self.job_id = None
        self.pair = None
        self.assignment = None
        self.wait_until = 0.
        self.wait_gate = None
        self.door_hint = None
        self.retries_from = None
        self.deadline = 0.
        self.scan_until = None
        self.next_poll = self.next_observe = 0.
        self.visited = []
        self.stations = {}
        self.station_updated = {}
        self.search_since = 0.
        self.initial_scan = False
        self.samples = {}
        self.map_announced = False
        self.message = "M: map and discover stations | T: operator transport | B: automatic delivery"
        self.publish()
        print(f"[Operator] {self.message}", flush=True)
        print(f"[Operator] Console: {self.command_line('shell')}", flush=True)

    @property
    def enabled(self):
        return self.mode != "menu"

    def command_line(self, *tokens):
        tool = self.runtime.repo / "webots/tools/warehouse_operator.py"
        return subprocess.list2cmdline(["python", str(tool), "--session", str(self.directory), *tokens])

    def publish(self):
        try:
            write_json(self.directory / "operator.json", dict(
                mode=self.mode, message=self.message, stations=self.stations, active_order=self.job_id,
                map_ready=(self.directory / "survey.json").is_file()))
        except PermissionError:
            # A concurrent Windows reader can hold the old status briefly.
            # The next publisher tick will retry with the latest state.
            pass

    def observe(self, now, pose, camera):
        if now < self.next_observe:
            return
        self.next_observe = now+.43
        models = (obj.getModel() for obj in camera.getRecognitionObjects())
        labels = {m[1] for name in models
                  if (m := STATION.fullmatch(name.decode() if isinstance(name, bytes) else name))}
        c, s = math.cos(pose[2]), math.sin(pose[2])
        for label in labels:
            offset = station_offset(camera, label)
            if offset is None:
                continue
            x, y, angle = offset
            heading = math.remainder(pose[2]+angle, math.tau)
            position = (pose[0]+c*x-s*y, pose[1]+s*x+c*y)
            history = self.samples.setdefault(label, deque(maxlen=5))
            history.append((*position, heading))
            if len(history) < 3:
                continue
            # A single unstable observation must not relocate a station.
            nearby = [sample for sample in history if math.dist(sample[:2],position) < .38
                      and abs(math.remainder(sample[2]-heading, math.tau)) < .20]
            if len(nearby) < 3:
                continue
            xy = [sum(row[i] for row in nearby)/len(nearby) for i in (0,1)]
            self.station_updated[label] = now
            self.stations[label] = dict(position_m=xy, yaw_rad=heading,
                type="Pickup" if label.startswith("P") and label != "PARK" else
                "Drop-off" if label.startswith("D") else "Parking")

    def announce_map(self, now):
        self.runtime.save_map(now)
        if not (self.directory / "survey.json").is_file():
            return
        self.map_announced = True
        tool = self.runtime.repo / "webots/tools/map_view_editor.py"
        command = subprocess.list2cmdline(["python", str(tool), str(self.directory), "--live"])
        print(f"[Operator] Map viewer: {command}", flush=True)
        self.publish()

    def set_mode(self, mode, now, message, phase):
        self.mode, self.message = mode, message
        self.runtime.mission.explore_during_transport = mode != "transport"
        self.runtime.mission.align_pickup_entry = mode == "transport"
        self.runtime.blocked_since = None
        self.runtime.mission.phase_to(phase, now)
        self.publish()

    def finish_survey(self, now, message):
        self.target = self.expected = self.scan_until = None
        self.set_mode("ready", now, message, "Survey ready")
        self.announce_map(now)
        print(f"[Operator] {message}", flush=True)
        return Request(stop=True)

    def exit(self, now):
        self.target = self.expected = self.scan_until = None
        self.job_id = self.pair = None
        self.assignment = None
        self.wait_until = 0.
        self.door_hint = None
        self.runtime.mission.job = None
        self.set_mode("menu", now, "Mode selection: M map, T transport, B automatic.", "Manual")

    def command_result(self, packet):
        if self.assignment and packet.get("request_id") == self.assignment["request"]:
            self.assignment["reply"] = packet

    def poll(self, now, packet, key=None):
        if packet["autonomous"]:
            if self.job_id:
                self.runtime.send(op="autonomous", value=False)
            elif self.enabled:
                self.exit(now)
            key = None
        if key:
            try:
                self.handle(key, now, packet)
            except ValueError as exc:
                print(f"[Operator] {exc}", flush=True)
        if now < self.next_poll:
            return
        self.next_poll = now+.20
        for path in sorted(self.inbox.glob("*.json"))[:8]:
            try:
                data = json.loads(path.read_text(encoding="utf-8"))
                tokens = data["tokens"]
                if not isinstance(tokens, list) or not all(isinstance(t,str) for t in tokens):
                    raise ValueError("Expected command words.")
                if packet["autonomous"]:
                    raise ValueError("B mode is active. Turn it off before using operator commands.")
                message = self.handle(tokens, now, packet)
                response = dict(ok=True, message=message)
            except (OSError, KeyError, ValueError, TypeError) as exc:
                response = dict(ok=False, message=str(exc))
            write_json(path.with_suffix(".result"), response)
            path.unlink(missing_ok=True)

    def handle(self, tokens, now, packet):
        if not tokens:
            raise ValueError("Enter map, finish, explore, find, deliver, door, wait-door, cancel, or menu.")
        command, *args = tokens
        command = command.lower()
        if command == "status":
            return f"{self.mode}: {self.message.rstrip('.')}. Discovered: {', '.join(sorted(self.stations)) or 'none'}."
        if command == "menu":
            if self.job_id:
                raise ValueError("Cancel the active transport before leaving this mode.")
            if self.mode == "mapping":
                self.announce_map(now)
            self.exit(now)
            return self.message
        if command == "cancel":
            if self.mode == "transport":
                self.job_id = self.pair = self.assignment = None
                self.wait_until = 0.
                self.door_hint = None
                self.runtime.mission.job = None
                self.set_mode("ready", now, "Transport cancelled. Cargo remains where it is.", "Survey ready")
                return self.message
            if self.mode == "mapping":
                self.finish_survey(now, "Survey stopped. Current observations saved.")
                return self.message
            raise ValueError("There is no active operation to cancel.")
        if command in ("map", "explore", "find"):
            if self.job_id or packet["carried_order"]:
                raise ValueError("Finish or cancel transport and unload before surveying.")
            if command != "map" and not self.map_announced:
                raise ValueError("Start mapping and wait for the first map before requesting an extension.")
            expected = None
            target = None
            if command != "map":
                if len(args) != (3 if command == "find" else 2):
                    raise ValueError("Use explore X Y or find STATION X Y.")
                if command == "find":
                    expected = args.pop(0).upper()
                    if not re.fullmatch(r"P\d+|D\d+|PARK", expected):
                        raise ValueError("Enter a marker ID such as P01 or D03.")
                target = tuple(map(float,args))
                if not all(math.isfinite(v) and abs(v)<500 for v in target):
                    raise ValueError("Enter valid map coordinates in metres.")
            self.target, self.expected, self.scan_until = target, expected, None
            self.visited.clear()
            self.deadline = now+(360. if target is None else 150.)
            self.search_since = now
            self.initial_scan = False
            self.set_mode("mapping", now, "Discovering stations and scanning the map.", "Surveying")
            return self.message
        if command == "finish" and self.mode == "mapping":
            self.finish_survey(now, "Survey saved.")
            return self.message
        if command == "transport":
            if not self.map_announced:
                raise ValueError("Create a map before entering transport.")
            if not self.job_id:
                ready = next((job for job in packet["output_pallets"] if job["status"] == "ready"
                              and job["station"] in self.stations and job["destination"] in self.stations),None)
                example = f'{ready["station"]} to {ready["destination"]}' if ready else "PICKUP to DROP-OFF"
                self.finish_survey(now, f"Transport ready. Use {example}.")
            return self.message
        if command == "door":
            if not self.job_id or self.assignment:
                raise ValueError("Dispatch a transport before marking a door for it.")
            if len(args) != 2:
                raise ValueError("Use door X Y to mark a doorway in map coordinates.")
            point = tuple(map(float,args))
            if not all(math.isfinite(value) and abs(value)<500 for value in point):
                raise ValueError("Enter valid map coordinates in metres.")
            self.door_hint = point
            self.message = f"Door marked at ({point[0]:.2f}, {point[1]:.2f}). Will wait when nearby."
            self.publish()
            return self.message
        if command == "wait-door":
            if not self.job_id or self.assignment:
                raise ValueError("There is no confirmed active transport to resume.")
            gate = args[0].upper() if args else None
            if len(args)>1 or gate and gate not in {item["id"] for item in packet["gates"]}:
                raise ValueError("Use wait-door or wait-door GATE-ID from the Webots display.")
            resume = self.door_resume_phase()
            if resume not in DOOR_WAIT_PHASES:
                raise ValueError("A door wait is available during transit or dock exit.")
            return self.begin_door_wait(now,resume,gate)
        if command == "deliver":
            tokens = args
        if len(tokens) == 3 and tokens[1].lower() == "to":
            return self.dispatch(tokens[0].upper(), tokens[2].upper(), now, packet)
        raise ValueError("Use map, finish, explore X Y, find STATION X Y, P01 to D03, door X Y, wait-door, cancel, or menu.")

    def door_resume_phase(self):
        mission = self.runtime.mission
        return mission.failed_phase if mission.phase == "Stopped" else mission.phase

    def begin_door_wait(self, now, resume, gate=None):
        self.retries_from = resume
        self.wait_gate, self.wait_until = gate, now+(30. if gate else 10.)
        self.message = f"Waiting for {gate or 'the passage'} before retrying."
        self.publish()
        return self.message

    def dispatch(self, pickup, drop, now, packet):
        if not self.map_announced:
            raise ValueError("Create a map before dispatching.")
        if self.job_id or packet["carried_order"]:
            raise ValueError("A transport or a carried pallet is already active.")
        if len(pickup) == 1 and pickup.isalpha() and pickup == drop:
            pickup = f"P{ord(pickup)-ord('A')+1:02d}"
            drop = next((j["destination"] for j in packet["output_pallets"]
                         if j["station"] == pickup and j["status"] == "ready"), None)
            if not drop:
                raise ValueError(f"No ready pallet is assigned at {pickup}.")
        if pickup not in self.stations or drop not in self.stations:
            raise ValueError("Both stations must be detected first. Use find STATION X Y to expand the survey.")
        if self.stations[pickup]["type"] != "Pickup" or self.stations[drop]["type"] != "Drop-off":
            raise ValueError("Choose a pickup station followed by a drop-off station.")
        ready = next((j for j in packet["output_pallets"] if j["status"]=="ready" and j["station"]==pickup),None)
        if not ready:
            raise ValueError(f"No ready pallet is available at {pickup}.")
        self.job_id, self.pair = ready["id"], (pickup, drop)
        if ready["destination"] != drop:
            request = f"operator-{self.job_id}-{now:.3f}"
            self.assignment = dict(request=request,deadline=now+4.,reply=None)
            self.runtime.send(op="operator_assign",request_id=request,order=self.job_id,destination=drop)
            self.set_mode("transport", now, f"Confirming {pickup} to {drop}.", "Confirming assignment")
        else:
            self.start_transport(ready,now)
        return self.message

    def start_transport(self, job, now):
        self.assignment = None
        self.runtime.mission.job = self.profile(job)
        self.set_mode("transport",now,f"Transporting {self.pair[0]} to {self.pair[1]}.","Travel to pickup")

    def profile(self, job):
        pickup, drop = (self.stations[name] for name in self.pair)
        return dict(job, pickup=pickup["position_m"], dropoff=drop["position_m"],
                    entry=1 if math.cos(drop["yaw_rad"]) < 0 else -1)

    def anchor(self, mapper, camera):
        phase = self.runtime.mission.phase
        if not self.job_id or not self.pair:
            return
        if phase in ("Dock at pickup","Lift","Leave pickup"):
            station = self.pair[0]
        elif phase in ("Dock at delivery","Lower","Leave delivery"):
            station = self.pair[1]
        else:
            return
        observed = station_offset(camera,station)
        if observed is None:
            return
        # Reobserve the surveyed landmark to align odometry in the same map frame.
        x,y,yaw = observed
        landmark = self.stations[station]
        sx,sy = landmark["position_m"]
        heading = math.remainder(landmark["yaw_rad"]-yaw,math.tau)
        c,s = math.cos(heading),math.sin(heading)
        pose = (sx-c*x+s*y,sy-s*x-c*y,heading)
        if math.dist(mapper.pose[:2],pose[:2]) < 1.5:
            mapper.pose = pose

    def step(self, now, pose, packet, survey, camera, height, still, profile_ready):
        mission = self.runtime.mission
        if self.mode == "transport":
            if self.assignment:
                reply = self.assignment["reply"]
                job = next((item for item in packet["output_pallets"] if item["id"]==self.job_id
                            and item["destination"]==self.pair[1] and item["status"]=="ready"),None)
                if reply and reply["ok"] and job:
                    self.start_transport(job,now)
                elif (reply and not reply["ok"]) or now >= self.assignment["deadline"]:
                    message = (reply or {}).get("reason","Assignment confirmation timed out.")
                    self.job_id = self.pair = self.assignment = None
                    self.set_mode("ready",now,message,"Survey ready")
                return Request(stop=True)
            if not self.wait_until and self.door_hint is not None:
                resume = self.door_resume_phase()
                if resume in DOOR_WAIT_PHASES and math.dist(pose[:2],self.door_hint) <= DOOR_HINT_RADIUS_M:
                    self.door_hint = None
                    self.begin_door_wait(now,resume)
            if self.wait_until:
                gate = next((item for item in packet["gates"] if item["id"]==self.wait_gate), None)
                if now < self.wait_until and not (gate and gate["open"]):
                    return Request(stop=True)
                self.wait_until = 0.
                if gate and not gate["open"]:
                    return mission.fail("Door did not open before the wait limit",now)
                mission.phase_to(self.retries_from,now)
                self.runtime.blocked_since = None
                self.message = f"Transporting {self.pair[0]} to {self.pair[1]}."
                self.publish()
            orders = [self.profile(j) for j in packet["output_pallets"] if j["id"]==self.job_id]
            if mission.phase == "Dispatch":
                self.job_id = self.pair = self.door_hint = None
                mission.job = None
                self.set_mode("ready", now, "Delivery confirmed. Parked at the starting pose. Ready for another task.", "Transport complete")
                self.announce_map(now)
                return Request(stop=True)
            request = mission.step(now,pose,dict(packet,output_pallets=orders),survey,camera,height,still,profile_ready)
            if mission.phase == "Stopped" and mission.detail != self.message:
                self.message = mission.detail
                self.publish()
                print(f"[Operator] {self.message}. Use wait-door to retry or cancel.",flush=True)
            return request
        if self.mode != "mapping":
            return Request(stop=True)
        if not self.map_announced:
            self.announce_map(now)
        if (self.expected and self.station_updated.get(self.expected,-1.) >= self.search_since
                and math.dist(self.stations[self.expected]["position_m"],self.target) <= 5.):
            return self.finish_survey(now,f"Found {self.expected}; the map was updated.")
        if now >= self.deadline:
            return self.finish_survey(now,"Survey time limit reached. The partial map was saved.")
        if self.scan_until is not None:
            if now < self.scan_until:
                return Request(w=.42)
            if self.target is not None:
                result = (f"{self.expected} was not observed in this area." if self.expected
                          else "Requested area surveyed.")
                return self.finish_survey(now, result)
            self.scan_until = None
            if mission.goal is not None:
                self.visited.append(mission.goal)
            mission.phase_to("Surveying",now)
        goal = self.target if self.target is not None else mission.goal
        if goal is None:
            goal = survey.exploration_goal(pose[:2],mission.geometry(None),self.visited)
            if goal is None:
                if not self.initial_scan:
                    self.initial_scan = True
                    self.scan_until = now+16.
                    return Request(stop=True)
                return self.finish_survey(now,"No unvisited reachable frontier. The current map was saved.")
        if self.target is not None and math.dist(pose[:2],goal)<1.4:
            self.scan_until = now+16.
            return Request(stop=True)
        req, done = mission.navigate(now,pose,goal,mission.geometry(None),survey)
        if mission.phase == "Stopped":
            if self.target is None:
                self.visited.append(goal)
                mission.phase_to("Surveying",now)
                return Request(stop=True)
            return self.finish_survey(now,"Requested area could not be reached. The current map was saved.")
        if done:
            self.scan_until = now+16.
        return req
