"""Keep failed frontier approaches excluded for a travel leg."""
import argparse
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1] / 'controllers' / 'pallet_robot'
CHANGES = {'delivery.py': [('        self.frontier_cooldowns = []\n',
                  '        self.frontier_cooldowns = []\n        self.frontier_leg_key = None\n'),
                 ('    def route_avoidance(self):\n',
                  '    def persistent_frontiers(self, survey):\n'
                  '        return (getattr(survey, "traffic", None) is not None\n'
                  '                and self.phase in ("Travel to pickup", "Travel to delivery", "Return to '
                  'parking"))\n'
                  '\n'
                  '    def route_avoidance(self):\n'),
                 ('            self.frontier_cooldowns.clear()\n'
                  "            print(f'[Adaptive traffic] Traffic route exclusion:",
                  '            # Keep other failed frontiers; a new pedestrian must not erase them.\n'
                  '            if self.frontier and self.last_frontier is not None:\n'
                  '                self.remember_frontier(pose, target, radius, now, survey)\n'
                  "            print(f'[Adaptive traffic] Traffic route exclusion:"),
                 ('            # For a camera stop, the map may still call the entire long leg\n'
                  '            # clear. Exclude the nearby attempted approach, not its far end.\n'
                  '            local_reach = max(radius+.6, min(length,1.5))\n'
                  '            blocked = (x+local_reach*dx/length,y+local_reach*dy/length)\n'
                  '            self.detour = (blocked,heading,now+22.)\n'
                  '            frontier = tuple(self.last_frontier)\n'
                  '            self.frontier_cooldowns = [item for item in self.frontier_cooldowns\n'
                  '                if item[2] > now and math.dist(item[0],frontier) >= 2.5]\n'
                  '            self.frontier_cooldowns.append((frontier,blocked,now+60.))\n'
                  "            print(f'[Adaptive traffic] Frontier cooldown: {frontier}, blocked approach "
                  "{blocked}; 60s',flush=True)\n",
                  '            self.remember_frontier(pose, target, radius, now, survey)\n'
                  '\n'
                  '    def remember_frontier(self, pose, target, radius, now, survey):\n'
                  '        x,y = pose[:2]\n'
                  '        dx,dy = target[0]-x,target[1]-y\n'
                  '        length = math.hypot(dx,dy)\n'
                  '        if length < .01 or self.last_frontier is None:\n'
                  '            return\n'
                  '        heading = math.atan2(dy,dx)\n'
                  '        # Place the exclusion ahead of the chassis; the mask permits outward retreat.\n'
                  '        reach = max(radius+.6, min(length,1.5))\n'
                  '        blocked = (x+reach*dx/length,y+reach*dy/length)\n'
                  '        frontier = tuple(self.last_frontier)\n'
                  '        persistent = self.persistent_frontiers(survey)\n'
                  '        if persistent:\n'
                  '            key = self.traffic_leg()\n'
                  '            if self.frontier_leg_key != key:\n'
                  '                self.frontier_cooldowns.clear()\n'
                  '                self.frontier_leg_key = key\n'
                  '            # Avoid every failed approach, not just the most recent one. Merge\n'
                  '            # only genuinely overlapping target AND approach locations.\n'
                  '            if not any(math.dist(frontier,f)<1. and math.dist(blocked,b)<1.\n'
                  '                       for f,b,_ in self.frontier_cooldowns):\n'
                  '                self.frontier_cooldowns.append((frontier,blocked,now+120.))\n'
                  "                print(f'[Adaptive traffic] Frontier committed exclusion: {frontier}, "
                  "approach {blocked}; leg={key}',flush=True)\n"
                  '            self.detour = None\n'
                  '        else:\n'
                  '            self.detour = (blocked,heading,now+22.)\n'
                  '            self.frontier_cooldowns = [item for item in self.frontier_cooldowns\n'
                  '                if item[2] > now and math.dist(item[0],frontier) >= 2.5]\n'
                  '            self.frontier_cooldowns.append((frontier,blocked,now+60.))\n'
                  "            print(f'[Adaptive traffic] Frontier cooldown: {frontier}, blocked approach "
                  "{blocked}; 60s',flush=True)\n"),
                 ('        self.detour = None\n'
                  '        self.frontier_cooldowns.clear()\n'
                  '        self.visited.clear()\n',
                  '        self.detour = None\n'
                  "        if phase != 'Stopped' and self.traffic_leg() != self.frontier_leg_key:\n"
                  '            self.frontier_cooldowns.clear()\n'
                  '            self.frontier_leg_key = None\n'
                  '        self.visited.clear()\n'),
                 ('            self.progress_pose = None\n'
                  '            self.frontier_cooldowns.clear()\n'
                  '        self.frontier_cooldowns = [item for item in self.frontier_cooldowns if item[2] > '
                  'now]\n',
                  '            self.progress_pose = None\n'
                  '            if self.traffic_leg() != self.frontier_leg_key:\n'
                  '                self.frontier_cooldowns.clear()\n'
                  '        persistent = self.persistent_frontiers(survey)\n'
                  '        if persistent and self.frontier_leg_key != self.traffic_leg():\n'
                  '            self.frontier_cooldowns.clear()\n'
                  '            self.frontier_leg_key = self.traffic_leg()\n'
                  '        if not persistent:\n'
                  '            self.frontier_cooldowns = [item for item in self.frontier_cooldowns if '
                  'item[2] > now]\n'),
                 ('        if self.traffic_avoid and not self.path:\n',
                  '        if (self.traffic_avoid or (persistent and self.frontier_cooldowns)) and not '
                  'self.path:\n'),
                 ('                self.invalidate()\n                self.progress_replanned = True\n',
                  '                if persistent and self.frontier and self.path:\n'
                  '                    self.remember_frontier(pose,self.path[0],radius,now,survey)\n'
                  '                    avoidance = self.route_avoidance()\n'
                  '                    self.progress_pose,self.progress_time = xy,now\n'
                  '                self.invalidate()\n'
                  '                self.progress_replanned = True\n'),
                 ("                    self.detail = 'Waiting for blocked frontier cooldown'\n"
                  '                    return Request(stop=True),False\n',
                  '                    if persistent:\n'
                  '                        oldest = min(self.frontier_cooldowns,key=lambda item:item[2])\n'
                  '                        if now >= oldest[2]:\n'
                  '                            self.frontier_cooldowns.remove(oldest)\n'
                  "                            print(f'[Adaptive traffic] No reachable alternative frontier; "
                  "retry permitted: {oldest[0]}',flush=True)\n"
                  "                        self.detail = 'Waiting for safe alternative frontier'\n"
                  '                    else:\n'
                  "                        self.detail = 'Waiting for blocked frontier cooldown'\n"
                  '                    return Request(stop=True),False\n')],
 'mission_map.py': [('    def frontier_distances(self, dest, radius):',
                     '    def frontier_distances(self, dest, radius, excluded=None):'),
                    ('        if not free[dest[1],dest[0]]:\n',
                     '        if excluded is not None:\n'
                     '            free &= ~excluded\n'
                     '        if not free[dest[1],dest[0]]:\n'),
                    ('        for _, blocked, _ in frontier_avoid:\n'
                     '            if math.dist(start,blocked) > 1.25:\n'
                     '                yy,xx = np.ogrid[:free.shape[0],:free.shape[1]]\n'
                     '                bx,by = self.cell(blocked)\n'
                     '                free &= ((xx-bx)**2+(yy-by)**2)*self.res**2 > 1.**2\n',
                     '        # Use the same exclusion geometry for both kinds of failed approach.\n'
                     '        # The full disks also constrain optimistic frontier-to-goal estimates.\n'
                     '        excluded = np.zeros(free.shape, dtype=bool)\n'
                     '        avoid_regions = [(block, 0., max(2.,radius+.8)) for _,block,_ in '
                     'frontier_avoid]\n'
                     '        avoid_regions += [(block, heading, max(2.,radius+.8)) for block,heading,_ in '
                     'traffic_avoid]\n'),
                    ('        if traffic_avoid:\n'
                     '            yy,xx = np.ogrid[:free.shape[0],:free.shape[1]]\n'
                     '            wx = (xx+self.origin[0]+.5)*self.res\n'
                     '            wy = (yy+self.origin[1]+.5)*self.res\n'
                     '            extent = max(2., radius+.8) + self.res/math.sqrt(2)\n'
                     '            for (bx,by), heading, _ in traffic_avoid:\n',
                     '        if avoid_regions:\n'
                     '            yy,xx = np.ogrid[:free.shape[0],:free.shape[1]]\n'
                     '            wx = (xx+self.origin[0]+.5)*self.res\n'
                     '            wy = (yy+self.origin[1]+.5)*self.res\n'
                     '            for (bx,by), heading, extent in avoid_regions:\n'
                     '                extent += self.res/math.sqrt(2)\n'),
                    ('                blocked = (wx-bx)**2+(wy-by)**2 <= extent**2\n'
                     '                if distance',
                     '                blocked = (wx-bx)**2+(wy-by)**2 <= extent**2\n'
                     '                excluded |= blocked\n'
                     '                if distance'),
                    ('            remaining = self.frontier_distances(dest,radius)\n',
                     '            remaining = self.frontier_distances(dest,radius,excluded=excluded if '
                     'avoid_regions else None)\n'),
                    ('            observed = self.raw == 0\n'
                     '            candidates = {(x,y) for x,y,tx,ty in '
                     'zip(xs[keep],ys[keep],fx[keep],fy[keep])\n'
                     '                          if segment_clear(observed,(x,y),(tx,ty))}\n',
                     '            observed = (self.raw == 0) & ~excluded\n'
                     '            candidates = {(x,y) for x,y,tx,ty in '
                     'zip(xs[keep],ys[keep],fx[keep],fy[keep])\n'
                     '                          if not excluded[ty,tx] and '
                     'segment_clear(observed,(x,y),(tx,ty))}\n')]}

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='Validate without writing')
    args = parser.parse_args()
    pending = {}
    for name, changes in CHANGES.items():
        path = ROOT / name
        original = path.read_text(encoding='utf-8')
        result = original
        for old, new, *counts in changes:
            count = counts[0] if counts else 1
            if result.count(new) == count:
                continue
            if result.count(old) != count:
                raise SystemExit(f'Unexpected {name} near {old!r}; no files changed. Ensure the previous traffic route commitment update is installed.')
            result = result.replace(old, new)
        compile(result, str(path), 'exec')
        if original != result:
            pending[path] = result
    for path, result in pending.items():
        print(('Would update ' if args.check else 'Updating ') + str(path))
        if not args.check:
            newline = '\r\n' if b'\r\n' in path.read_bytes() else '\n'
            with path.open('w', encoding='utf-8', newline=newline) as handle:
                handle.write(result)
    print(f'{len(pending)} files {"ready" if args.check else "updated"}; no world or config changes.')

if __name__ == '__main__':
    main()
