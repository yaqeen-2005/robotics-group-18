"""Prevent repeated blocked frontier approaches in adaptive traffic mode."""
import argparse
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1] / 'controllers' / 'pallet_robot'
CHANGES = {'delivery.py': [('        self.detour = None\n\n    def remember_blockage',
                  '        self.detour = None\n'
                  '        self.frontier_cooldowns = []\n'
                  '\n'
                  '    def remember_blockage'),
                 ('        self.detour = ((x+reach*dx/length,y+reach*dy/length),heading,now+22.)',
                  '        blocked = (x+reach*dx/length,y+reach*dy/length)\n'
                  '        self.detour = (blocked,heading,now+22.)\n'
                  '        # An abandoned frontier is not a completed observation. Remember it\n'
                  '        # separately, in world coordinates, even if we never reached it.\n'
                  '        if self.frontier and self.last_frontier is not None and '
                  "getattr(survey,'traffic',None) is not None:\n"
                  '            # For a camera stop, the map may still call the entire long leg\n'
                  '            # clear. Exclude the nearby attempted approach, not its far end.\n'
                  '            local_reach = max(radius+.6, min(length,1.5))\n'
                  '            blocked = (x+local_reach*dx/length,y+local_reach*dy/length)\n'
                  '            self.detour = (blocked,heading,now+22.)\n'
                  '            frontier = tuple(self.last_frontier)\n'
                  '            self.frontier_cooldowns = [item for item in self.frontier_cooldowns\n'
                  '                if item[2] > now and math.dist(item[0],frontier) >= 2.5]\n'
                  '            self.frontier_cooldowns.append((frontier,blocked,now+60.))\n'
                  "            print(f'[Adaptive traffic] Frontier cooldown: {frontier}, blocked approach "
                  "{blocked}; 60s',flush=True)"),
                 ('        self.detour = None\n        self.visited.clear()',
                  '        self.detour = None\n'
                  '        self.frontier_cooldowns.clear()\n'
                  '        self.visited.clear()'),
                 ('            self.goal = goal\n'
                  '            self.progress_pose = None\n'
                  '        if math.dist(xy,goal)<.15:',
                  '            self.goal = goal\n'
                  '            self.progress_pose = None\n'
                  '            self.frontier_cooldowns.clear()\n'
                  '        self.frontier_cooldowns = [item for item in self.frontier_cooldowns if item[2] > '
                  'now]\n'
                  "        avoidance = {'frontier_avoid': self.frontier_cooldowns} if "
                  'self.frontier_cooldowns else {}\n'
                  '        if math.dist(xy,goal)<.15:'),
                 ('            self.remember_blockage(pose,self.path[0],radius,now,survey)\n'
                  '            self.path.clear()',
                  '            self.remember_blockage(pose,self.path[0],radius,now,survey)\n'
                  "            avoidance = {'frontier_avoid': self.frontier_cooldowns} if "
                  'self.frontier_cooldowns else {}\n'
                  '            self.path.clear()'),
                 ('survey.route(xy,goal,radius,speed=speed,execute=True)',
                  'survey.route(xy,goal,radius,speed=speed,execute=True, **avoidance)'),
                 ('            self.path, direct = survey.route(xy, goal, radius, explore=True, '
                  'visited=self.visited, speed=speed, execute=True, **options)',
                  '            options.update(avoidance)\n'
                  '            self.path, direct = survey.route(xy, goal, radius, explore=True, '
                  'visited=self.visited, speed=speed, execute=True, **options)'),
                 ('            if not self.path:\n                if self.waiting_since is None:',
                  '            if not self.path:\n'
                  '                if self.frontier_cooldowns:\n'
                  '                    # If all alternatives are unavailable, wait safely and retry\n'
                  '                    # as the map updates. Expiry bounds this intentional wait.\n'
                  '                    self.progress_pose,self.progress_time = xy,now\n'
                  '                    self.progress_replanned = False\n'
                  '                    self.waiting_since = None\n'
                  '                    self.retry_at = now+1.\n'
                  "                    self.detail = 'Waiting for blocked frontier cooldown'\n"
                  '                    return Request(stop=True),False\n'
                  '                if self.waiting_since is None:'),
                 ('                if math.dist(xy,self.path[0]) < .025:\n'
                  '                    self.path.clear()',
                  '                if math.dist(xy,self.path[0]) < .025:\n'
                  "                    if self.frontier and getattr(survey,'traffic',None) is not None:\n"
                  '                        self.remember_blockage(pose,self.path[1],radius,now,survey)\n'
                  "                        avoidance = {'frontier_avoid': self.frontier_cooldowns} if "
                  'self.frontier_cooldowns else {}\n'
                  '                    self.path.clear()')],
 'mission_map.py': [('rng=None, speed=.45, execute=False):',
                     'rng=None, speed=.45, execute=False, frontier_avoid=()):'),
                    ('        source, dest = self.cell(start), self.cell(goal)',
                     '        # These exclusions are temporary planning constraints, not occupancy\n'
                     '        # evidence. Keep the current pose available for a safe retreat.\n'
                     '        for _, blocked, _ in frontier_avoid:\n'
                     '            if math.dist(start,blocked) > 1.25:\n'
                     '                yy,xx = np.ogrid[:free.shape[0],:free.shape[1]]\n'
                     '                bx,by = self.cell(blocked)\n'
                     '                free &= ((xx-bx)**2+(yy-by)**2)*self.res**2 > 1.**2\n'
                     '        source, dest = self.cell(start), self.cell(goal)'),
                    ('                distance = remaining[cell[1],cell[0]] if remaining is not None else '
                     'math.dist(xy,goal)',
                     '                if any(math.dist(xy, frontier) < 2.5 or math.dist(xy, blocked) < 2.5\n'
                     '                       for frontier, blocked, _ in frontier_avoid):\n'
                     '                    return math.inf\n'
                     '                distance = remaining[cell[1],cell[0]] if remaining is not None else '
                     'math.dist(xy,goal)'),
                    ('execute=execute,allow_probe=not bool(detour))',
                     'execute=execute,allow_probe=not bool(detour or frontier_avoid))')]}

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='Validate and show changes without writing')
    args = parser.parse_args()
    pending = {}
    for name, edits in CHANGES.items():
        path = ROOT / name
        original = path.read_text(encoding='utf-8')
        result = original
        for old, new in edits:
            if result.count(new) == 1:
                continue
            if result.count(old) != 1:
                raise SystemExit(f'Unexpected {name} near {old!r}; nothing changed. Check that the revisit update is installed.')
            result = result.replace(old, new, 1)
        compile(result, str(path), 'exec')
        if original != result:
            pending[path] = result
    for path, result in pending.items():
        print(('Would update ' if args.check else 'Updating ') + str(path))
        if not args.check:
            newline = '\r\n' if b'\r\n' in path.read_bytes() else '\n'
            with path.open('w', encoding='utf-8', newline=newline) as f:
                f.write(result)
    print(f'{len(pending)} controller files {"ready" if args.check else "updated"}; no world or config changes.')

if __name__ == '__main__':
    main()
