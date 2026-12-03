"""Offline demonstration: injected traversal samples, not Webots trial results."""
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.extend(map(str,(ROOT/'controllers/pallet_robot',ROOT.parent/'ros2_ws/src/navigation')))
from adaptive_traffic import TrafficDelayMap, plan_with_delays


def main():
    grid = [[100]*9 for _ in range(5)]
    for x in range(9):
        grid[1][x] = grid[4][x] = 0
    for y in range(1,5):
        grid[y][0] = grid[y][8] = 0
    start,goal = (0,1),(8,1)
    model = TrafficDelayMap(window=4)
    speed = .45

    def report(label):
        path = plan_with_delays(grid,start,goal,model,speed=speed)
        delay = sum(model.delay(c) for c in path[1:])
        length = len(path)-1
        print(f'\n{label}: {"long" if (4,4) in path else "short"} route, {length} m; '
              f'estimated driving + delay {length/speed+delay:.1f} s')
        print('Short-route traffic tile:', model.stats((4,1)))
        for y,row in enumerate(grid):
            print(''.join('S' if (x,y)==start else 'G' if (x,y)==goal else
                          '*' if (x,y) in path else '#' if v==100 else '.'
                          for x,v in enumerate(row)))

    print('Offline experiment: manually injected traffic samples; no physical simulation.')
    report('Before learning')
    for _ in range(2):
        model.record((4,1),30.)
    report('After two delayed traversals')
    for _ in range(4):
        model.record((4,1),0.)
    report('After four new clear traversals (injected revisit samples)')


if __name__=='__main__':
    main()
