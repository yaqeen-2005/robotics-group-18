"""Rasterise a crop of the Webots final warehouse for sensor-mock evaluation.

Only the mock sensor owns this truth map. Navigation starts with an unknown map.
"""

import sys
from pathlib import Path

WEBOTS_CONTROLLER = Path(__file__).resolve().parents[4] / 'webots/controllers/final_warehouse'
sys.path.insert(0, str(WEBOTS_CONTROLLER))
from layout import CFG, fixtures, gate_rect, gates  # noqa: E402

MIN_X, MAX_X = -36, 20
MIN_Y, MAX_Y = -23, 22
CELL_METRES = 1.0


def cell(point):
    return round(point[0] - MIN_X), round(point[1] - MIN_Y)


def rasterise(objects):
    width, height = MAX_X - MIN_X + 1, MAX_Y - MIN_Y + 1
    grid = [[0] * width for _ in range(height)]
    for y in range(height):
        for x in range(width):
            if x in (0, width - 1) or y in (0, height - 1):
                grid[y][x] = 100
            elif any(item.distance((x + MIN_X, y + MIN_Y)) <= 0.45 for item in objects):
                grid[y][x] = 100
    return grid


def build_webots_scenario():
    truth = rasterise(fixtures())
    gate_cells = {gate['id']: {(x, y) for y, row in enumerate(rasterise([gate_rect(gate)]))
                                for x, value in enumerate(row)
                                if value >= 50 and 0 < x < len(row) - 1 and 0 < y < len(truth) - 1}
                  for gate in gates() if gate['id'] in ('G01', 'G02')}
    workers = [person for person in CFG['people']
               if MIN_X + 1 < person['start'][0] < MAX_X - 1
               and MIN_Y + 1 < person['start'][1] < MAX_Y - 1]

    def people_at(tick):
        positions = []
        for person in workers:
            base_x, base_y = person['start']
            zone = person['zone']
            shift = ((tick // 12) % 5) - 2
            x = min(zone[1], max(zone[0], base_x + shift))
            positions.append(cell((x, base_y)))
        return tuple(positions)

    def closed_at(tick):
        return (gate_cells['G01'] if 20 <= tick < 32 or 44 <= tick < 51 else set()) | (
            gate_cells['G02'] if 55 <= tick < 67 else set())

    return {'truth': truth, 'start': cell((-31, -3)), 'goal': cell((8, 5)),
            'people': people_at, 'closed': closed_at,
            'cell_metres': CELL_METRES, 'name': 'webots-layout'}
