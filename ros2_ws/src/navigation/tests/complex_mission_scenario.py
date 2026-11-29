"""Large warehouse with multiple doors, moving people, and delivery stops."""

WIDTH, HEIGHT = 82, 40
START = (4, 19)
DELIVERIES = [(33, 22), (54, 29), (74, 18), (8, 29)]
WALLS = (22, 43, 64)
DOOR_BANDS = {
    22: {'upper': range(6, 14), 'middle': range(16, 24), 'lower': range(25, 33)},
    43: {'upper': range(6, 14), 'lower': range(25, 33)},
    64: {'upper': range(6, 14), 'middle': range(16, 24), 'lower': range(25, 33)},
}


def build_complex_mission():
    truth = [[0] * WIDTH for _ in range(HEIGHT)]
    for y in range(HEIGHT):
        for x in range(WIDTH):
            if x in (0, WIDTH - 1) or y in (0, HEIGHT - 1):
                truth[y][x] = 100
            elif x in WALLS and not any(y in band for band in DOOR_BANDS[x].values()):
                truth[y][x] = 100
    for left, right, top, bottom in ((8, 15, 5, 7), (27, 36, 18, 20),
                                    (49, 57, 4, 6), (70, 77, 20, 22),
                                    (8, 15, 34, 36), (49, 57, 34, 36)):
        for y in range(top, bottom):
            for x in range(left, right):
                truth[y][x] = 100
    doors = {(wall, side): {(wall, y) for y in band}
             for wall in WALLS for side, band in DOOR_BANDS[wall].items()}

    def people(tick):
        return ((18, 29 + (tick // 14) % 2),
                (39, 18 + (tick // 11) % 2),
                (59, 11 + (tick // 16) % 2),
                (69, 28 + (tick // 13) % 2))

    def closed(tick):
        return (doors[(22, 'upper')] if 28 <= tick < 45 or 63 <= tick < 75 else set()) | (
            doors[(43, 'lower')] if 110 <= tick < 128 or 150 <= tick < 159 else set()) | (
            doors[(64, 'upper')] if 205 <= tick < 224 or 245 <= tick < 254 else set()) | (
            doors[(22, 'middle')] if 80 <= tick < 94 or 180 <= tick < 194 else set()) | (
            doors[(64, 'middle')] if 230 <= tick < 245 or 300 <= tick < 315 else set())

    scenario = {'truth': truth, 'start': START, 'goal': DELIVERIES[-1],
                'people': people, 'closed': closed, 'cell_metres': 0.5,
                'name': 'complex-mission', 'doors': doors}
    mission = [{'kind': 'explore', 'max_ticks': 240,
                'known_cells': int(0.90 * WIDTH * HEIGHT)}] + [
        {'kind': 'delivery', 'goal': goal} for goal in DELIVERIES]
    return scenario, mission
