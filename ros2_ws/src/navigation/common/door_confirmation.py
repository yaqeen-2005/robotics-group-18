"""Confirm a door from repeated occupancy changes in a wall opening."""

from common.cell_attributes import BLOCK_COUNT, CONFIDENCE, DOOR_BELIEF, OBSERVATION_COUNT, SWITCH_COUNT


def confirm_temporal_doors(grid, attributes, candidates, min_samples=6):
    """Return cells with both blocked/free samples and wall context.

    A confirmation labels the place; the current occupancy still decides if
    the robot can pass. Unknown cells never count as supporting wall evidence.
    """
    height, width = len(grid), len(grid[0])
    confirmed = set()
    for x, y in candidates:
        cell = attributes.values[y][x]
        samples = cell[OBSERVATION_COUNT]
        blocked = cell[BLOCK_COUNT]
        if (samples < min_samples or not 0 < blocked < samples
                or cell[SWITCH_COUNT] < 1 or cell[CONFIDENCE] < 0.8):
            continue

        def wall_on_both_sides(dx, dy):
            for sign in (-1, 1):
                if not any(0 <= x + dx * sign * distance < width
                           and 0 <= y + dy * sign * distance < height
                           and grid[y + dy * sign * distance][x + dx * sign * distance] >= 50
                           for distance in range(1, 6)):
                    return False
            return True

        if wall_on_both_sides(0, 1) or wall_on_both_sides(1, 0):
            cell[DOOR_BELIEF] = max(cell[DOOR_BELIEF], 0.7)
            confirmed.add((x, y))
    return confirmed
