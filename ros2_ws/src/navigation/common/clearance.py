"""Shared axle-centred cargo outline and segment checks for both navigation backends."""
import math

# Maximum length and width across the long and wide catalogue pallets.
FIXED_DECK = (1.8, 1.8)


def cargo_footprint(deck_size=None):
    length, width = (0, 0) if deck_size is None else deck_size[:2]
    front, rear = max(.56, length / 2), -max(.52, length / 2)
    half = max(.47, width / 2)
    return [(front, half), (front, -half), (rear, -half), (rear, half)]


def clearance_radius(deck_size=None):
    return max(math.hypot(*corner) for corner in cargo_footprint(deck_size)) + .05


def segment_clear(free, a, b):
    """Supercover between grid centres. At a corner, require both side cells."""
    x, y = a
    nx, ny = abs(b[0] - x), abs(b[1] - y)
    sx, sy = (1 if b[0] > x else -1), (1 if b[1] > y else -1)
    h, w = free.shape
    if not (0 <= x < w and 0 <= y < h and 0 <= b[0] < w and 0 <= b[1] < h and free[y, x]):
        return False
    i = j = 0
    while i < nx or j < ny:
        decision = (1 + 2*i)*ny - (1 + 2*j)*nx
        if decision == 0 and not (free[y, x+sx] and free[y+sy, x]):
            return False
        if decision <= 0:
            x += sx
            i += 1
        if decision >= 0:
            y += sy
            j += 1
        if not free[y, x]:
            return False
    return True


def shortcut(cells, free):
    """Sirui's farthest visible waypoint rule, with one hard swept radius throughout."""
    out = [cells[0]]
    start = 0
    while start < len(cells) - 1:
        end = len(cells) - 1
        while end > start + 1 and not segment_clear(free, cells[start], cells[end]):
            end -= 1
        out.append(cells[end])
        start = end
    return out
