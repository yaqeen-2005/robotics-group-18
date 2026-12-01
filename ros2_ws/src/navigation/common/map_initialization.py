"""Create an empty local map before the first sensor observation."""

from common.cell_attributes import CellAttributeMap


def initialize_unknown_map(width, height):
    """Return an unknown occupancy grid and legacy-compatible attributes."""
    if not isinstance(width, int) or not isinstance(height, int) or width <= 0 or height <= 0:
        raise ValueError("map dimensions must be positive integers")
    return ([[-1 for _ in range(width)] for _ in range(height)],
            CellAttributeMap(width, height,
                             [[[0.0, 0.0, 0.0, 0.0] for _ in range(width)]
                              for _ in range(height)]))
