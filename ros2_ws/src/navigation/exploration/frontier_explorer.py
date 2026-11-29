"""Choose simple reachable frontier targets for unknown-map exploration."""

import math

from astar.a_star import plan_path
from common.cell_attributes import CONFIDENCE, DOOR_BELIEF, CellAttributeMap
from exploration.frontier import find_frontiers


class FrontierExplorer:
    def __init__(self, step_size: int = 1, confidence_threshold: float = 0.5,
                 goal_block_wait_ticks: int = 30):
        self.set_step_size(step_size)
        self.set_confidence_threshold(confidence_threshold)
        if goal_block_wait_ticks < 0:
            raise ValueError("goal_block_wait_ticks must not be negative")
        self.goal_block_wait_ticks = goal_block_wait_ticks
        self.grid = None
        self.attributes = None
        self.position = None
        self.position_confidence = None
        self.yaw = None
        self.inspected_barriers = set()
        self.inspection_ticks = 0
        self.inspection_target = None
        self.tracked_goal = None
        self.recent_goal_reachable = 0
        self.goal_path = []

    def set_step_size(self, step_size: int) -> None:
        if step_size < 1:
            raise ValueError("step_size must be at least 1")
        self.step_size = step_size

    def set_confidence_threshold(self, threshold: float) -> None:
        if not 0.0 <= threshold <= 1.0:
            raise ValueError("confidence_threshold must be between 0.0 and 1.0")
        self.confidence_threshold = threshold

    def update_map(
        self, grid: list[list[int]], attributes: CellAttributeMap
    ) -> None:
        if not grid or not grid[0] or any(len(row) != len(grid[0]) for row in grid):
            raise ValueError("grid must be a non-empty rectangle")
        if attributes.width != len(grid[0]) or attributes.height != len(grid):
            raise ValueError("attribute dimensions do not match grid dimensions")
        if self.grid is not None:
            changed = {(x, y) for y, row in enumerate(grid) for x, value in enumerate(row)
                       if value != self.grid[y][x]}
            if changed:
                self.inspected_barriers.difference_update(changed)
        self.grid = grid
        self.attributes = attributes

    def update_position(
        self,
        position: tuple[int, int],
        confidence: float = 1.0,
        yaw: float | None = None,
    ) -> None:
        if not 0.0 <= confidence <= 1.0:
            raise ValueError("position confidence must be between 0.0 and 1.0")
        self.position = position
        self.position_confidence = confidence
        self.yaw = yaw

    def next_move(self, goal: tuple[int, int] | None = None) -> dict | None:
        """Move toward a goal, or explore uncertain map cells if A* cannot reach it."""
        self._check_ready()
        if goal != self.tracked_goal:
            self.tracked_goal = goal
            self.recent_goal_reachable = 0
            self.goal_path = []
        if goal is not None:
            try:
                path = plan_path(self.grid, self.position, goal, self.attributes)
            except ValueError:
                path = []
            if self.position in self.goal_path:
                remaining = self.goal_path[self.goal_path.index(self.position):]
                if (len(remaining) > 1 and
                        all(0 <= self.grid[y][x] < 50 for x, y in remaining[:8])):
                    self.recent_goal_reachable = self.goal_block_wait_ticks
                    return self._move_from_path(remaining, "goal")
            if len(path) > 1:
                # A recently traversable route may be blocked for a few sensor
                # updates by a moving person or a timed gate. Hold position
                # before switching back to frontier search (0.5 s x 30).
                self.recent_goal_reachable = self.goal_block_wait_ticks
                self.goal_path = path
                return self._move_from_path(path, "goal")
            if path:
                return None
            if self.recent_goal_reachable:
                self.recent_goal_reachable -= 1
                return {"target": self.position, "delta": (0, 0),
                        "heading_rad": self.yaw or 0.0, "turn_rad": 0.0,
                        "mode": "wait"}
        move = self.explore()
        return move if move is not None or goal is None else self._inspect_barrier(goal)

    def explore(self) -> dict | None:
        """Move toward the nearest reachable unknown or low-confidence frontier."""
        self._check_ready()
        candidates = self._frontier_candidates()
        candidates.sort(key=self._distance_from_position)
        for candidate in candidates:
            path = plan_path(self.grid, self.position, candidate, self.attributes)
            if len(path) > 1:
                return self._move_from_path(path, "explore")
        return None

    def _move_from_path(self, path: list[tuple[int, int]], mode: str) -> dict:
        target = path[min(self.step_size, len(path) - 1)]
        next_x = path[1][0] - path[0][0]
        next_y = path[1][1] - path[0][1]
        heading = math.atan2(next_y, next_x)
        turn = None
        if self.yaw is not None:
            turn = (heading - self.yaw + math.pi) % (2 * math.pi) - math.pi
        return {
            "delta": (target[0] - self.position[0], target[1] - self.position[1]),
            "target": target,
            "heading_rad": heading,
            "turn_rad": turn,
            "mode": mode,
        }

    def _needs_exploration(self) -> bool:
        for y, row in enumerate(self.grid):
            for x, cell in enumerate(row):
                confidence = self.attributes.values[y][x][CONFIDENCE]
                if cell == -1 or confidence < self.confidence_threshold:
                    return True
        return False

    def _frontier_candidates(self) -> list[tuple[int, int]]:
        candidates = find_frontiers(
            self.grid, self.attributes, self.confidence_threshold
        )
        return [point for point in candidates if point != self.position]

    def _distance_from_position(self, point: tuple[int, int]) -> int:
        return abs(point[0] - self.position[0]) + abs(point[1] - self.position[1])

    def _check_ready(self) -> None:
        if self.grid is None or self.attributes is None or self.position is None:
            raise ValueError("map and current position must be updated first")

    def _inspect_barrier(self, goal):
        """Revisit plausible closed passages once; never plan through a blocked cell."""
        height, width = len(self.grid), len(self.grid[0])
        options = []
        for y in range(1, height - 1):
            for x in range(1, width - 1):
                if self.grid[y][x] < 50 or (x, y) in self.inspected_barriers:
                    continue
                cell = self.attributes.values[y][x]
                if len(cell) > DOOR_BELIEF and cell[DOOR_BELIEF] >= 0.6:
                    continue
                for a, b in (((x - 1, y), (x + 1, y)),
                             ((x, y - 1), (x, y + 1))):
                    for near, far in ((a, b), (b, a)):
                        if (0 <= self.grid[near[1]][near[0]] < 50
                                and self.grid[far[1]][far[0]] < 50):
                            options.append((x, y, near))
        options.sort(key=lambda item: (abs(item[0] - goal[0]) + abs(item[1] - goal[1]),
                                       abs(item[2][0] - self.position[0]) +
                                       abs(item[2][1] - self.position[1])))
        for x, y, vantage in options:
            path = plan_path(self.grid, self.position, vantage, self.attributes)
            if len(path) > 1:
                self.inspection_target = (x, y)
                self.inspection_ticks = 0
                return self._move_from_path(path, "inspect")
            if path:
                if self.inspection_target != (x, y):
                    self.inspection_target = (x, y)
                    self.inspection_ticks = 0
                self.inspection_ticks += 1
                if self.inspection_ticks < 6:
                    return {"target": self.position, "delta": (0, 0),
                            "heading_rad": self.yaw or 0.0, "turn_rad": 0.0,
                            "mode": "inspect"}
                self.inspected_barriers.add((x, y))
                self.inspection_target = None
                self.inspection_ticks = 0
        return None
