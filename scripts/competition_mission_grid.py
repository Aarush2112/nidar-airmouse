#!/usr/bin/env python3
"""Independent 15x15 competition mission grid, BFS explorer, survivor tagger, and scorer.

Safety:
- Pure planning/scoring module; zero MAVROS/PX4 publishers or flight-control commands.
- Operates independently of camera availability (LiDAR-first, vision-assisted).
"""

from collections import deque
from dataclasses import dataclass
import math


ARENA_GRID_SIZE = 15


@dataclass(frozen=True)
class SurvivorTag:
    cell: tuple[int, int]
    world_xy_m: tuple[float, float]
    confidence: float
    source: str


class CompetitionArenaGrid:
    """15x15 competition arena (1.0 m cells) with world<->grid transforms, BFS planning, and scoring."""

    def __init__(
        self,
        size: int = ARENA_GRID_SIZE,
        cell_size_m: float = 1.0,
        origin_x_m: float = 0.0,
        origin_y_m: float = 0.0,
    ):
        if size <= 0 or cell_size_m <= 0.0:
            raise ValueError("size and cell_size_m must be positive")
        self.size = size
        self.cell_size_m = cell_size_m
        self.origin_x_m = origin_x_m
        self.origin_y_m = origin_y_m

        # Edge walls: v_wall[i][j] between (i-1,j) & (i,j); h_wall[i][j] between (i,j-1) & (i,j)
        # Values: -1 unknown, 0 open, 1 wall
        self.v_wall = [[-1 for _ in range(size)] for _ in range(size + 1)]
        self.h_wall = [[-1 for _ in range(size + 1)] for _ in range(size)]
        for k in range(size):
            self.v_wall[0][k] = 1
            self.v_wall[size][k] = 1
            self.h_wall[k][0] = 1
            self.h_wall[k][size] = 1
        self.visited = [[False for _ in range(size)] for _ in range(size)]
        self.survivors: dict[tuple[int, int], SurvivorTag] = {}

    def world_to_grid(self, x_m: float, y_m: float) -> tuple[int, int] | None:
        i = int(math.floor((x_m - self.origin_x_m) / self.cell_size_m))
        j = int(math.floor((y_m - self.origin_y_m) / self.cell_size_m))
        if 0 <= i < self.size and 0 <= j < self.size:
            return i, j
        return None

    def grid_to_world(self, i: int, j: int) -> tuple[float, float]:
        if not (0 <= i < self.size and 0 <= j < self.size):
            raise ValueError(f"cell {(i, j)} out of 0..{self.size - 1}")
        return (
            round(self.origin_x_m + (i + 0.5) * self.cell_size_m, 4),
            round(self.origin_y_m + (j + 0.5) * self.cell_size_m, 4),
        )

    def mark_visited(self, cell: tuple[int, int]) -> None:
        i, j = cell
        if 0 <= i < self.size and 0 <= j < self.size:
            self.visited[i][j] = True

    def set_edge(self, kind: str, i: int, j: int, state: int) -> None:
        if kind == "v" and 0 <= i <= self.size and 0 <= j < self.size:
            self.v_wall[i][j] = state
        elif kind == "h" and 0 <= i < self.size and 0 <= j <= self.size:
            self.h_wall[i][j] = state

    def passable(self, a: tuple[int, int], b: tuple[int, int]) -> bool:
        i0, j0 = a
        i1, j1 = b
        if not (0 <= i1 < self.size and 0 <= j1 < self.size):
            return False
        if abs(i1 - i0) + abs(j1 - j0) != 1:
            return False
        if j0 == j1:
            return self.v_wall[max(i0, i1)][j0] == 0
        return self.h_wall[i0][max(j0, j1)] == 0

    def bfs_path(self, start: tuple[int, int], goal: tuple[int, int]) -> list[tuple[int, int]] | None:
        if start == goal:
            return [start]
        q = deque([start])
        parent: dict[tuple[int, int], tuple[int, int] | None] = {start: None}
        while q:
            cur = q.popleft()
            for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                nxt = (cur[0] + di, cur[1] + dj)
                if nxt not in parent and self.passable(cur, nxt):
                    parent[nxt] = cur
                    if nxt == goal:
                        path = [nxt]
                        while parent[path[-1]] is not None:
                            path.append(parent[path[-1]])
                        path.reverse()
                        return path
                    q.append(nxt)
        return None

    def select_next_frontier_cell(self, start: tuple[int, int]) -> list[tuple[int, int]] | None:
        """BFS shortest path from start to nearest passable unvisited cell."""
        q = deque([start])
        parent: dict[tuple[int, int], tuple[int, int] | None] = {start: None}
        while q:
            cur = q.popleft()
            if not self.visited[cur[0]][cur[1]]:
                path = [cur]
                while parent[path[-1]] is not None:
                    path.append(parent[path[-1]])
                path.reverse()
                return path
            for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                nxt = (cur[0] + di, cur[1] + dj)
                if nxt not in parent and self.passable(cur, nxt):
                    parent[nxt] = cur
                    q.append(nxt)
        return None

    def plan_return_to_entry(
        self, current: tuple[int, int], entry: tuple[int, int] = (0, 0)
    ) -> list[tuple[int, int]] | None:
        return self.bfs_path(current, entry)

    def tag_survivor_world(
        self, x_m: float, y_m: float, *, confidence: float = 0.9, source: str = "vision_observation"
    ) -> SurvivorTag | None:
        cell = self.world_to_grid(x_m, y_m)
        if cell is None or confidence < 0.5:
            return None
        prev = self.survivors.get(cell)
        if prev is None or confidence > prev.confidence:
            self.survivors[cell] = SurvivorTag(cell, (round(x_m, 3), round(y_m, 3)), round(confidence, 3), source)
        return self.survivors[cell]

    def ingest_occupancy_grid(self, data: list[int], width: int, height: int, resolution: float) -> int:
        """Project continuous SLAM OccupancyGrid (-1 unknown, 0 free, 100 occ) onto 15x15 cells."""
        if len(data) != width * height or resolution <= 0:
            raise ValueError("Invalid occupancy grid")
        marked = 0
        for row in range(height):
            for col in range(width):
                val = data[row * width + col]
                if val == 0:
                    cell = self.world_to_grid((col + 0.5) * resolution, (row + 0.5) * resolution)
                    if cell is not None and not self.visited[cell[0]][cell[1]]:
                        self.visited[cell[0]][cell[1]] = True
                        marked += 1
        return marked

    def render_semantic_ascii(self, drone_cell: tuple[int, int] | None = None, entry_cell: tuple[int, int] = (0, 0)) -> str:
        rows = []
        for j in range(self.size - 1, -1, -1):
            chars = []
            for i in range(self.size):
                c = (i, j)
                if drone_cell == c:
                    chars.append("D")
                elif c in self.survivors:
                    chars.append("S")
                elif c == entry_cell:
                    chars.append("E")
                elif self.visited[i][j]:
                    chars.append(".")
                else:
                    chars.append("?")
            rows.append(" ".join(chars))
        return "\n".join(rows)

    def score_mission(
        self,
        *,
        gt_v_wall: list[list[int]],
        gt_h_wall: list[list[int]],
        gt_survivors: set[tuple[int, int]],
        mission_time_s: float,
        exited: bool,
        wall_contacts: int = 0,
    ) -> dict:
        correct_cells = 0
        for i in range(self.size):
            for j in range(self.size):
                if (
                    self.v_wall[i][j] == gt_v_wall[i][j]
                    and self.v_wall[i + 1][j] == gt_v_wall[i + 1][j]
                    and self.h_wall[i][j] == gt_h_wall[i][j]
                    and self.h_wall[i][j + 1] == gt_h_wall[i][j + 1]
                ):
                    correct_cells += 1
        found = set(self.survivors.keys())
        matched = found & gt_survivors
        false_tags = found - gt_survivors
        pts = {
            "survivor_detection_localisation": 40 * len(matched),
            "grid_mapping_accuracy": round(220.0 * correct_cells / (self.size * self.size), 1),
            "gcs_display": 50,
            "autonomous_exit": 50 if exited else 0,
            "fast_completion_bonus": 25 if exited and mission_time_s <= 900.0 else 0,
            "safe_completion": 15 if exited and wall_contacts == 0 else 0,
        }
        pts["total_of_600"] = round(sum(pts.values()), 1)
        return {
            "survivors_correct": len(matched),
            "false_tags": len(false_tags),
            "map_cells_correct": correct_cells,
            "map_cells_total": self.size * self.size,
            "exited": bool(exited),
            "wall_contacts": int(wall_contacts),
            "points": pts,
        }
