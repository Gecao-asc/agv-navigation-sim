from __future__ import annotations

import heapq
import math
import time

from src.common.types import PlanResult, Pose
from src.maps.grid_map import GridMap
from src.planner.base import BasePlanner

SQRT2 = math.sqrt(2)


def Octile_Distance(x1:float, y1:float, x2:float, y2:float):
    dx = abs(x1-x2)
    dy = abs(y1-y2)
    d = (SQRT2 - 1)*min(dx, dy) + max(dx, dy)
    return d

NEIGHBORS = [
    (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
    (-1, -1, SQRT2), (-1, 1, SQRT2), (1, -1, SQRT2), (1, 1, SQRT2)
]

class AStarPlanner(BasePlanner):
    def plan(self, grid:GridMap, start:Pose, goal:Pose):
        t0 = time.perf_counter()
        start_rc = grid.world_to_grid(start.x, start.y)   # (2.0, 10.0) → (40, 8)
        goal_rc = grid.world_to_grid(goal.x, goal.y)      # (23.0, 10.0) → (40, 92)
        if not grid.is_free(*start_rc, inflated=True):
            return PlanResult(success=False, failure_reason="start_blocked",
                              planning_time_ms=(time.perf_counter() - t0) * 1000.0)
        if not grid.is_free(*goal_rc, inflated=True):
            return PlanResult(success=False, failure_reason="goal_blocked",
                              planning_time_ms=(time.perf_counter() - t0) * 1000.0)
        if start_rc == goal_rc:
            return PlanResult(success=True, path = [grid.grid_to_world(*start_rc)],
                              planning_time_ms=(time.perf_counter() - t0) * 1000.0,
                              path_length_m=0.0)
        came_from = {start_rc: None}
        g_score = {start_rc: 0.0}
        open_list = [(Octile_Distance(*start_rc, *goal_rc), 0, *start_rc)]
        visited = set()
        counter = 0
        expanded = 0
        found = False
        while open_list:
           f, _, r, c = heapq.heappop(open_list)
           expanded += 1
           if (r,c) in visited:                    # 重复入队的旧条目，跳过
              continue
           visited.add((r, c))

           if (r,c) == goal_rc:
              found = True
              break
           
           for dr, dc, dis in NEIGHBORS:
              nxt = (r+dr, c+dc)
              if not grid.is_free(*nxt, inflated=True):
                 continue
              if dr != 0 and dc != 0:
                 if not grid.is_free(r + dr, c, inflated=True) or not grid.is_free(r, c + dc, inflated=True):
                    continue
              new_g = g_score[r,c] + dis
              if nxt not in g_score or new_g < g_score[nxt]:
                 g_score[nxt] = new_g
                 came_from[nxt] = (r, c)
                 counter += 1
                 heapq.heappush(open_list, (new_g + Octile_Distance(*nxt, *goal_rc), counter, *nxt))
        if not found:
            return PlanResult(success=False, failure_reason="no_path",
                      expanded_nodes=expanded, planning_time_ms=(time.perf_counter() - t0) * 1000.0,)

        path, cur = [], goal_rc
        while cur is not None:
           path.append(cur)
           cur = came_from.get(cur)
        path.reverse()
        world_path = [grid.grid_to_world(r, c) for (r, c) in path]
        return PlanResult(success=True, path=world_path, planning_time_ms=(time.perf_counter() - t0) * 1000.0,
                          expanded_nodes=expanded, path_length_m=sum(math.hypot(x2 - x1, y2 - y1)
                    for (x1, y1), (x2, y2) in zip(world_path, world_path[1:])))      