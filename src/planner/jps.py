"""JPS 核心改进点（大纲 §6.2，D4–D5 实现 —— 本文件目前是骨架，勿提前写满）。

实现清单（按大纲）：
1. jump(x, direction)：递归/迭代跳跃，沿直线与对角线方向找跳点。
2. forced neighbour 判定：剪枝时保留“被迫邻居”，这是 JPS 不丢最优性的关键。
3. 自然邻居剪枝：只扩展自然邻居 + forced neighbour，跳过其余邻居。
4. 启发函数与 A* 相同（Octile），评测口径与 A* 完全一致：
   expanded_nodes 同样按“从 open list 弹出的节点数”计数。

验收硬指标（大纲 §9 实验一）：仓库图上扩展节点数较 A* 降低 >= 50%、
耗时降低 >= 40%，且路径长度增幅 <= 2%。达不到先查 bug
（多半是 jump 或 forced neighbour 写错），不要调参数蒙混。
D5 未调通的止损方案：降级为双向 A*（大纲 §12），其余计划不变。
"""


from __future__ import annotations

from src.common.types import PlanResult, Pose
from src.maps.grid_map import GridMap
from src.planner.base import BasePlanner
from src.planner.astar import *

import time
import heapq
import math


def _sign( v: int) -> int:
      if v > 0:
        return 1
      if v < 0:
        return -1
      return 0

class JPSPlanner(BasePlanner):


    def _pruned_directions(self, grid:GridMap, x:tuple, parent:tuple):
        if parent is None:
            return [(1,0),(1,1),(0,1),(-1,0),(-1,1),(-1,-1),(1,-1),(0,-1)]
        r1, c1 = x
        r2, c2 = parent
        dr = _sign(r1 - r2)
        dc = _sign(c1 - c2)   
        d = (dr, dc)

        if dr == 0 or dc ==0:
            dir = [d]
            for fn in _forced_neighbour_cells(grid, x, d):
                dir += [(fn[0]-x[0],fn[1]-x[1]),(fn[0]-x[0]+d[0],fn[1]-x[1]+d[1])]
            return dir
        else:
            return [d, (dr,0), (0,dc)]



    def plan(self, grid: GridMap, start: Pose, goal: Pose) -> PlanResult:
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
        counter = 0
        open_list = [(Octile_Distance(*start_rc, *goal_rc), counter, *start_rc)]
        expanded = 0
        found = False
        while open_list:
            f, _, r, c = heapq.heappop(open_list)
            expanded += 1
        
            if (r,c) == goal_rc:
                found = True
                break
                   
            for (dr, dc) in self._pruned_directions(grid, (r,c), came_from[(r,c)]):
                y = jump(grid, (r,c), dr, dc, goal_rc)
                if y is None:
                    continue
                new_g = g_score[(r,c)] + Octile_Distance(r,c,*y)
                if y not in g_score or new_g < g_score[y]:
                    g_score[y] = new_g
                    came_from[y] = (r, c)
                    counter += 1
                    heapq.heappush(open_list, (new_g + Octile_Distance(*y, *goal_rc), counter, *y))
        if not found:
            return PlanResult(success=False, failure_reason="no_path",
                              expanded_nodes=expanded, planning_time_ms=(time.perf_counter() - t0) * 1000.0,)
        
        jump_point, cur = [], goal_rc
        while cur is not None:
            jump_point.append(cur)
            cur = came_from.get(cur)
        jump_point.reverse()
        world_path = [grid.grid_to_world(r, c) for (r, c) in jump_point]

        total_cells = 0.0
        for (r1, c1), (r2, c2) in zip(jump_point, jump_point[1:]):
           dr = abs(r2 - r1)
           dc = abs(c2 - c1)
           total_cells += max(dr, dc) + (math.sqrt(2) - 1.0) * min(dr, dc)
        path_length_m = total_cells * grid.resolution

        return PlanResult(success=True, path=world_path,
                  expanded_nodes=expanded,
                  planning_time_ms=(time.perf_counter() - t0) * 1000.0,
                  path_length_m=path_length_m)

def _has_forced_neighbour(grid:GridMap, coordinate:tuple, dir:tuple):
    (r,c) = coordinate
    (dr,dc) = dir
    if dr == 0:
        for s in {-1, 1}:
            if grid.is_free(r+s, c, inflated=True) and not grid.is_free(r+s, c-dc, inflated=True):
                return True
    if dc == 0:
        for s in {-1, 1}:
            if grid.is_free(r, c+s, inflated=True) and not grid.is_free(r-dr, c+s, inflated=True):
                return True
    return False

def _forced_neighbour_cells(grid:GridMap, x:tuple, d:tuple):
    (r,c) = x
    (dr,dc) = d
    result = []
    if dr == 0:
        for s in {-1, 1}:
            if grid.is_free(r+s, c, inflated=True) and not grid.is_free(r+s, c-dc, inflated=True):
                result += [(r+s, c)]
    if dc == 0:
        for s in {-1, 1}:
            if grid.is_free(r, c+s, inflated=True) and not grid.is_free(r-dr, c+s, inflated=True):
                result += [(r, c+s)]
    return result

   

def jump(grid:GridMap, current:tuple, dr, dc, goal_rc:tuple):
    cur = current
    while True:
        nxt = (cur[0]+dr, cur[1]+dc)
        if not grid.is_free(*nxt, inflated=True):
           return None
        if dr != 0 and dc != 0: # 只有对角步才需要查
           if not grid.is_free(cur[0] + dr, cur[1], inflated=True) or not grid.is_free(cur[0], cur[1] + dc, inflated=True):
              return None
        cur = nxt
        if cur == goal_rc:
           return cur

        if dr == 0 or dc == 0:
            if _has_forced_neighbour(grid, cur, (dr, dc)):
               return cur
        else:
            if jump(grid, cur, dr, 0, goal_rc) is not None:
               return cur
            if jump(grid, cur, 0, dc, goal_rc) is not None:
               return cur
            