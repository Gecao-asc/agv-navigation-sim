"""test_astar：空图最优长度、无解返回 no_path、路径不穿障、对角不穿墙角（大纲 §11）。"""

import math

import numpy as np

from src.common.types import Pose
from src.maps.grid_map import GridMap
from src.maps.warehouse import GOAL, START, build_warehouse_map
from src.planner.astar import AStarPlanner


def _empty_map(rows=20, cols=20):
    return GridMap(np.zeros((rows, cols), dtype=np.int8), resolution=1.0,
                   inflation_radius_m=0.0)


def test_empty_map_straight_line_optimal():
    grid = _empty_map()
    result = AStarPlanner().plan(grid, Pose(0.5, 0.5), Pose(19.5, 0.5))
    assert result.success
    # 沿 x 轴 19m 直线：19 格，每格 1m
    assert abs(result.path_length_m - 19.0) < 1e-6
    assert result.expanded_nodes > 0
    assert result.planning_time_ms >= 0


def test_empty_map_diagonal_optimal():
    grid = _empty_map()
    result = AStarPlanner().plan(grid, Pose(0.5, 0.5), Pose(19.5, 19.5))
    assert result.success
    assert abs(result.path_length_m - 19 * math.sqrt(2)) < 1e-6


def test_no_path_returns_failure_reason():
    grid = _empty_map()
    grid.grid[10, :] = 1  # 横墙隔断，无缺口
    grid.inflated = grid._inflate()
    result = AStarPlanner().plan(grid, Pose(0.5, 0.5), Pose(19.5, 19.5))
    assert not result.success
    assert result.failure_reason == "no_path"
    assert result.path == []


def test_start_or_goal_blocked():
    grid = _empty_map()
    grid.grid[0, 0] = 1
    grid.inflated = grid._inflate()
    assert AStarPlanner().plan(grid, Pose(0.5, 19.5), Pose(19.5, 19.5)).failure_reason == "start_blocked"
    assert AStarPlanner().plan(grid, Pose(0.5, 0.5), Pose(0.5, 19.5)).failure_reason == "goal_blocked"


def test_path_does_not_cross_obstacle():
    grid = _empty_map()
    grid.grid[5:15, 10] = 1  # 竖墙，上下留缺口
    grid.inflated = grid._inflate()
    result = AStarPlanner().plan(grid, Pose(0.5, 9.5), Pose(19.5, 9.5))
    assert result.success
    for x, y in result.path:
        assert grid.is_free_world(x, y, inflated=True)


def test_diagonal_does_not_cut_corner():
    # 障碍在 (row=10, col=10)；从其左下角斜向右上角的对角移动会穿墙角，必须被禁。
    grid = _empty_map()
    grid.grid[10, 10] = 1
    grid.inflated = grid._inflate()
    result = AStarPlanner().plan(grid, Pose(9.5, 9.5), Pose(10.5, 10.5))
    assert result.success
    # 路径不能是两点直连（那条对角线穿墙角），至少要绕一格
    assert len(result.path) >= 3


def test_warehouse_map_astar():
    grid = build_warehouse_map()
    result = AStarPlanner().plan(grid, Pose(*START), Pose(*GOAL))
    assert result.success, result.failure_reason
    assert result.expanded_nodes > 0
    # 起点 (2,10) 到目标 (23,10) 沿中间通道直行，理论最短约 21m
    assert 20.0 < result.path_length_m < 24.0
    for x, y in result.path:
        assert grid.is_free_world(x, y, inflated=True)
