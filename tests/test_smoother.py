"""test_smoother：路径平滑一致性测试（大纲 §11，D6）。

测的是 `src/planner/smoother.py`（你今天要写的）+ `src/metrics.py` 里
新加的两个小工具。四个用例，全部真正跑起来，没有 skip：

1. 剪枝只减不增、剪枝后每段直线都不穿膨胀障碍（仓库图 + 一张随机图）；
2. 平滑后路径逐点无碰撞、起终点不变（随机图 seed 0/1/2，密度 15%）；
3. 回退契约：只要 smooth_path 报告回退，返回的就必须是剪枝后路径
   （且回退后的路径同样无碰撞）；
4. 拐点/曲率工具自验：直线 0 拐点、L 形 1 拐点。

接口约定（D6 导览 §2，和 exp2 脚本共用同一套，写 smoother.py 时照这个签）：
    prune_path(grid, path) -> list[tuple[float, float]]
        视线剪枝后的点列（世界坐标），点数只减不增，首尾点原样保留。
    smooth_path(grid, path, resample_interval_m=0.1) -> (smoothed_path, fell_back)
        先剪枝再 B 样条平滑、按 resample_interval_m 重采样；重采样点逐点查
        膨胀栅格，任一点碰撞就整条回退到剪枝后路径，并把 fell_back 置 True。
        剪枝后点数 < 4 时做不了三次样条，直接返回剪枝后路径，fell_back=False
        （这不算回退，只是“没东西可平滑”）。
    count_turns(path, angle_deg=15.0) -> int        # 写进 src/metrics.py
    max_curvature(path) -> float                    # 写进 src/metrics.py

用法：
1. 把本文件放进你本地的 tests/（新建文件，不用覆盖别的）。
2. 在 src/planner/smoother.py 里写 prune_path / smooth_path，
   在 src/metrics.py 里补 count_turns / max_curvature。
3. 跑 pytest tests/test_smoother.py -v。红了先看导览 §5 的症状表。

注意：本文件不测“拐点降了百分之几”那种数字——那是实验二 CSV 里
核对的，不在这里写死。仓库图是条直通道，剪枝后只剩 2 个点、
平滑直接短路返回，这是预期行为，不是 bug（导览 §4）。
"""

import numpy as np

from src.common.types import Pose
from src.maps.grid_map import GridMap
from src.maps.random_map import generate_random_map
from src.maps.warehouse import GOAL, START, build_warehouse_map
from src.metrics import count_turns, max_curvature, path_length
from src.planner.astar import AStarPlanner
from src.planner.smoother import prune_path, smooth_path

# 随机图起终点：和 exp1、test_jps、test_random_map 完全一致。
RANDOM_START_RC = (75, 4)
RANDOM_GOAL_RC = (4, 95)


def _raw_path(grid: GridMap, start: Pose, goal: Pose):
    """A* 的稠密栅格路径——实验二的“原始路径”就是它（导览 §4 讲了为什么
    不用 JPS 的跳点路径当原始路径）。"""
    result = AStarPlanner().plan(grid, start, goal)
    assert result.success, result.failure_reason
    return result.path


def _assert_collision_free(grid: GridMap, path) -> None:
    for x, y in path:
        assert grid.is_free_world(x, y, inflated=True), f"路径点 ({x:.2f}, {y:.2f}) 撞上膨胀障碍"


def test_prune_reduces_points_and_segments_are_los_free():
    from src.common.geometry import line_of_sight_free

    # 仓库图：85 个点的直通道，剪枝后只剩起终点 2 个点。
    grid = build_warehouse_map()
    raw = _raw_path(grid, Pose(*START), Pose(*GOAL))
    assert len(raw) == 85
    pruned = prune_path(grid, raw)
    assert len(pruned) == 2
    assert pruned[0] == raw[0] and pruned[-1] == raw[-1]

    # 随机图（seed=0，密度 15%）：点数只减不增，且剪枝后每一段直线
    # 在膨胀栅格上都真正通（Bresenham 逐格验过，不是只看端点）。
    grid = generate_random_map(obstacle_density=0.15, seed=0)
    start = Pose(*grid.grid_to_world(*RANDOM_START_RC))
    goal = Pose(*grid.grid_to_world(*RANDOM_GOAL_RC))
    raw = _raw_path(grid, start, goal)
    pruned = prune_path(grid, raw)
    assert 2 <= len(pruned) < len(raw)
    assert pruned[0] == raw[0] and pruned[-1] == raw[-1]
    for (x1, y1), (x2, y2) in zip(pruned, pruned[1:]):
        assert line_of_sight_free(grid, x1, y1, x2, y2), \
            f"剪枝段 ({x1:.2f},{y1:.2f})->({x2:.2f},{y2:.2f}) 穿过膨胀障碍"
    _assert_collision_free(grid, pruned)


def test_smooth_path_is_collision_free_and_keeps_endpoints():
    # 三张随机图：不管平滑成功还是回退，出来的路径必须逐点无碰撞、
    # 起终点和原始路径一致、长度和剪枝后路径相比变化不超过 5%。
    for seed in (0, 1, 2):
        grid = generate_random_map(obstacle_density=0.15, seed=seed)
        start = Pose(*grid.grid_to_world(*RANDOM_START_RC))
        goal = Pose(*grid.grid_to_world(*RANDOM_GOAL_RC))
        raw = _raw_path(grid, start, goal)
        smoothed, fell_back = smooth_path(grid, raw)
        assert isinstance(fell_back, bool)
        assert len(smoothed) >= 2
        assert abs(smoothed[0][0] - raw[0][0]) < 0.01
        assert abs(smoothed[0][1] - raw[0][1]) < 0.01
        assert abs(smoothed[-1][0] - raw[-1][0]) < 0.01
        assert abs(smoothed[-1][1] - raw[-1][1]) < 0.01
        _assert_collision_free(grid, smoothed)
        pruned = prune_path(grid, raw)
        assert abs(path_length(smoothed) - path_length(pruned)) / path_length(pruned) <= 0.05


def test_smooth_fallback_returns_pruned_path():
    # 回退契约（与具体哪张图触发回退无关，任何实现都必须满足）：
    # 只要 fell_back 是 True，返回的路径就必须和 prune_path 的结果一模一样；
    # 回退后的路径同样逐点无碰撞。仓库图剪枝后只剩 2 个点，做不了样条，
    # 直接返回剪枝后路径且 fell_back 是 False（这不算回退）。
    grid = build_warehouse_map()
    raw = _raw_path(grid, Pose(*START), Pose(*GOAL))
    smoothed, fell_back = smooth_path(grid, raw)
    assert fell_back is False
    assert smoothed == prune_path(grid, raw)

    for seed in range(5):
        grid = generate_random_map(obstacle_density=0.15, seed=seed)
        start = Pose(*grid.grid_to_world(*RANDOM_START_RC))
        goal = Pose(*grid.grid_to_world(*RANDOM_GOAL_RC))
        raw = _raw_path(grid, start, goal)
        smoothed, fell_back = smooth_path(grid, raw)
        if fell_back:
            assert smoothed == prune_path(grid, raw), \
                f"seed={seed}：回退时必须原样返回剪枝后路径"
        _assert_collision_free(grid, smoothed)


def test_turn_and_curvature_tools():
    # 直线：0 拐点，曲率 0。
    straight = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (3.0, 0.0)]
    assert count_turns(straight) == 0
    assert max_curvature(straight) == 0.0
    # L 形（90° 一拐）：1 拐点，曲率 > 0。
    corner = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (2.0, 1.0), (2.0, 2.0)]
    assert count_turns(corner) == 1
    assert max_curvature(corner) > 0.0
    # 小折角（10°）不算拐点：方向变化 <= 15° 不记。
    gentle = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.174)]
    assert count_turns(gentle) == 0
    # 长度工具和手工算的一致（3-4-5 三角形两条边）。
    assert abs(path_length([(0.0, 0.0), (3.0, 4.0)]) - 5.0) < 1e-9
