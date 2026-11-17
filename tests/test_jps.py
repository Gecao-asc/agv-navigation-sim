"""test_jps：JPS 与 A* 的一致性测试（大纲 §11，D5）。

三个核心用例（skip 已全部去掉，真正跑起来）：
1. 同图上 JPS 与 A* 路径长度差 <= 2%（仓库图 + 一张随机图）；
2. 无解图上两者结论一致（都返回 no_path）；
3. 仓库图上 JPS 扩展节点 <= A*。

用法：
1. 把本文件放进你本地的 tests/，覆盖原来的 test_jps.py（skip 版）。
2. 在 src/planner/jps.py 里把 JPSPlanner.plan() 写完（D4 已写好的 jump() 不动，
   主循环照 A* 复制，只换邻居生成：对每个剪枝方向做 jump，跳到的点作为后继，
   代价按跳过的格数算——跳 k 格直线代价是 k、对角是 k*sqrt(2)，
   用 octile_distance(current, jump_point) 一把算对）。
3. 跑 pytest tests/test_jps.py -v。红了先对照导览 §5 的表查，
   不要调参数蒙混。

注意：本文件只测“规划器对不对”，不测硬指标数字——仓库图扩展节点
降到 42 以下（85 -> <= 42）、耗时降 40%，那是实验一 CSV 里核对的，
不在这里写死。
"""

import numpy as np

from src.common.types import Pose
from src.maps.grid_map import GridMap
from src.maps.random_map import generate_random_map
from src.maps.warehouse import GOAL, START, build_warehouse_map
from src.planner.astar import AStarPlanner
from src.planner.jps import JPSPlanner

# 随机图起终点：和 experiments/exp1_global_planner.py、tests/test_random_map.py 一致。
RANDOM_START_RC = (75, 4)
RANDOM_GOAL_RC = (4, 95)


def _empty_map(rows: int = 20, cols: int = 20) -> GridMap:
    """全空图（inflation_radius_m=0，不膨胀），和 test_astar.py 同一套做法。"""
    return GridMap(np.zeros((rows, cols), dtype=np.int8), resolution=1.0,
                   inflation_radius_m=0.0)


def _plan_both(grid: GridMap, start: Pose, goal: Pose):
    """同一张图、同一对起终点，各跑一次 A* 和 JPS，返回 (astar, jps)。"""
    return (AStarPlanner().plan(grid, start, goal),
            JPSPlanner().plan(grid, start, goal))


def test_jps_matches_astar_length():
    # 仓库图：起终点在同一条中间通道里，JPS 应该一跳就到，长度和 A* 一字不差。
    grid = build_warehouse_map()
    astar, jps = _plan_both(grid, Pose(*START), Pose(*GOAL))
    assert astar.success, astar.failure_reason
    assert jps.success, jps.failure_reason
    assert abs(jps.path_length_m - astar.path_length_m) / astar.path_length_m <= 0.02
    for x, y in jps.path:
        assert grid.is_free_world(x, y, inflated=True)

    # 随机图（seed=0，密度 15%）：跳跃点到处都是，最容易暴露 forced 判定错误——
    # 用 2011 版规则写会在这张图上搜不到路（导览 §1 的探针结果），
    # 而正确实现和 A* 路径长度一字不差。
    # 注意：对角 jump 的代价累计（跳 k 格要乘 k）这个坑，长度测试不一定抓得到——
    # 实测把每跳代价错写成 1 时，20 张随机图的长度仍然全对；
    # 所以写 plan() 时仍要按导览 §3.4 用 octile 距离累计代价，别等测试来抓。
    grid = generate_random_map(obstacle_density=0.15, seed=0)
    start = Pose(*grid.grid_to_world(*RANDOM_START_RC))
    goal = Pose(*grid.grid_to_world(*RANDOM_GOAL_RC))
    astar, jps = _plan_both(grid, start, goal)
    assert astar.success, astar.failure_reason
    assert jps.success, jps.failure_reason
    assert abs(jps.path_length_m - astar.path_length_m) / astar.path_length_m <= 0.02
    for x, y in jps.path:
        assert grid.is_free_world(x, y, inflated=True)


def test_jps_no_path_consistent_with_astar():
    # 横墙隔断，无缺口（和 test_astar.py 的无解用例同一张图）。
    grid = _empty_map()
    grid.grid[10, :] = 1
    grid.inflated = grid._inflate()
    astar, jps = _plan_both(grid, Pose(0.5, 0.5), Pose(19.5, 19.5))
    assert not astar.success
    assert astar.failure_reason == "no_path"
    assert not jps.success
    assert jps.failure_reason == "no_path"
    assert jps.path == []


def test_jps_expands_fewer_nodes_than_astar_on_warehouse():
    grid = build_warehouse_map()
    astar, jps = _plan_both(grid, Pose(*START), Pose(*GOAL))
    assert astar.success, astar.failure_reason
    assert jps.success, jps.failure_reason
    # 大纲 §11 的口径：扩展节点 <= A*（都是从 open list 弹出的节点数）。
    # 硬指标 85 -> <= 42（降 >= 50%）在实验一 CSV 里核对，不在这里写死。
    assert jps.expanded_nodes <= astar.expanded_nodes


def test_jps_planner_exists_with_correct_interface():
    planner = JPSPlanner()
    assert hasattr(planner, "plan")
