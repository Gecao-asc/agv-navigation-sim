"""test_jump：只测 jump() 本身（D4 第 5 步，导览 §4）。

用法：
1. 把本文件放进你本地的 tests/（和 test_astar.py 并排）。
2. 在 src/planner/jps.py 里把 jump() 写成模块级函数，签名：

       def jump(grid, current, dr, dc, goal_rc):
           # grid: GridMap；current: (行, 列)；(dr, dc): 跳跃方向；
           # goal_rc: (行, 列)；返回下一个跳跃点 (行, 列)，找不到返回 None。

   里面查可通行一律用 grid.is_free(..., inflated=True)——和 A* 同一套
   口径（规划在膨胀图上走）。本文件的测试图用 inflation_radius_m=0.0，
   所以 ASCII 图上的 # 就是唯一的墙，膨胀不会把图“糊”大。
3. 先跑这 4 个用例，绿了再测整个规划器（不要反过来）。

注意：没写 jump() 之前跑它会报 ImportError，这是正常的——
先写函数，再跑测试。
"""

import numpy as np

from src.maps.grid_map import GridMap
from src.planner.jps import jump


def _empty_grid(rows: int = 10, cols: int = 10) -> GridMap:
    """全空图（inflation_radius_m=0，不膨胀）。"""
    return GridMap(np.zeros((rows, cols), dtype=np.int8), inflation_radius_m=0.0)


def _ascii_grid() -> GridMap:
    """导览 §3.2 的手算图（5×5，障碍只在 (1, 2)）：

        行\\列  0   1   2   3   4
          0   .   .   .   .   .
          1   .   .   #   .   .
          2   S   .   .   .   G
          3   .   .   .   .   .
          4   .   .   .   .   .
    """
    raw = np.zeros((5, 5), dtype=np.int8)
    raw[1, 2] = 1
    return GridMap(raw, inflation_radius_m=0.0)


def test_jump_straight_empty_map_reaches_goal():
    # 空图直线跳：没有 forced 邻居，一路跳到目标才停。
    grid = _empty_grid()
    assert jump(grid, (0, 0), 0, 1, (0, 5)) == (0, 5)


def test_jump_diagonal_empty_map_reaches_goal():
    # 空图对角跳：靠每步的直线探测撞上目标，一路跳到 (9, 9)。
    grid = _empty_grid()
    assert jump(grid, (0, 0), 1, 1, (9, 9)) == (9, 9)


def test_jump_stops_at_forced_neighbour():
    # 导览 §3.2：从 (2, 0) 向东，目标 (2, 4)。
    # (2, 2) 不停——它上方的 (1, 2) 本身是墙；
    # (2, 3) 停——它上方 (1, 3) 空闲，且斜后方 (1, 2) 是墙。
    # 2012 版答案是 (2, 3)；按 2011 版规则写会在 (2, 2) 停，这个用例就是抓这个错的。
    grid = _ascii_grid()
    assert jump(grid, (2, 0), 0, 1, (2, 4)) == (2, 3)


def test_jump_same_stop_when_goal_off_ray():
    # 目标不在射线上：同一张图目标改成 (0, 4)，仍应在 (2, 3) 停，
    # 而不是一路跑到边界返回 None。
    grid = _ascii_grid()
    assert jump(grid, (2, 0), 0, 1, (0, 4)) == (2, 3)
