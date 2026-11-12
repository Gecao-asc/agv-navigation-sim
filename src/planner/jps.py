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


class JPSPlanner(BasePlanner):
    def plan(self, grid: GridMap, start: Pose, goal: Pose) -> PlanResult:
        raise NotImplementedError(
            "TODO (D4–D5)：实现 JPS。先写 jump() 与 forced neighbour 判定，"
            "再用 tests/test_jps.py 的一致性测试校验：与 A* 同图路径长度差 <= 2%，"
            "仓库图扩展节点 <= A*。"
        )
