"""指标计算（大纲 §5、§9）：规划类指标（扩展节点、耗时、路径长度、成功率）与
行驶类指标（到达时间、轨迹长度、最小障碍距离、重规划次数）。

D3 起随实验脚本一起填，先留接口占位，勿提前写复杂逻辑。
"""

from __future__ import annotations


def path_length(path: list[tuple[float, float]]) -> float:
    """路径总长度（m），世界坐标点列求和。"""
    import math

    return sum(
        math.hypot(path[i + 1][0] - path[i][0], path[i + 1][1] - path[i][1])
        for i in range(len(path) - 1)
    )
