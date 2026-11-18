"""指标计算（大纲 §5、§9）：规划类指标（扩展节点、耗时、路径长度、成功率）与
行驶类指标（到达时间、轨迹长度、最小障碍距离、重规划次数）。

D3 起随实验脚本一起填，先留接口占位，勿提前写复杂逻辑。
"""

from __future__ import annotations

import math


def path_length(path: list[tuple[float, float]]) -> float:
    """路径总长度（m），世界坐标点列求和。"""

    return sum(
        math.hypot(path[i + 1][0] - path[i][0], path[i + 1][1] - path[i][1])
        for i in range(len(path) - 1)
    )

def count_turns(path:list[tuple[float, float]], angle_deg=15.0):
    turns = 0
    length = len(path)
    for i in range(1,length-1):
        v1 = (path[i][0] - path[i-1][0], path[i][1] - path[i-1][1])
        v2 = (path[i+1][0] - path[i][0], path[i+1][1] - path[i][1])
        cos_theta = (v1[0]*v2[0] + v1[1]*v2[1]) / (math.sqrt(v1[0]**2 + v1[1]**2) * math.sqrt(v2[0]**2 + v2[1]**2))
        cos_theta = max(-1.0, min(1.0, cos_theta))
        theta_deg = math.degrees(math.acos(cos_theta))
        if theta_deg > 15.0:
            turns += 1
    return turns

def max_curvature(path):
    kmax = 0
    length = len(path)
    for i in range(1,length-1):
        v1 = (path[i][0] - path[i-1][0], path[i][1] - path[i-1][1])
        v2 = (path[i+1][0] - path[i][0], path[i+1][1] - path[i][1])
        cos_theta = (v1[0]*v2[0] + v1[1]*v2[1]) / (math.sqrt(v1[0]**2 + v1[1]**2) * math.sqrt(v2[0]**2 + v2[1]**2))
        cos_theta = max(-1.0, min(1.0, cos_theta))
        theta = math.acos(cos_theta)
        curvature = theta/max(math.sqrt(v1[0]**2 + v1[1]**2),math.sqrt(v2[0]**2 + v2[1]**2))
        kmax = max(kmax, curvature)
    return kmax
      