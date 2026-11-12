"""DWA 局部避障（大纲 §6.3，D8–D9 实现）。

采样：当前速度 ± 加速度·dt 的动态窗口 ∩ [0, v_max] × [-ω_max, ω_max]；
v 步长 0.05 m/s、ω 步长 0.1 rad/s；每组 (v, ω) 向前模拟 2.0s，任一步碰撞则淘汰。
评价：score = 0.4·heading + 0.4·clearance + 0.2·velocity。
全部轨迹被淘汰时输出 (0, 0) 并置位 dwa_blocked=True（供状态机触发重规划）。
"""

from __future__ import annotations


class DWAPlanner:
    def __init__(self, *args, **kwargs):
        raise NotImplementedError("TODO (D8–D9)：实现 DWA 速度采样 + 三项评价函数。")
