"""仿真主循环 + 重规划状态机（大纲 §4.1、§7，D11 实现）。

主循环每个 dt=0.1s 严格按 §4.1 的 9 步顺序执行。
状态：IDLE → PLANNING → TRACKING ⇄ REPLANNING → ARRIVED / FAILED。
重规划三触发：路径阻断 / DWA 持续受阻 1s / 横向偏离 > 1.0m；
冷却 >= 1.0s，单回合上限 10 次。
"""

from __future__ import annotations


class Simulator:
    def __init__(self, *args, **kwargs):
        raise NotImplementedError("TODO (D11)：实现仿真主循环 + 重规划状态机。")
