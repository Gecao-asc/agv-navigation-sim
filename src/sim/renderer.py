"""Pygame 渲染与交互（大纲 §8，D13 实现）。

渲染分层：原始地图 → 膨胀层（半透明，可开关）→ 全局路径 → 已行驶轨迹 →
动态障碍 → 机器人 → 目标点。HUD 显示状态机状态、(v, ω)、已用时间、重规划次数、
规划器名称。键盘：Space 暂停/继续，R 重跑，1/2 切换 A*/JPS，D 投放阻断障碍，Esc 退出。
"""

from __future__ import annotations


class Renderer:
    def __init__(self, *args, **kwargs):
        raise NotImplementedError("TODO (D13)：实现 Pygame 渲染与键盘交互。")
