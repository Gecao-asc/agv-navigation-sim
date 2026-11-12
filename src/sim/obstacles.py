"""动态行人模型（大纲 §3.3，D10 实现）。

圆形行人，半径 0.25m，速度 0.3–0.6 m/s；运动模式：直线匀速往复 或 固定航点巡逻。
特殊事件：阻断事件——指定时刻让 1 个行人停在当前通道中央 >= 5s，触发重规划。
"""

from __future__ import annotations


class Pedestrian:
    def __init__(self, *args, **kwargs):
        raise NotImplementedError("TODO (D10)：实现动态行人模型。")
