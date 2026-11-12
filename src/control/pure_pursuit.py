"""Pure Pursuit 轨迹跟踪（大纲 §6.4，D7 实现）。

前视距离 Ld = clamp(k·v, 0.4, 1.2)，k=0.8；在平滑路径上找距机器人 >= Ld 的
第一个点为追踪点；ω = 2·v·sin(α)/Ld；弯道按曲率降速。
分工（写进 README）：Pure Pursuit 决定“想往哪走”，DWA 决定“现在能怎么走”。
"""

from __future__ import annotations


def pure_pursuit_control(*args, **kwargs):
    raise NotImplementedError("TODO (D7)：实现 Pure Pursuit，前视距离随速度自适应。")
