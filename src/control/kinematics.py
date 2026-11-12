"""差速运动学（大纲 §3.2，D7 实现，全项目唯一实现）。

x' = x + v·cos(θ)·dt
y' = y + v·sin(θ)·dt
θ' = normalize(θ + ω·dt)
"""

from __future__ import annotations


def update_pose(*args, **kwargs):
    raise NotImplementedError("TODO (D7)：实现差速运动学积分更新。")
