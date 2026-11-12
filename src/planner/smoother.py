"""路径平滑（大纲 §6.2，D6 实现）。

两步：1) 视线剪枝（LOS 贪心连最远可见点）；2) B 样条平滑（scipy splprep/splev，
按 0.1m 间隔重采样）。3) 平滑后碰撞复检（必做）：重采样点逐点查膨胀栅格，
任一点碰撞则回退到剪枝后路径，回退事件要计数。
"""

from __future__ import annotations


def smooth_path(*args, **kwargs):
    raise NotImplementedError("TODO (D6)：实现视线剪枝 + B 样条平滑 + 碰撞复检。")
