"""统一数据结构（大纲 §6.1）。全项目共用，改字段先改这里。"""

from __future__ import annotations

from dataclasses import dataclass, field


@dataclass
class Pose:
    """世界坐标位姿：原点在地图左下角，x 向右、y 向上，单位 m；角度弧度，逆时针为正。"""

    x: float
    y: float
    theta: float = 0.0


@dataclass
class PlanResult:
    """全局规划一次调用的完整结果。"""

    path: list[tuple[float, float]] = field(default_factory=list)  # 世界坐标路径点，可为空
    success: bool = False
    expanded_nodes: int = 0  # 扩展节点数：从 open list 弹出的节点数（A*/JPS 必须真实计数）
    planning_time_ms: float = 0.0  # time.perf_counter() 计时
    path_length_m: float = 0.0
    failure_reason: str | None = None  # 如 "start_blocked" / "goal_blocked" / "no_path"
