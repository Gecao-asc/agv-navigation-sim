"""配置加载（大纲 §10）：把 config/default.yaml 读成 dataclass。

用法：
    from src.common.config import load_config
    cfg = load_config()              # 默认读 config/default.yaml
    cfg.map.resolution               # 0.25
    cfg.robot.v_max                  # 1.0
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import yaml


@dataclass
class MapConfig:
    width_m: float = 25.0
    height_m: float = 20.0
    resolution: float = 0.25
    inflation_radius_m: float = 0.40


@dataclass
class RobotConfig:
    radius_m: float = 0.30
    v_max: float = 1.0
    omega_max: float = 1.5
    a_max: float = 0.8
    alpha_max: float = 2.0
    dt: float = 0.1


@dataclass
class PlannerConfig:
    name: str = "jps"


@dataclass
class SmootherConfig:
    resample_interval_m: float = 0.1
    enable: bool = True


@dataclass
class DWAConfig:
    predict_time_s: float = 2.0
    v_step: float = 0.05
    omega_step: float = 0.1
    w_heading: float = 0.4
    w_clearance: float = 0.4
    w_velocity: float = 0.2


@dataclass
class PurePursuitConfig:
    k: float = 0.8
    ld_min: float = 0.4
    ld_max: float = 1.2


@dataclass
class ReplanConfig:
    cooldown_s: float = 1.0
    max_count: int = 10
    blocked_points_threshold: int = 3
    lateral_error_m: float = 1.0


@dataclass
class SimConfig:
    max_time_s: float = 120.0
    seed: int = 42
    pedestrian_count: int = 4


@dataclass
class AppConfig:
    map: MapConfig = field(default_factory=MapConfig)
    robot: RobotConfig = field(default_factory=RobotConfig)
    planner: PlannerConfig = field(default_factory=PlannerConfig)
    smoother: SmootherConfig = field(default_factory=SmootherConfig)
    dwa: DWAConfig = field(default_factory=DWAConfig)
    pure_pursuit: PurePursuitConfig = field(default_factory=PurePursuitConfig)
    replan: ReplanConfig = field(default_factory=ReplanConfig)
    sim: SimConfig = field(default_factory=SimConfig)


def load_config(path: str | Path | None = None) -> AppConfig:
    """读 YAML 配置。path 为空时按“项目根目录/config/default.yaml”查找。"""
    if path is None:
        path = Path(__file__).resolve().parents[2] / "config" / "default.yaml"
    with open(path, encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    return AppConfig(
        map=MapConfig(**data.get("map", {})),
        robot=RobotConfig(**data.get("robot", {})),
        planner=PlannerConfig(**data.get("planner", {})),
        smoother=SmootherConfig(**data.get("smoother", {})),
        dwa=DWAConfig(**data.get("dwa", {})),
        pure_pursuit=PurePursuitConfig(**data.get("pure_pursuit", {})),
        replan=ReplanConfig(**data.get("replan", {})),
        sim=SimConfig(**data.get("sim", {})),
    )
