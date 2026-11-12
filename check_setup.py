"""D1–D2 自检脚本（不是正式入口 run_sim.py，那个 D7 以后才有仿真循环）。

做三件事，对应大纲 §12 的 D1/D2 验收：
1. 读 config/default.yaml，确认参数加载正常；
2. 打印仓库图 ASCII（起点 S、目标 G、货架 #）；
3. 用 A* 基线从默认起点跑到默认目标，打印路径长度、扩展节点数、耗时。

用法（项目根目录，虚拟环境已激活）：
    python check_setup.py
"""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from src.common.config import load_config
from src.common.types import Pose
from src.maps.warehouse import GOAL, START, build_warehouse_map
from src.planner.astar import AStarPlanner


def main() -> int:
    cfg = load_config()
    print(f"配置已加载：地图 {cfg.map.width_m}m x {cfg.map.height_m}m，"
          f"分辨率 {cfg.map.resolution}m，膨胀半径 {cfg.map.inflation_radius_m}m，"
          f"v_max={cfg.robot.v_max}m/s，dt={cfg.robot.dt}s")

    grid = build_warehouse_map(resolution=cfg.map.resolution,
                               inflation_radius_m=cfg.map.inflation_radius_m)
    print(f"\n仓库图：{grid.rows} 行 x {grid.cols} 列 "
          f"（#=货架/墙，.=空闲，S=起点，G=目标）")
    print(grid.to_ascii(start=START, goal=GOAL))

    result = AStarPlanner().plan(grid, Pose(*START), Pose(*GOAL))
    print("\nA* 基线结果：")
    print(f"  成功：{result.success}（失败原因：{result.failure_reason}）")
    print(f"  路径长度：{result.path_length_m:.2f} m（起点到目标直线约 21.00 m）")
    print(f"  扩展节点数：{result.expanded_nodes}")
    print(f"  规划耗时：{result.planning_time_ms:.2f} ms")
    if not result.success:
        print("  注意：A* 没跑通，先检查起点/目标是否落在膨胀障碍里，再看仓库图。")
        return 1
    print("\nD1–D2 通过：再跑 `pytest -v`，全绿就可以提交 D2 了。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
