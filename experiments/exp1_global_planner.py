"""实验一：全局规划对比 — D3 雏形（仅 A*，大纲 §9、§12）。

D3 验收：20 个种子批量跑通并落 CSV。
对照组按大纲：仓库图 + 随机图（密度 15% / 25% 两档）。
指标：扩展节点数、规划耗时（ms，重复 5 次取中位数）、路径长度、成功率。
JPS 还没写（D4–D5 才写，见 src/planner/jps.py），所以本脚本默认只跑 A*；
D4–D5 写好 JPS 后，用 `--planners astar,jps` 就能出完整对比表，脚本不用改。

用法（项目根目录，虚拟环境已激活）：
    python experiments/exp1_global_planner.py
    python experiments/exp1_global_planner.py --planners astar,jps --seeds 20
    python experiments/exp1_global_planner.py --out results/exp1_global_planner.csv

输出：CSV（每行一次“地图 × 种子 × 规划器”）+ 终端汇总表（均值 ± 标准差）。
注意：A* 是确定性算法，5 次重复的扩展节点/路径长度完全相同，
只有耗时有抖动，所以耗时取中位数、其余指标取第 1 次的结果。
"""

from __future__ import annotations

import argparse
import csv
import statistics
import sys
from pathlib import Path

# 让 `python experiments/exp1_global_planner.py` 从项目根目录外也能找到 src。
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from src.common.config import load_config  # noqa: E402
from src.common.types import Pose  # noqa: E402
from src.maps.random_map import generate_random_map  # noqa: E402
from src.maps.warehouse import GOAL, START, build_warehouse_map  # noqa: E402
from src.planner.astar import AStarPlanner  # noqa: E402

REPEATS = 5  # 大纲 §9：耗时重复 5 次取中位数
RANDOM_START_RC = (75, 4)  # 与 tests/test_random_map.py 一致的随机图起终点
RANDOM_GOAL_RC = (4, 95)


def _median_time_ms(planner, grid, start, goal) -> tuple[float, object]:
    """跑 REPEATS 次，返回（耗时中位数，第 1 次的完整结果）。"""
    times: list[float] = []
    first = None
    for _ in range(REPEATS):
        result = planner.plan(grid, start, goal)
        times.append(result.planning_time_ms)
        if first is None:
            first = result
    return statistics.median(times), first


def _planner(name: str):
    if name == "astar":
        return AStarPlanner()
    if name == "jps":
        from src.planner.jps import JPSPlanner

        return JPSPlanner()
    raise ValueError(f"未知规划器：{name}（可选 astar / jps）")


def run_one(planner_name: str, map_type: str, density: float | None,
            seed: int, grid, start: Pose, goal: Pose) -> dict:
    """跑一次“地图 × 种子 × 规划器”，失败也不抛异常，记进 CSV。"""
    try:
        planner = _planner(planner_name)
        time_ms, result = _median_time_ms(planner, grid, start, goal)
        return {
            "map_type": map_type,
            "density": "" if density is None else density,
            "seed": seed,
            "planner": planner_name,
            "success": result.success,
            "failure_reason": result.failure_reason or "",
            "expanded_nodes": result.expanded_nodes if result.success else "",
            "planning_time_ms_median": f"{time_ms:.2f}",
            "path_length_m": f"{result.path_length_m:.2f}" if result.success else "",
            "repeats": REPEATS,
        }
    except NotImplementedError as exc:  # JPS 在 D4 之前就是这个状态
        return {
            "map_type": map_type, "density": "" if density is None else density,
            "seed": seed, "planner": planner_name, "success": False,
            "failure_reason": f"not_implemented: {exc}",
            "expanded_nodes": "", "planning_time_ms_median": "",
            "path_length_m": "", "repeats": REPEATS,
        }


def main() -> int:
    parser = argparse.ArgumentParser(description="实验一：全局规划对比（D3 雏形，仅 A*）")
    parser.add_argument("--planners", default="astar",
                        help="逗号分隔，如 astar 或 astar,jps（默认 astar）")
    parser.add_argument("--seeds", type=int, default=20,
                        help="随机图种子个数，seeds = range(N)（默认 20，大纲 §9）")
    parser.add_argument("--out", default="results/exp1_global_planner.csv",
                        help="输出 CSV 路径（默认 results/exp1_global_planner.csv）")
    args = parser.parse_args()

    cfg = load_config()
    planners = [p.strip() for p in args.planners.split(",") if p.strip()]
    rows: list[dict] = []

    # 1) 仓库图：固定起终点，只跑 1 个“种子”（seed 列记 0，占位对齐 CSV）。
    warehouse = build_warehouse_map(resolution=cfg.map.resolution,
                                    inflation_radius_m=cfg.map.inflation_radius_m)
    for planner_name in planners:
        rows.append(run_one(planner_name, "warehouse", None, 0, warehouse,
                            Pose(*START), Pose(*GOAL)))

    # 2) 随机图：密度 15% / 25% 两档 × seeds 个种子。
    for density in (0.15, 0.25):
        for seed in range(args.seeds):
            grid = generate_random_map(obstacle_density=density, seed=seed,
                                       resolution=cfg.map.resolution,
                                       inflation_radius_m=cfg.map.inflation_radius_m)
            start = Pose(*grid.grid_to_world(*RANDOM_START_RC))
            goal = Pose(*grid.grid_to_world(*RANDOM_GOAL_RC))
            for planner_name in planners:
                rows.append(run_one(planner_name, f"random", density, seed,
                                    grid, start, goal))

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = ["map_type", "density", "seed", "planner", "success",
                  "failure_reason", "expanded_nodes",
                  "planning_time_ms_median", "path_length_m", "repeats"]
    with out_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)
    print(f"已写 {len(rows)} 行 -> {out_path}")

    # 汇总表：按（地图，规划器）分组，只统计成功的行。
    print("\n汇总（成功行；均值 ± 标准差；成功率 = 成功 / 总行数）：")
    print(f"{'地图':<18}{'规划器':<8}{'成功率':<10}{'扩展节点':<18}{'耗时(ms)':<16}{'路径长度(m)':<16}")
    groups: dict[tuple[str, str], list[dict]] = {}
    for row in rows:
        groups.setdefault((f"{row['map_type']}"
                           + (f" d={row['density']}" if row["density"] != "" else ""),
                           row["planner"]), []).append(row)
    for (label, planner_name), group in sorted(groups.items()):
        ok = [r for r in group if r["success"]]
        rate = f"{len(ok)}/{len(group)}"
        if not ok:
            reason = group[0]["failure_reason"]
            print(f"{label:<18}{planner_name:<8}{rate:<10}全部失败：{reason}")
            continue

        def _fmt(values: list[float]) -> str:
            return (f"{statistics.mean(values):.1f} ± {statistics.stdev(values):.1f}"
                    if len(values) > 1 else f"{values[0]:.1f}")

        nodes = [float(r["expanded_nodes"]) for r in ok]
        times = [float(r["planning_time_ms_median"]) for r in ok]
        lengths = [float(r["path_length_m"]) for r in ok]
        print(f"{label:<18}{planner_name:<8}{rate:<10}{_fmt(nodes):<18}"
              f"{_fmt(times):<16}{_fmt(lengths):<16}")

    failed = [r for r in rows if not r["success"]]
    if failed:
        print(f"\n注意：{len(failed)} 行失败（见 CSV 的 failure_reason 列）。"
              " 若是 JPS 的 not_implemented，属 D3 预期，等 D4–D5 写好 JPS 再重跑。")
    print("\nD3 验收：CSV 已落盘；下一步 D4–D5 写 JPS，"
          "再用 --planners astar,jps 重跑出完整对比表。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
