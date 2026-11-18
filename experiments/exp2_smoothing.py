"""实验二：平滑消融（大纲 §9，D6）。

对照：原始栅格路径 vs 仅剪枝 vs 剪枝+平滑。
地图：仓库图 + 随机图（密度 15% / 25% 两档），种子 seeds = range(N)。
指标：路径点数、路径长度、拐点数（方向变化 > 15° 记一个）、
最大曲率、平滑回退次数（fell_back 记 1，否则 0）。

原始路径用 A* 的稠密栅格路径（D6 导览 §4：JPS 的跳点路径本来就只剩
2–4 个点，拿它当“原始路径”做消融没有意义；D7 流水线里 smoother 接
到的才是 JPS 路径，那时剪枝+样条基本是短路返回，见导览 §6）。

用法（项目根目录，虚拟环境已激活）：
    python experiments/exp2_smoothing.py
    python experiments/exp2_smoothing.py --seeds 2
    python experiments/exp2_smoothing.py --out results/exp2_smoothing.csv

输出：CSV（每行一次“地图 × 种子 × 对照组”）+ 终端汇总表（均值）。
注意：A* 是确定性算法，同一张图跑多少次都一样，所以每组只跑 1 次，
不像实验一那样重复 5 次取中位数。
"""

from __future__ import annotations

import argparse
import csv
import statistics
import sys
from pathlib import Path

# 让 `python experiments/exp2_smoothing.py` 从项目根目录外也能找到 src。
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from src.common.config import load_config  # noqa: E402
from src.common.types import Pose  # noqa: E402
from src.maps.random_map import generate_random_map  # noqa: E402
from src.maps.warehouse import GOAL, START, build_warehouse_map  # noqa: E402
from src.metrics import count_turns, max_curvature, path_length  # noqa: E402
from src.planner.astar import AStarPlanner  # noqa: E402
from src.planner.smoother import prune_path, smooth_path  # noqa: E402

RANDOM_START_RC = (75, 4)  # 与 exp1、test_jps、test_random_map 一致
RANDOM_GOAL_RC = (4, 95)


def _row(map_type: str, density: float | None, seed: int, variant: str,
         path, fallback: int) -> dict:
    return {
        "map_type": map_type,
        "density": "" if density is None else density,
        "seed": seed,
        "variant": variant,
        "success": True,
        "n_points": len(path),
        "path_length_m": f"{path_length(path):.2f}",
        "turns": count_turns(path),
        "max_curvature": f"{max_curvature(path):.3f}",
        "fallback": fallback,
    }


def run_one(map_type: str, density: float | None, seed: int,
            grid, start: Pose, goal: Pose) -> list[dict]:
    """一张图跑三组对照，失败也不抛异常，记进 CSV。"""
    result = AStarPlanner().plan(grid, start, goal)
    if not result.success:
        return [{
            "map_type": map_type, "density": "" if density is None else density,
            "seed": seed, "variant": "raw", "success": False,
            "n_points": "", "path_length_m": "", "turns": "",
            "max_curvature": "", "fallback": "",
        }]
    raw = result.path
    pruned = prune_path(grid, raw)
    smoothed, fell_back = smooth_path(grid, raw)
    return [
        _row(map_type, density, seed, "raw", raw, 0),
        _row(map_type, density, seed, "pruned", pruned, 0),
        _row(map_type, density, seed, "smoothed", smoothed, 1 if fell_back else 0),
    ]


def main() -> int:
    parser = argparse.ArgumentParser(description="实验二：平滑消融（D6）")
    parser.add_argument("--seeds", type=int, default=20,
                        help="随机图种子个数，seeds = range(N)（默认 20，大纲 §9）")
    parser.add_argument("--out", default="results/exp2_smoothing.csv",
                        help="输出 CSV 路径（默认 results/exp2_smoothing.csv）")
    args = parser.parse_args()

    cfg = load_config()
    rows: list[dict] = []

    # 1) 仓库图：固定起终点，只跑 1 个“种子”（seed 列记 0，占位对齐 CSV）。
    warehouse = build_warehouse_map(resolution=cfg.map.resolution,
                                    inflation_radius_m=cfg.map.inflation_radius_m)
    rows += run_one("warehouse", None, 0, warehouse, Pose(*START), Pose(*GOAL))

    # 2) 随机图：密度 15% / 25% 两档 × seeds 个种子。
    for density in (0.15, 0.25):
        for seed in range(args.seeds):
            grid = generate_random_map(obstacle_density=density, seed=seed,
                                       resolution=cfg.map.resolution,
                                       inflation_radius_m=cfg.map.inflation_radius_m)
            start = Pose(*grid.grid_to_world(*RANDOM_START_RC))
            goal = Pose(*grid.grid_to_world(*RANDOM_GOAL_RC))
            rows += run_one("random", density, seed, grid, start, goal)

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = ["map_type", "density", "seed", "variant", "success",
                  "n_points", "path_length_m", "turns", "max_curvature", "fallback"]
    with out_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)
    print(f"已写 {len(rows)} 行 -> {out_path}")

    # 汇总表：按（地图，对照组）分组，只统计成功的行。
    print("\n汇总（成功行；均值；回退率 = 回退行数 / 总行数）：")
    print(f"{'地图':<18}{'对照组':<10}{'点数':<10}{'长度(m)':<10}{'拐点数':<10}{'最大曲率':<10}{'回退率':<10}")
    groups: dict[tuple[str, str], list[dict]] = {}
    for row in rows:
        groups.setdefault((f"{row['map_type']}"
                           + (f" d={row['density']}" if row["density"] != "" else ""),
                           row["variant"]), []).append(row)
    for (label, variant), group in sorted(groups.items()):
        ok = [r for r in group if r["success"]]
        if not ok:
            print(f"{label:<18}{variant:<10}全部失败")
            continue

        def _mean(key: str) -> str:
            return f"{statistics.mean(float(r[key]) for r in ok):.1f}"

        fb = sum(int(r["fallback"]) for r in ok)
        print(f"{label:<18}{variant:<10}{_mean('n_points'):<10}"
              f"{_mean('path_length_m'):<10}{_mean('turns'):<10}"
              f"{_mean('max_curvature'):<10}{fb}/{len(ok):<10}")

    failed = [r for r in rows if not r["success"]]
    if failed:
        print(f"\n注意：{len(failed)} 行失败（见 CSV 的 success 列）。"
              " 先查 A* 在这张图上能不能出路，再查 smoother。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
