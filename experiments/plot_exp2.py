"""实验二对比图（D6）：三组路径叠在同一张随机图上 + 指标小表。

随机图 seed=0、密度 15%：原始路径是锯齿栅格线，剪枝后是几段直线，
平滑后是圆顺曲线——三者叠在一起，一眼能看出区别，这张图以后进 README。
仓库图是条直通道，三组路径完全重合，画了也没用，所以不用它当底图。

用法（项目根目录，虚拟环境已激活）：
    python experiments/plot_exp2.py
    python experiments/plot_exp2.py --seed 3 --density 0.25

输出：results/exp2_paths.png + 终端上的三组指标行。
读的是 smoother.py 的实时输出（不是 CSV），所以改完 smoother 先跑
exp2 落 CSV、再跑这个出图，两边数字应该对得上。
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

# 让 `python experiments/plot_exp2.py` 从项目根目录外也能找到 src。
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from src.common.types import Pose  # noqa: E402
from src.maps.random_map import generate_random_map  # noqa: E402
from src.metrics import count_turns, max_curvature, path_length  # noqa: E402
from src.planner.astar import AStarPlanner  # noqa: E402
from src.planner.smoother import prune_path, smooth_path  # noqa: E402

RANDOM_START_RC = (75, 4)
RANDOM_GOAL_RC = (4, 95)


def main() -> int:
    parser = argparse.ArgumentParser(description="实验二对比图（D6）")
    parser.add_argument("--seed", type=int, default=0, help="随机图种子（默认 0）")
    parser.add_argument("--density", type=float, default=0.15, help="障碍密度（默认 0.15）")
    parser.add_argument("--out", default="results/exp2_paths.png",
                        help="输出图片路径（默认 results/exp2_paths.png）")
    args = parser.parse_args()

    grid = generate_random_map(obstacle_density=args.density, seed=args.seed)
    start = Pose(*grid.grid_to_world(*RANDOM_START_RC))
    goal = Pose(*grid.grid_to_world(*RANDOM_GOAL_RC))
    result = AStarPlanner().plan(grid, start, goal)
    assert result.success, result.failure_reason
    raw = result.path
    pruned = prune_path(grid, raw)
    smoothed, fell_back = smooth_path(grid, raw)

    variants = [
        ("raw", raw, "tab:gray", "--", 1.2),
        ("pruned", pruned, "tab:blue", "-", 2.0),
        ("smoothed", smoothed, "tab:orange", "-", 2.0),
    ]
    print(f"随机图 seed={args.seed} 密度={args.density}：回退 fell_back={fell_back}")
    for label, path, *_ in variants:
        print(f"{label}：{len(path)} 点、长度 {path_length(path):.2f}m、"
              f"拐点 {count_turns(path)}、最大曲率 {max_curvature(path):.2f}")

    # 图上的文字只用英文：和 plot_results.py 同一个原因——matplotlib 默认字体
    # 没有中文字形，中文标题/图例在本机画出来会是方框；终端打印可以用中文。
    fig, ax = plt.subplots(figsize=(10, 8))
    ax.imshow(grid.inflated, cmap="Greys", origin="upper",
              extent=(0, grid.width_m, 0, grid.height_m))
    for label, path, color, style, width in variants:
        xs = [p[0] for p in path]
        ys = [p[1] for p in path]
        ax.plot(xs, ys, color=color, linestyle=style, linewidth=width, label=label)
    ax.scatter([start.x], [start.y], c="green", s=80, marker="o", label="start")
    ax.scatter([goal.x], [goal.y], c="red", s=80, marker="*", label="goal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title(f"Exp2: raw vs pruned vs smoothed (random map seed={args.seed}, density={args.density})")
    ax.legend(loc="upper right")
    ax.set_aspect("equal")

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=150, bbox_inches="tight")
    print(f"已写 -> {out_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
