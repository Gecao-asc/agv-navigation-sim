"""实验一：读 CSV 出 verdict + 扩展节点对比图（D5 第 5、6 步，大纲 §9）。

只读 results/exp1_global_planner.csv 里的数字，不手填任何结果。
用法（项目根目录，虚拟环境已激活）：
    python experiments/exp1_global_planner.py --planners astar,jps
    python experiments/plot_results.py
输出：
    终端打印每组地图的 A* vs JPS 对比 + 仓库图硬指标 verdict
    results/exp1_nodes.png（扩展节点对比柱状图）
"""

from __future__ import annotations

import argparse
import csv
import statistics
import sys
from collections import defaultdict
from pathlib import Path

import matplotlib

matplotlib.use("Agg")  # 不开窗口，只存图，终端里也能跑
import matplotlib.pyplot as plt  # noqa: E402

# 大纲 §6.2 硬指标（仓库图）：节点降 >= 50%、耗时降 >= 40%、长度增幅 <= 2%
NODE_TARGET = 50.0
TIME_TARGET = 40.0
LENGTH_LIMIT = 2.0

GROUPS = [
    ("warehouse", "warehouse"),
    ("random d=0.15", "random 0.15"),
    ("random d=0.25", "random 0.25"),
]


def _group_key(row: dict) -> str:
    if row["map_type"] == "warehouse":
        return "warehouse"
    return f"random {row['density']}"


def _mean(values: list[float]) -> float:
    return statistics.mean(values) if values else float("nan")


def _fmt(values: list[float]) -> str:
    if len(values) > 1:
        return f"{statistics.mean(values):.1f} ± {statistics.stdev(values):.1f}"
    if len(values) == 1:
        return f"{values[0]:.1f}"
    return "-"


def main() -> int:
    parser = argparse.ArgumentParser(description="实验一：读 CSV 出 verdict + 对比图")
    parser.add_argument("--csv", default="results/exp1_global_planner.csv",
                        help="实验一 CSV 路径（默认 results/exp1_global_planner.csv）")
    parser.add_argument("--out", default="results/exp1_nodes.png",
                        help="对比图保存路径（默认 results/exp1_nodes.png）")
    args = parser.parse_args()

    csv_path = Path(args.csv)
    if not csv_path.exists():
        print(f"CSV 还不存在：{csv_path}，先跑完整实验一：")
        print("    python experiments/exp1_global_planner.py --planners astar,jps")
        return 2

    # 只统计成功的行；失败行（比如 JPS 没写完时的 not_implemented）不进均值。
    rows: dict[str, dict[str, list[dict]]] = defaultdict(lambda: defaultdict(list))
    with csv_path.open(newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            if row["success"] != "True":
                continue
            rows[_group_key(row)][row["planner"]].append(row)

    if "jps" not in {p for g in rows.values() for p in g}:
        print("CSV 里还没有 JPS 的成功行（可能 plan() 还没写完，或全量 exp1 还没跑）。")
        print("先跑：python experiments/exp1_global_planner.py --planners astar,jps")
        return 2

    print("实验一对比（成功行；均值 ± 标准差；耗时是每行 5 次重复的中位数再取均值）")
    print(f"{'地图':<16}{'规划器':<8}{'成功行':<8}{'扩展节点':<18}{'耗时(ms)':<16}{'路径长度(m)':<14}")
    summary: dict[str, dict[str, dict]] = {}
    for label, key in GROUPS:
        summary[key] = {}
        for planner in ("astar", "jps"):
            group = rows.get(key, {}).get(planner, [])
            nodes = [float(r["expanded_nodes"]) for r in group]
            times = [float(r["planning_time_ms_median"]) for r in group]
            lengths = [float(r["path_length_m"]) for r in group]
            summary[key][planner] = {"n": len(group), "nodes": nodes,
                                     "times": times, "lengths": lengths}
            print(f"{label:<16}{planner:<8}{len(group):<8}{_fmt(nodes):<18}"
                  f"{_fmt(times):<16}{_fmt(lengths):<14}")

    def _pct_down(base: float, new: float) -> float:
        return (base - new) / base * 100.0 if base else float("nan")

    print("\n--- 仓库图硬指标 verdict（大纲 §6.2：节点 -50%、耗时 -40%、长度 +2% 以内）---")
    wh = summary["warehouse"]
    node_down = _pct_down(_mean(wh["astar"]["nodes"]), _mean(wh["jps"]["nodes"]))
    time_down = _pct_down(_mean(wh["astar"]["times"]), _mean(wh["jps"]["times"]))
    length_up = -_pct_down(_mean(wh["astar"]["lengths"]), _mean(wh["jps"]["lengths"]))
    print(f"扩展节点：{_mean(wh['astar']['nodes']):.1f} -> {_mean(wh['jps']['nodes']):.1f}"
          f"（-{node_down:.1f}%），目标 -{NODE_TARGET:.0f}%："
          f"{'PASS' if node_down >= NODE_TARGET else 'FAIL'}")
    print(f"规划耗时：{_mean(wh['astar']['times']):.2f}ms -> {_mean(wh['jps']['times']):.2f}ms"
          f"（{time_down:+.1f}%），目标 -{TIME_TARGET:.0f}%："
          f"{'PASS' if time_down >= TIME_TARGET else 'FAIL'}")
    print(f"路径长度：{_mean(wh['astar']['lengths']):.2f}m -> {_mean(wh['jps']['lengths']):.2f}m"
          f"（{length_up:+.1f}%），上限 +{LENGTH_LIMIT:.0f}%："
          f"{'PASS' if length_up <= LENGTH_LIMIT else 'FAIL'}")
    if time_down < TIME_TARGET:
        print("耗时未达标时先别改算法口径：如实记下仓库图这一行，"
              "同时看下面随机图那两行的耗时——小图上 jump 的固定开销占比大，"
              "是大图上才拉开差距的典型情况。")

    print("\n--- 随机图（大图上的对照，同一口径）---")
    for label, key in GROUPS[1:]:
        g = summary[key]
        nd = _pct_down(_mean(g['astar']['nodes']), _mean(g['jps']['nodes']))
        td = _pct_down(_mean(g['astar']['times']), _mean(g['jps']['times']))
        lu = -_pct_down(_mean(g['astar']['lengths']), _mean(g['jps']['lengths']))
        print(f"{label}：节点 -{nd:.1f}%、"
              f"耗时 {'-' if td >= 0 else '+'}{abs(td):.1f}%、"
              f"长度 {lu:+.1f}%")

    # 柱状图：扩展节点 A* vs JPS，三组地图并排。
    labels = [label for label, _ in GROUPS]
    astar_nodes = [_mean(summary[key]["astar"]["nodes"]) for _, key in GROUPS]
    jps_nodes = [_mean(summary[key]["jps"]["nodes"]) for _, key in GROUPS]
    x = range(len(labels))
    width = 0.35
    fig, ax = plt.subplots()
    ax.bar([i - width / 2 for i in x], astar_nodes, width, label="A*")
    ax.bar([i + width / 2 for i in x], jps_nodes, width, label="JPS")
    for i, (a, j) in enumerate(zip(astar_nodes, jps_nodes)):
        ax.text(i - width / 2, a, f"{a:.0f}", ha="center", va="bottom", fontsize=9)
        ax.text(i + width / 2, j, f"{j:.0f}", ha="center", va="bottom", fontsize=9)
    ax.set_xticks(list(x))
    ax.set_xticklabels(labels)
    ax.set_ylabel("Expanded nodes")
    ax.set_title("Exp1: expanded nodes (A* vs JPS)")
    ax.legend()
    fig.tight_layout()
    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=150)
    print(f"\n对比图已保存 -> {out_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
