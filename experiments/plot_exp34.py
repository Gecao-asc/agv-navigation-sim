"""D12 实验三、四画图（大纲 §9）：只读 results/ 里的 CSV，不跑仿真。

图一 results/exp3_success.png：实验三成功率分组柱状图；
图二 results/exp4_summary.png：实验四汇总小表。
图上文字一律英文（matplotlib 默认字体没有中文字）。
"""

from __future__ import annotations

import argparse
import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

GROUPS = (("dwa_only", "DWA only", "tab:gray"),
          ("dwa_replan", "DWA + Replanning", "tab:blue"))


def _read_rows(csv_path):
    with open(csv_path, encoding="utf-8") as f:
        return list(csv.DictReader(f))


def plot_exp3(csv_path="results/exp3_dynamic.csv", out="results/exp3_success.png"):
    rows = _read_rows(csv_path)
    ped_counts = sorted({int(r["pedestrian_count"]) for r in rows})
    rates = {}
    for group, _, _ in GROUPS:
        for ped in ped_counts:
            g = [r for r in rows
                 if r["group"] == group and int(r["pedestrian_count"]) == ped]
            ok = [r for r in g if r["success"] == "True"]
            rates[(group, ped)] = 100.0 * len(ok) / len(g) if g else 0.0

    xs = list(range(len(ped_counts)))
    width = 0.35
    fig, ax = plt.subplots(figsize=(8, 5))
    for j, (group, label, color) in enumerate(GROUPS):
        bars = ax.bar([x + (j - 0.5) * width for x in xs],
                      [rates[(group, ped)] for ped in ped_counts],
                      width=width, label=label, color=color)
        ax.bar_label(bars, fmt="%.1f", padding=2, fontsize=9)
    ax.set_xticks(xs)
    ax.set_xticklabels([str(ped) for ped in ped_counts])
    ax.set_xlabel("Pedestrian count")
    ax.set_ylabel("Success rate (%)")
    ax.set_ylim(0, 112)
    ax.set_yticks(range(0, 101, 20))
    ax.set_title("Exp3: success rate vs pedestrian count")
    ax.legend(loc="lower left")
    Path(out).parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=150, bbox_inches="tight")
    plt.close(fig)
    print(f"已写 {out}（读入 {len(rows)} 行）")


def plot_exp4(csv_path="results/exp4_end_to_end.csv", out="results/exp4_summary.png"):
    rows = _read_rows(csv_path)
    ok = [r for r in rows if r["success"] == "True"]
    rate = 100.0 * len(ok) / len(rows) if rows else 0.0
    mean_time = (sum(float(r["time_s"]) for r in ok) / len(ok)
                 if ok else float("nan"))
    mean_ratio = (sum(float(r["length_ratio"]) for r in ok) / len(ok)
                  if ok else float("nan"))

    fig, ax = plt.subplots(figsize=(7, 2.8))
    ax.axis("off")
    ax.set_title("Exp4: end-to-end summary", pad=12)
    table = ax.table(
        cellText=[["Success rate", f"{len(ok)} / {len(rows)} ({rate:.1f}%)"],
                  ["Mean travel time (s)", f"{mean_time:.1f}"],
                  ["Mean length ratio", f"{mean_ratio:.3f}"]],
        colWidths=[0.55, 0.45],
        loc="center",
    )
    table.auto_set_font_size(False)
    table.set_fontsize(11)
    table.scale(1.0, 1.6)
    ax.text(0.5, 0.02, f"{len(rows)} start-goal pairs, no pedestrians, "
                       f"full system on",
            ha="center", fontsize=9, transform=ax.transAxes)
    Path(out).parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=150, bbox_inches="tight")
    plt.close(fig)
    print(f"已写 {out}（读入 {len(rows)} 行）")


def main():
    parser = argparse.ArgumentParser(description="D12 实验三、四画图（只读 CSV）")
    parser.add_argument("--exp3", default="results/exp3_dynamic.csv")
    parser.add_argument("--exp4", default="results/exp4_end_to_end.csv")
    args = parser.parse_args()
    plot_exp3(args.exp3)
    plot_exp4(args.exp4)


if __name__ == "__main__":
    main()