from __future__ import annotations

import argparse
import csv
import math
import sys
import time
from pathlib import Path

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from src.common.types import Pose
from src.maps.grid_map import GridMap
from src.maps.warehouse import GOAL, START, build_warehouse_map
from src.sim.obstacles import Pedestrian
from src.sim.simulator import Simulator
from src.planner.jps import JPSPlanner

PAIR_SEED = 42
N_PAIRS = 20
MIN_PAIR_DIST_M = 5.0
PED__COUNT = 0
EXP4_COLS = ["pair_id", "seed", "start_x", "start_y", "goal_x", "goal_y",
             "pedestrian_count", "success", "failure_reason", "time_s", "steps",
             "trajectory_length_m", "initial_path_length_m", "length_ratio",
             "replan_count"]

def sample_pairs(rng, grid, n):
    pairs = []
    planner = JPSPlanner()
    n_rows, n_cols = grid.grid.shape
    while len(pairs) < n:
        r1 = int(rng.integers(0, n_rows))
        c1 = int(rng.integers(0, n_cols))
        r2 = int(rng.integers(0, n_rows))
        c2 = int(rng.integers(0, n_cols))
        if not grid.is_free(r1, c1, inflated=True):
            continue                       # 起点不是空格，扔掉
        if not grid.is_free(r2, c2, inflated=True):
            continue                       # 终点不是空格，扔掉
        sx, sy = grid.grid_to_world(r1, c1)
        gx, gy = grid.grid_to_world(r2, c2)
        if math.hypot(gx - sx, gy - sy) < MIN_PAIR_DIST_M:
            continue                       # 离得太近（< 5m），扔掉
        res = planner.plan(grid, Pose(sx, sy), Pose(gx, gy))
        if not res.success:
            continue                       # JPS 规划不成功，扔掉
        if (sx, sy, gx, gy) in pairs:
           continue                       # 和已收的对子撞了，扔掉
        pairs.append((sx, sy, gx, gy))     # 三关全过，才收进列表
    return pairs

def run_one(pair_id, start, goal, grid) -> dict:
    sx, sy = start
    gx, gy = goal
    sim = Simulator(grid, Pose(sx, sy, 0.0), Pose(gx, gy, 0.0),
                    pedestrians=[], enable_replan=True)
    out = sim.run(max_time_s=120.0)
    ratio = (out["trajectory_length_m"]/out["initial_path_length_m"]
              if out["success"] else "")
    return {
                "pair_id":pair_id,
                "seed": PAIR_SEED,
                "start_x":f"{sx:.3f}",
                "start_y":f"{sy:.3f}",
                "goal_x":f"{gx:.3f}",
                "goal_y":f"{gy:.3f}",
                "pedestrian_count":0,
                "success":out["success"],
                "failure_reason":out["failure_reason"] or "",
                "time_s":f'{out["time_s"]:.1f}' if out["success"] else "",
                "steps":out["steps"] if out["success"] else "",
                "trajectory_length_m":f'{out["trajectory_length_m"]:.2f}',
                "initial_path_length_m":f'{out["initial_path_length_m"]:.2f}',
                "length_ratio":f"{ratio:.3f}" if out["success"] else "",
                "replan_count":out["replan_count"],
            }

def main():
    parser = argparse.ArgumentParser(description="实验四：随机起终点对端到端（全系统、无行人）")
    parser.add_argument("--pairs", type=int, default=20)
    parser.add_argument("--seed", type=int, default=PAIR_SEED)
    parser.add_argument("--out", default="results/exp4_end_to_end.csv")
    args = parser.parse_args()

    grid = build_warehouse_map()
    rng = np.random.default_rng(args.seed)
    pairs = sample_pairs(rng, grid, args.pairs)
    rows = []
    t0 = time.perf_counter()
    for pair_id, (sx, sy, gx, gy) in enumerate(pairs):
        t_row = time.perf_counter()
        rows.append(run_one(pair_id, (sx, sy), (gx, gy), grid))
        print(f"[{len(rows)}/{len(pairs)}] pair {pair_id} "
              f"({sx:.2f}, {sy:.2f}) -> ({gx:.2f}, {gy:.2f}) "
              f"用时 {time.perf_counter() - t_row:.1f}s", flush=True)

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with out_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=EXP4_COLS)
        writer.writeheader()
        writer.writerows(rows)
    print(f"\n写出 {out_path}：{len(rows)} 行，总耗时 {time.perf_counter() - t0:.1f}s")

    ok = [r for r in rows if r["success"]]
    mean_time = (sum(float(r["time_s"]) for r in ok) / len(ok)
                 if ok else float("nan"))
    mean_ratio = (sum(float(r["length_ratio"]) for r in ok) / len(ok)
                  if ok else float("nan"))
    print(f"总成功率：{len(ok)}/{len(rows)}（{len(ok) / len(rows):.0%}）")
    print(f"平均行驶时间：{mean_time:.1f}s（成功行）")
    print(f"平均长度比：{mean_ratio:.3f}（成功行）")

if __name__ == "__main__":
    main()
    
