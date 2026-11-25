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

PED_COUNTS = (2, 4, 6)
GROUPS = ("dwa_only", "dwa_replan")
EXP3_COLS = ["group", "pedestrian_count", "seed", "success", "failure_reason",
             "time_s", "steps", "replan_count", "replan_failures",
             "min_ped_distance_m", "collisions"]

def make_pedestrians(rng: np.random.Generator, n: int, grid: GridMap) -> list[Pedestrian]:
     peds = []
     for i in range(n):                 # ← 外层循环：第 i 个人
        n_rows, n_cols = grid.grid.shape
        while True:
            row = int(rng.integers(0, n_rows))
            col = int(rng.integers(0, n_cols))
            if not grid.is_free(row, col, inflated=True):
                continue                      # 抽到障碍/膨胀区，回炉
            x, y = grid.grid_to_world(row, col)
            if math.hypot(x - START[0], y - START[1]) < 2.0:
                continue                      # 离起点太近，回炉
            if math.hypot(x - GOAL[0], y - GOAL[1]) < 2.0:
                continue                      # 离终点太近，回炉
            break      

        while True:
            row = int(rng.integers(0, n_rows))
            col = int(rng.integers(0, n_cols))
            if not grid.is_free(row, col, inflated=True):
                continue
            tx, ty = grid.grid_to_world(row, col)
            if 4.0 <= math.hypot(tx - x, ty - y) <= 10.0:
                break
        v = rng.uniform(0.3,0.6)
        d = math.hypot(tx - x, ty - y)        
        vx, vy = v*(tx - x)/d, v*(ty - y)/d
        
        peds.append(Pedestrian(x, y, vx, vy, waypoints=[(x, y), (tx, ty)]))
     return peds

def run_one(group, ped_count, seed, grid:GridMap) -> dict:
    rng = np.random.default_rng(seed * 100 + ped_count)
    peds = make_pedestrians(rng, ped_count, grid)
    sim = Simulator(grid, Pose(*START), Pose(*GOAL), pedestrians=peds, 
                    enable_replan=(group == "dwa_replan"))
    out = sim.run(max_time_s=120.0)
    return {
                "group":group,
                "pedestrian_count":ped_count,
                "seed":seed,
                "success":out["success"],
                "failure_reason":out["failure_reason"] or "",
                "time_s":f'{out["time_s"]:.1f}' if out["success"] else "",
                "steps":out["steps"] if out["success"] else "",
                "replan_count":out["replan_count"],
                "replan_failures":out["replan_failures"],
                "min_ped_distance_m":(f'{out["min_ped_distance_m"]:.3f}'
                                       if out["min_ped_distance_m"] is not None else ""),
                "collisions": 1 if (out["failure_reason"] or "").startswith("collision") else 0,
            }

def main():
    parser = argparse.ArgumentParser(description="实验三：仅 DWA vs DWA+重规划")
    parser.add_argument("--seeds", type=int, default=20)
    parser.add_argument("--ped-counts", default="2,4,6")
    parser.add_argument("--out", default="results/exp3_dynamic.csv")
    args = parser.parse_args()

    ped_counts = tuple(int(s) for s in args.ped_counts.split(","))
    grid = build_warehouse_map()
    total = len(GROUPS) * len(ped_counts) * args.seeds
    rows = []
    t0 = time.perf_counter()
    for ped_count in ped_counts:
        for seed in range(args.seeds):
            for group in GROUPS:
                t_row = time.perf_counter()
                rows.append(run_one(group, ped_count, seed, grid))
                print(f"[{len(rows)}/{total}] {group} 行人 {ped_count} seed {seed} "
                      f"用时 {time.perf_counter() - t_row:.1f}s", flush=True)

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with out_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=EXP3_COLS)
        writer.writeheader()
        writer.writerows(rows)
    elapsed = time.perf_counter() - t0
    print(f"\n写出 {out_path}：{len(rows)} 行，总耗时 {elapsed:.1f}s"
          f"（平均每行 {elapsed / len(rows):.1f}s）")

    print("\n实验三汇总（成功率 = 成功行/总行；均值只对成功行算）：")
    for ped_count in ped_counts:
        for group in GROUPS:
            g = [r for r in rows
                 if r["pedestrian_count"] == ped_count and r["group"] == group]
            ok = [r for r in g if r["success"]]
            rate = len(ok) / len(g) if g else 0.0
            mean_time = (sum(float(r["time_s"]) for r in ok) / len(ok)
                         if ok else float("nan"))
            mean_replan = (sum(r["replan_count"] for r in ok) / len(ok)
                           if ok else float("nan"))
            mean_dist = (sum(float(r["min_ped_distance_m"]) for r in ok) / len(ok)
                         if ok else float("nan"))
            coll = sum(r["collisions"] for r in g)
            print(f"行人 {ped_count} {group}：成功率 {rate:.0%}，"
                  f"平均到达 {mean_time:.1f}s，平均重规划 {mean_replan:.2f}，"
                  f"平均最小障碍距 {mean_dist:.3f}m，碰撞 {coll}")

if __name__ == "__main__":
    main()


