"""D12 核对：开关对照 + 实验三、四 CSV 核对（大纲 §9、D12 清单）。

用法（在项目根目录 D:\\agv-navigation-sim，(.venv) 终端里）：
    python check_d12.py                  # 开关对照 A + CSV 核对 B（默认 --seeds 20、20 对起终点）
    python check_d12.py --seeds 2        # 冒烟之后先用它核 12 行小表
    python check_d12.py --skip-switch    # 批量跑完后只核 CSV，不重跑墙场景对照

顺序：先做 §1 的 simulator.py 改动（开关 + 两个新字段）并确认 check_d11 仍 11/11，
再跑这个脚本的 A 部分验开关；批量跑完后跑 B 部分核 CSV。
A 部分要跑两回合闭环（关的那回合要跑满 120 秒仿真时间才超时），约 1–2 分钟；
B 部分只读 CSV，瞬间完成。

注意：A 部分在沙箱里跑不了（工作室的 simulator.py 还是 D11 的桩），
第一次真跑在你本机；它是按 D11 锁死的接口写的（Simulator、Pedestrian、
build_warehouse_map，和 check_d11.py 用的同一批签名）。
"""

from __future__ import annotations

import argparse
import csv
import statistics
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
results: list[bool] = []


def check(name, ok, detail):
    print(f"[{'PASS' if ok else 'FAIL'}] {name}: {detail}")
    results.append(bool(ok))


def _f(row, key):
    """CSV 里的数字列：空串 -> None，否则 float。"""
    v = (row.get(key) or "").strip()
    return None if v == "" else float(v)


def _mean(xs):
    return statistics.mean(xs) if xs else None


def _fmt(x, nd=1):
    return f"{x:.{nd}f}" if x is not None else "-"


# ---------------------------------------------------------------- A. 开关对照
def part_a_switch():
    """三行人墙：关重规划应超时失败，开重规划应到达（D11 探针值）。"""
    print("== A. 开关对照（三行人墙，check_d11 的 H 场景）==")
    try:
        from src.common.types import Pose
        from src.maps.warehouse import GOAL, START, build_warehouse_map
        from src.sim.obstacles import Pedestrian
        from src.sim.simulator import Simulator
        grid = build_warehouse_map()
        wall = [Pedestrian(12.5, y, 0.0, 0.0) for y in (8.75, 9.7, 10.35)]
        off = Simulator(grid, Pose(*START), Pose(*GOAL),
                        pedestrians=wall, enable_replan=False).run(max_time_s=120.0)
    except NotImplementedError as exc:
        print(f"[SKIP] A 开关对照：{exc}——先做完 D11 再跑 A 部分，B 部分继续。")
        return
    check("A1 关重规划超时",
          (not off["success"]) and off["failure_reason"] == "timeout"
          and off["replan_count"] == 0 and off["steps"] >= 1100,
          f"{off['state']}，{off['steps']} 步（探针值 1201 步超时）、"
          f"重规划 {off['replan_count']} 次、原因 {off['failure_reason']}")

    on = Simulator(grid, Pose(*START), Pose(*GOAL),
                   pedestrians=wall).run(max_time_s=120.0)
    check("A2 开重规划到达",
          on["success"] and on["state"] == "ARRIVED"
          and 1 <= on["replan_count"] <= 3 and 350 <= on["steps"] <= 700,
          f"{on['state']}，{on['steps']} 步（探针值 488 步）、"
          f"重规划 {on['replan_count']} 次（探针值 2 次）")


# ---------------------------------------------------------------- B. CSV 核对
EXP3_COLS = ["group", "pedestrian_count", "seed", "success", "failure_reason",
             "time_s", "steps", "replan_count", "replan_failures",
             "min_ped_distance_m", "collisions"]
EXP4_COLS = ["pair_id", "seed", "start_x", "start_y", "goal_x", "goal_y",
             "pedestrian_count", "success", "failure_reason", "time_s", "steps",
             "trajectory_length_m", "initial_path_length_m", "length_ratio",
             "replan_count"]


def _read_csv(path):
    if not path.exists():
        return None, f"文件不存在：{path}——先跑对应的实验脚本"
    with path.open(encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    return rows, None


def part_b_exp3(results_dir: Path, seeds: int):
    print(f"\n== B1. 实验三 CSV（{seeds} 个种子，预期 {2 * 3 * seeds} 行）==")
    rows, err = _read_csv(results_dir / "exp3_dynamic.csv")
    if rows is None:
        check("B1 实验三 CSV 存在", False, err)
        return
    check("B1 实验三 CSV 列齐全", all(c in (rows[0] if rows else {}) for c in EXP3_COLS),
          f"共 {len(rows)} 行，列：{','.join(rows[0].keys()) if rows else '(空)'}")
    check("B1 实验三行数", len(rows) == 2 * 3 * seeds,
          f"实际 {len(rows)} 行，预期 {2 * 3 * seeds} 行（2 组 × 3 档 × {seeds} 种子）")

    seen = set()
    for r in rows:
        seen.add((r["group"], r["pedestrian_count"], r["seed"]))
    missing = [(g, p, s) for g in ("dwa_only", "dwa_replan")
               for p in ("2", "4", "6") for s in range(seeds)
               if (g, p, str(s)) not in seen]
    check("B1 实验三配对完整", not missing,
          "每档每种子两组都在" if not missing else f"缺 {len(missing)} 组，如 {missing[:3]}")

    ctrl = [r for r in rows if r["group"] == "dwa_only"]
    bad_switch = [r for r in ctrl
                  if r["replan_count"] != "0"
                  or r["failure_reason"] == "replan_exceeded"]
    check("B1 对照组开关真生效", not bad_switch,
          f"对照组 {len(ctrl)} 行 replan_count 全 0、无 replan_exceeded"
          if not bad_switch else f"{len(bad_switch)} 行开关没生效，如 {bad_switch[:2]}")

    bad_cells = []
    for r in rows:
        ok_time = (_f(r, "time_s") is not None) == (r["success"] == "True")
        ok_steps = (_f(r, "steps") is not None) == (r["success"] == "True")
        want_coll = 1 if r["failure_reason"].startswith("collision") else 0
        ok_coll = r["collisions"] == str(want_coll)
        if not (ok_time and ok_steps and ok_coll):
            bad_cells.append(r)
    check("B1 实验三单元格自洽", not bad_cells,
          "成功行有 time/steps、失败行留空、collisions 与 failure_reason 一致"
          if not bad_cells else f"{len(bad_cells)} 行不一致，如 {bad_cells[:2]}")

    print("\n  实验三汇总（成功率 = 成功行 / 总行；均值只对成功行算）：")
    print(f"  {'行人':<6}{'组':<11}{'成功率':<10}{'平均到达(s)':<13}"
          f"{'平均重规划':<11}{'平均最小障碍距(m)':<16}{'碰撞':<6}")
    for ped in ("2", "4", "6"):
        for group in ("dwa_only", "dwa_replan"):
            g = [r for r in rows if r["pedestrian_count"] == ped and r["group"] == group]
            ok = [r for r in g if r["success"] == "True"]
            rate = f"{len(ok)}/{len(g)}" if g else "-"
            print(f"  {ped:<6}{group:<11}{rate:<10}"
                  f"{_fmt(_mean([_f(r, 'time_s') for r in ok])):<13}"
                  f"{_fmt(_mean([_f(r, 'replan_count') for r in ok])):<11}"
                  f"{_fmt(_mean([_f(r, 'min_ped_distance_m') for r in ok]), 3):<16}"
                  f"{sum(int(r['collisions']) for r in g):<6}")


def part_b_exp4(results_dir: Path, pairs: int):
    print(f"\n== B2. 实验四 CSV（预期 {pairs} 行）==")
    rows, err = _read_csv(results_dir / "exp4_end_to_end.csv")
    if rows is None:
        check("B2 实验四 CSV 存在", False, err)
        return
    check("B2 实验四 CSV 列齐全", all(c in (rows[0] if rows else {}) for c in EXP4_COLS),
          f"共 {len(rows)} 行，列：{','.join(rows[0].keys()) if rows else '(空)'}")
    check("B2 实验四行数", len(rows) == pairs,
          f"实际 {len(rows)} 行，预期 {pairs} 行（{pairs} 对起终点）")

    keys = [(r["start_x"], r["start_y"], r["goal_x"], r["goal_y"]) for r in rows]
    check("B2 实验四对子不重复", len(set(keys)) == len(keys),
          f"{len(set(keys))} 对不重复的起终点" if len(set(keys)) == len(keys)
          else "有重复对子——抽对子时没去重或种子不对")

    bad_ratio = []
    for r in rows:
        if r["success"] != "True":
            continue
        traj, init, ratio = (_f(r, "trajectory_length_m"),
                             _f(r, "initial_path_length_m"), _f(r, "length_ratio"))
        if None in (traj, init, ratio) or abs(traj / init - ratio) > 0.01:
            bad_ratio.append(r["pair_id"])
    check("B2 实验四长度比自洽", not bad_ratio,
          "每行 length_ratio = trajectory / initial（误差 < 0.01）"
          if not bad_ratio else f"对子 {bad_ratio} 的比值对不上两列相除")

    ok = [r for r in rows if r["success"] == "True"]
    print("\n  实验四汇总行（进 README 和简历的数字）：")
    print(f"  总成功率：{len(ok)} / {len(rows)}"
          + (f" ({100 * len(ok) / len(rows):.1f}%)" if rows else ""))
    print(f"  平均行驶时间：{_fmt(_mean([_f(r, 'time_s') for r in ok]))} s（成功行）")
    print(f"  平均长度比：{_fmt(_mean([_f(r, 'length_ratio') for r in ok]), 3)}（成功行）")
    print(f"  重规划总次数：{sum(int(r['replan_count']) for r in rows)} 次（{pairs} 对合计）")


def main() -> int:
    parser = argparse.ArgumentParser(description="D12 核对：开关对照 + 实验三、四 CSV 核对")
    parser.add_argument("--seeds", type=int, default=20, help="实验三种子个数（默认 20）")
    parser.add_argument("--pairs", type=int, default=20, help="实验四起终点对数（默认 20）")
    parser.add_argument("--results-dir", default="results", help="CSV 所在目录（默认 results）")
    parser.add_argument("--skip-switch", action="store_true", help="跳过 A 部分开关对照，只核 CSV")
    args = parser.parse_args()

    results_dir = (ROOT / args.results_dir) if not Path(args.results_dir).is_absolute() \
        else Path(args.results_dir)
    if not args.skip_switch:
        part_a_switch()
    part_b_exp3(results_dir, args.seeds)
    part_b_exp4(results_dir, args.pairs)

    print(f"\n{sum(results)}/{len(results)} 通过" if all(results)
          else f"\n{sum(results)}/{len(results)} 通过，先修 FAIL 的项再提交 D12")
    return 0 if all(results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
