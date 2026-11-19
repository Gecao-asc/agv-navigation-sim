"""D8 自验：DWA 速度采样 + 轨迹预测 + 碰撞淘汰。

用法（在项目根目录 D:\\agv-navigation-sim，(.venv) 终端里）：
    python check_dwa.py
6 个用例全 PASS 再提交 D8；哪个 FAIL 就只看它那一行。
导览 §4 是这些数字的来历；§3 说清单原话为什么改了测法。
"""
import math
import time

from src.common.types import Pose
from src.control.kinematics import update_pose
from src.local.dwa import DWAPlanner
from src.maps.warehouse import build_warehouse_map

grid = build_warehouse_map()
dwa = DWAPlanner(grid)
TARGET = (10.0, 10.0)
results = []


def check(name, ok, detail):
    print(f"[{'PASS' if ok else 'FAIL'}] {name}: {detail}")
    results.append(ok)


def closed_loop(v0, obstacles, steps=200):
    """从 (5,10) 朝东出发，每步 plan + update_pose；返回 (结果, 步数, 最小障碍距离)。"""
    pose = Pose(5.0, 10.0, 0.0)
    v, w = v0, 0.0
    mind = math.inf
    for s in range(steps):
        v, w, blocked = dwa.plan(pose, v, w, TARGET, obstacles)
        if blocked:
            return "blocked", s, mind
        pose = update_pose(pose, v, w, 0.1)
        for (ox, oy, _r) in obstacles:
            mind = min(mind, math.hypot(pose.x - ox, pose.y - oy))
        if math.hypot(pose.x - TARGET[0], pose.y - TARGET[1]) < 0.30:
            return "arrived", s, mind
    return "timeout", steps, mind


# A：开阔走廊——采样数 15~20 组、毫秒级、直行加速
t0 = time.perf_counter()
v, w, blocked = dwa.plan(Pose(5.0, 10.0, 0.0), 0.5, 0.0, TARGET, [])
ms = (time.perf_counter() - t0) * 1000
check("A 开阔采样", dwa.last_sample_count == 20 and abs(v - 0.57) < 1e-9
      and abs(w) < 1e-9 and not blocked and ms < 10,
      f"采样 {dwa.last_sample_count} 组（预期 20），选出 (v={v:.2f}, w={w:.2f})，{ms:.2f}ms")

# B1：全堵墙——x=6、y=8~12 每 0.5m 一个障碍圆，必须停车报 blocked
wall = [(6.0, 8.0 + 0.5 * i, 0.25) for i in range(9)]
v, w, blocked = dwa.plan(Pose(5.0, 10.0, 0.0), 0.5, 0.0, TARGET, wall)
check("B1 全堵墙", blocked and v == 0.0 and w == 0.0,
      f"返回 (v={v}, w={w}, blocked={blocked})，预期 (0, 0, True)")

# B2：离墙 0.6m、从静止——专抓 v=0 陷阱：v=0 当候选会返回 (0, -0.2, False) 原地打转
v, w, blocked = dwa.plan(Pose(5.4, 10.0, 0.0), 0.0, 0.0, TARGET, wall)
check("B2 近墙静止", blocked and v == 0.0 and w == 0.0,
      f"返回 (v={v}, w={w}, blocked={blocked})，预期 (0, 0, True)")

# C：单个障碍 1m 外、带速 0.5——单步绕不开，正确行为是停车（导览 §3.2）
v, w, blocked = dwa.plan(Pose(5.0, 10.0, 0.0), 0.5, 0.0, TARGET, [(6.0, 10.0, 0.25)])
check("C 1m外停车", blocked and v == 0.0 and w == 0.0,
      f"返回 (v={v}, w={w}, blocked={blocked})，预期 (0, 0, True)")

# D：闭环从静止绕过 2m 外障碍——200 步内到达，且全程没撞（最小距离 >= 0.55）
res, steps, mind = closed_loop(0.0, [(7.0, 10.0, 0.25)])
check("D 闭环绕障", res == "arrived" and mind >= 0.55 - 1e-9,
      f"{steps} 步到达（预期约 86 步），最小障碍距离 {mind:.2f}m（碰撞线 0.55m）")

# E：开阔闭环对照——从静止出发，200 步内到达目标
res, steps, mind = closed_loop(0.0, [])
check("E 开阔闭环", res == "arrived",
      f"{steps} 步到达（预期约 74 步）")

print(f"\n{sum(results)}/6 通过" if all(results) else f"\n{sum(results)}/6 通过，先修 FAIL 的用例再往下走")
raise SystemExit(0 if all(results) else 1)
