"""D9 自验：DWA 三项评价函数 + 接入主循环。

用法（在项目根目录 D:\\agv-navigation-sim，(.venv) 终端里）：
    python check_d9.py
7 个用例全 PASS 再提交 D9；哪个 FAIL 就只看它那一行。
导览 §4 是这些数字的来历；§3 说清单原话为什么改了取目标点的办法。

注意：C、D 两个闭环用例里，局部目标点是 path 上前方 2.0m 的点
（导览 §2.3），不是 PP 的 Ld 追踪点——两个点的作用不一样，别混用。
"""
import math
import time

from src.common.types import Pose
from src.control.kinematics import update_pose
from src.local.dwa import DWAPlanner
from src.maps.warehouse import build_warehouse_map

grid = build_warehouse_map()
dwa = DWAPlanner(grid)
PATH = [(2.0 + 0.1 * i, 10.0) for i in range(211)]  # (2,10) -> (23,10)
GOAL = (23.0, 10.0)
results = []


def check(name, ok, detail):
    print(f"[{'PASS' if ok else 'FAIL'}] {name}: {detail}")
    results.append(ok)


def target_ahead(path, pose, ahead_m=2.0):
    """path 上离机器人最近的点，再往前找第一个距离 >= ahead_m 的点。"""
    best_i, best_d = 0, math.inf
    for i, (px, py) in enumerate(path):
        d = math.hypot(px - pose.x, py - pose.y)
        if d < best_d:
            best_d, best_i = d, i
    for i in range(best_i, len(path)):
        if math.hypot(path[i][0] - pose.x, path[i][1] - pose.y) >= ahead_m:
            return path[i]
    return path[-1]


def closed_loop(start, obstacles, max_steps=1200):
    """PP+DWA 闭环：每步取 2m 外目标点、调 DWA、调运动学。返回 (结果, 步数, 最大偏离, 最小障碍距离, blocked 次数)。"""
    pose = Pose(start[0], start[1], 0.0)
    v, w = 0.0, 0.0
    max_dev = 0.0
    mind = math.inf
    blocked_n = 0
    for s in range(max_steps):
        lt = target_ahead(PATH, pose, 2.0)
        v, w, blocked = dwa.plan(pose, v, w, lt, obstacles)
        if blocked:
            blocked_n += 1
            if blocked_n >= 10:
                return "blocked", s, max_dev, mind, blocked_n
            v, w = 0.0, 0.0
            continue
        pose = update_pose(pose, v, w, 0.1)
        max_dev = max(max_dev, abs(pose.y - 10.0))
        if not grid.is_free_world(pose.x, pose.y, inflated=True):
            return "collision", s, max_dev, mind, blocked_n
        for (ox, oy, _r) in obstacles:
            mind = min(mind, math.hypot(pose.x - ox, pose.y - oy))
        if math.hypot(pose.x - GOAL[0], pose.y - GOAL[1]) < 0.30:
            return "arrived", s, max_dev, mind, blocked_n
    return "timeout", max_steps, max_dev, mind, blocked_n


# A：开阔走廊单步——采样 20 组、毫秒级、选满速直行（和 D8 的 A 同一个数）
t0 = time.perf_counter()
v, w, blocked = dwa.plan(Pose(5.0, 10.0, 0.0), 0.5, 0.0, (10.0, 10.0), [])
ms = (time.perf_counter() - t0) * 1000
check("A 开阔采样", dwa.last_sample_count == 20 and abs(v - 0.57) < 1e-9
      and abs(w) < 1e-9 and not blocked and ms < 10,
      f"采样 {dwa.last_sample_count} 组（预期 20），选出 (v={v:.2f}, w={w:.2f})，{ms:.2f}ms")

# B1：heading 是“往目标方向的进度”——2m 的快轨迹 heading 应为 1.0，0.2m 的慢轨迹只有 0.1
traj_fast = [(2.0 + 0.1 * i, 10.0) for i in range(1, 21)]
traj_slow = [(2.0 + 0.01 * i, 10.0) for i in range(1, 21)]
s_fast = dwa._evaluate(traj_fast, 1.0, (10.0, 10.0), [], Pose(2.0, 10.0, 0.0))
s_slow = dwa._evaluate(traj_slow, 0.1, (10.0, 10.0), [], Pose(2.0, 10.0, 0.0))
check("B1 heading 进度", abs(s_fast[1] - 1.0) < 0.05 and abs(s_slow[1] - 0.1) < 0.05
      and s_fast[0] - s_slow[0] > 0.3,
      f"快轨迹 heading={s_fast[1]:.2f}（预期 1.0），慢轨迹 heading={s_slow[1]:.2f}（预期 0.1），"
      f"总分差 {s_fast[0] - s_slow[0]:.2f}")

# B2：clearance 是轨迹到障碍的最小净空——同一个轨迹，有障碍圆在旁边时 clearance 应从 1.0 跌到 0.25
traj_west = [(2.5 - 0.05 * i, 10.0) for i in range(1, 21)]
s_free = dwa._evaluate(traj_west, 0.5, (0.5, 10.0), [], Pose(2.5, 10.0, 0.0))
s_near = dwa._evaluate(traj_west, 0.5, (0.5, 10.0), [(2.0, 10.8, 0.25)],
                       Pose(2.5, 10.0, 0.0))
check("B2 clearance 净空", abs(s_free[2] - 1.0) < 0.05 and abs(s_near[2] - 0.25) < 0.05,
      f"无障碍 clearance={s_free[2]:.2f}（预期 1.0），有障碍 clearance={s_near[2]:.2f}（预期 0.25）")

# B3：velocity 是线速度归一化——同一条轨迹，v=1.0 比 v=0.2 总分高 0.16
s_v1 = dwa._evaluate(traj_fast, 1.0, (10.0, 10.0), [], Pose(2.0, 10.0, 0.0))
s_v2 = dwa._evaluate(traj_fast, 0.2, (10.0, 10.0), [], Pose(2.0, 10.0, 0.0))
check("B3 velocity 归一化", abs(s_v1[3] - 1.0) < 1e-9 and abs(s_v2[3] - 0.2) < 1e-9
      and abs((s_v1[0] - s_v2[0]) - 0.16) < 0.02,
      f"velocity 1.0 vs 0.2，总分差 {s_v1[0] - s_v2[0]:.2f}（预期 0.16）")

# C：闭环无障碍——233 步左右到达，偏离来自走廊居中（约 0.41m），0 碰撞
# 偏离下限 0.2m 是有意的：静态净空项会把车推向走廊中央；偏离 ≈0 说明静态净空没接上
res, steps, dev, mind, bn = closed_loop((2.0, 10.0), [])
check("C 闭环无障碍", res == "arrived" and steps <= 400 and 0.2 < dev < 0.6 and bn == 0,
      f"{res}，{steps} 步（预期约 233 步）、{steps * 0.1:.1f}s，最大偏离 {dev:.2f}m，blocked {bn} 次")

# D：闭环正前方障碍——绕过去，最小障碍距离应 >= 0.70m（D8 是贴着 0.55m 过的）
res, steps, dev, mind, bn = closed_loop((2.0, 10.0), [(12.0, 10.0, 0.25)])
check("D 闭环绕障", res == "arrived" and steps <= 500 and mind >= 0.70 - 1e-9,
      f"{res}，{steps} 步（预期约 313 步）、{steps * 0.1:.1f}s，最小障碍距离 {mind:.2f}m（D8 是 0.55m）")

# E：回归——全堵墙仍报 blocked（D8 的 B1/B2，评价函数不能把硬淘汰冲掉）
wall = [(6.0, 8.0 + 0.5 * i, 0.25) for i in range(9)]
v1, w1, b1 = dwa.plan(Pose(5.0, 10.0, 0.0), 0.5, 0.0, (10.0, 10.0), wall)
v2, w2, b2 = dwa.plan(Pose(5.4, 10.0, 0.0), 0.0, 0.0, (10.0, 10.0), wall)
check("E 全堵墙回归", b1 and b2 and v1 == 0.0 and v2 == 0.0,
      f"带速 {b1}、近墙静止 {b2}，均应为 (0, 0, True)")

print(f"\n{sum(results)}/7 通过" if all(results) else f"\n{sum(results)}/7 通过，先修 FAIL 的用例再往下走")
raise SystemExit(0 if all(results) else 1)
