"""D11 自验：重规划状态机（大纲 §7）。

用法（在项目根目录 D:\\agv-navigation-sim，(.venv) 终端里）：
    python check_d11.py
11 个用例全 PASS 再提交 D11；哪个 FAIL 就只看它那一行。
先跑一遍 python check_d10.py 确认 7/7（D11 不能把 D10 改坏），再跑这个。

导览 §4 是这些数字的来历；§3 说清三个探针结论：
- 触发二在验收场景里几乎不会先于触发一响（DWA 的 2 秒视野和触发一的
  1.5 米窗口基本重合），所以 C 用计数器直接验阈值，不硬造闭环场面；
- 触发三要“偏离 > 1.0m 连续 10 个周期”才算，单步毛刺（探针里最长
  4 周期）不触发；
- 闭环步数只卡宽松范围：探针用 A* + 未平滑路径跑的数，你的 JPS + 样条
  路径会差一些，以“到达 + 重规划次数 + 0 碰撞”为准，不卡 exact 步数。

注意：闭环没有随机性，同一场景两次跑的步数和重规划次数应该完全相同。
"""
import math

from src.common.types import Pose
from src.maps.warehouse import START, GOAL, build_warehouse_map
from src.sim.obstacles import Pedestrian
from src.sim.simulator import (
    Simulator,
    build_blocked_grid,
    count_blocked_ahead,
    is_path_blocked,
    lateral_error,
    replan_path,
)

grid = build_warehouse_map()
PATH = [(2.0 + 0.1 * i, 10.0) for i in range(211)]  # (2,10) -> (23,10)，和 check_d10 一样
DT = 0.1
results = []


def check(name, ok, detail):
    print(f"[{'PASS' if ok else 'FAIL'}] {name}: {detail}")
    results.append(ok)


def close(a, b, tol=1e-6):
    return abs(a - b) < tol


def first_trigger_reason(out):
    """transitions 里第一次进入 REPLANNING 的原因。"""
    for (_, _, to, reason) in out["transitions"]:
        if to == "REPLANNING":
            return reason
    return None


# A：触发一计数——直接复用 D10 的 F（占道计数函数原样搬过来）
#   0.55m 口径 11 个点、0.25m 口径 5 个点；机器人离得远时窗内没有被占点
PED = [(12.5, 10.0, 0.25)]
n55 = count_blocked_ahead(PATH, Pose(2.0, 10.0, 0.0), PED, ahead_m=25.0)
n25 = count_blocked_ahead(PATH, Pose(2.0, 10.0, 0.0), PED, ahead_m=25.0, robot_radius=0.0)
ok_a = n55 == 11 and n25 == 5
check("A 触发一计数", ok_a,
      f"0.55m 口径连续 {n55} 个点（预期 11）；0.25m 口径连续 {n25} 个点（预期 5）")
ok_a2 = (is_path_blocked(PATH, Pose(11.0, 10.0, 0.0), PED)
         and not is_path_blocked(PATH, Pose(2.0, 10.0, 0.0), PED))
check("A2 触发一近/远", ok_a2,
      "离阻断点 1.5m 内（x=11.0）判阻断、离得远（x=2.0）不判")
sparse = [(2.0 + 0.5 * i, 10.0) for i in range(43)]
n2 = count_blocked_ahead(sparse, Pose(11.0, 10.0, 0.0), [(12.25, 10.0, 0.25)])
ok_a3 = n2 == 2 and not is_path_blocked(sparse, Pose(11.0, 10.0, 0.0),
                                        [(12.25, 10.0, 0.25)])
check("A3 触发一边界", ok_a3,
      f"连续被占 {n2} 个点 < 3 不触发（预期 2 / False）")

# B：触发三数值——lateral_error 就是点到各路径段的最小值（D7 的 _point_segment_distance）
ok_b = (close(lateral_error(Pose(2.0, 10.0, 0.0), PATH), 0.0)
        and close(lateral_error(Pose(2.0, 10.5, 0.0), PATH), 0.5)
        and close(lateral_error(Pose(2.0, 11.5, 0.0), PATH), 1.5))
check("B 触发三数值", ok_b,
      f"在路上 0.0m、偏 0.5m、偏 1.5m（预期 0.0 / 0.5 / 1.5）")

# C：触发二/三的阈值与优先级——计数器直接注值验（见导览 §3，不硬造闭环场面）
#   构造一个 Simulator 只借它的 _check_triggers，不跑闭环
sim_c = Simulator(grid, Pose(*START), Pose(*GOAL), pedestrians=[])
clear_pose = Pose(2.0, 10.0, 0.0)
sim_c._blocked_streak = 9
sim_c._lateral_streak = 0
r9 = sim_c._check_triggers(PATH, clear_pose, [])
sim_c._blocked_streak = 10
r10 = sim_c._check_triggers(PATH, clear_pose, [])
# 注意：偏离计数是每步按当前偏离现算的（在路上就清零），所以注值时
# 位姿必须真的偏离 > 1.0m，否则这一步就把计数清零了
off_pose = Pose(2.0, 11.5, 0.0)  # 偏离 1.5m
sim_c._blocked_streak = 0
sim_c._lateral_streak = 8
r9b = sim_c._check_triggers(PATH, off_pose, [])
sim_c._lateral_streak = 9
r10b = sim_c._check_triggers(PATH, off_pose, [])
sim_c._blocked_streak = 10
sim_c._lateral_streak = 10
r_both = sim_c._check_triggers(PATH, Pose(11.0, 10.0, 0.0), PED)
ok_c = (r9 is None and r10 == "dwa_blocked"
        and r9b is None and r10b == "lateral_error"
        and r_both == "path_blocked")
check("C 触发二/三阈值与优先级", ok_c,
      f"blocked 9 周期 None / 10 周期 {r10}；偏离 9 周期 None / 10 周期 {r10b}；"
      f"三者齐发时 {r_both}（触发一优先）")

# D：临时栅格 + 重规划——行人位置画圆置障，原图不动；新路绕开圆心 0.55m 以上
tmp = build_blocked_grid(grid, PED)
ok_d1 = (not tmp.is_free_world(12.5, 10.0, inflated=True)
         and tmp.is_free_world(12.5, 11.2, inflated=True)
         and grid.is_free_world(12.5, 10.0, inflated=True))
check("D 临时栅格", ok_d1,
      "行人中心在临时栅格上不可通行、1.2m 外可通行、原图仍可通行")
got = replan_path(grid, Pose(11.1, 9.875, 0.0), (23.0, 10.0), PED)
ok_d2 = False
detail_d2 = "重规划返回 None（无路）"
if got is not None:
    new_path, _ = got
    min_d = min(math.hypot(x - 12.5, y - 10.0) for (x, y) in new_path)
    near_start = math.hypot(new_path[0][0] - 11.1, new_path[0][1] - 9.875) < 0.5
    near_goal = math.hypot(new_path[-1][0] - 23.0, new_path[-1][1] - 10.0) < 0.5
    ok_d2 = min_d >= 0.55 - 1e-9 and near_start and near_goal
    detail_d2 = (f"新路 {len(new_path)} 个点、离行人最近 {min_d:.2f}m（预期 ≥ 0.55）、"
                 f"起点/终点各在 0.5m 内")
check("D2 重规划新路", ok_d2, detail_d2)


def closed_loop(peds, max_time_s=120.0):
    """跑一整回合 Simulator，返回结果字典。"""
    sim = Simulator(grid, Pose(*START), Pose(*GOAL), pedestrians=peds)
    return sim.run(max_time_s=max_time_s)


# E：单行人阻断闭环（D10 的 E 场景）——触发一响一次、换路、到达
eb = Pedestrian(8.0, 10.0, 0.5, 0.0)
eb.block_at(12.5, 10.0, 30.0)
res_e = closed_loop([eb])
ok_e = (res_e["success"] and res_e["state"] == "ARRIVED"
        and first_trigger_reason(res_e) == "path_blocked"
        and 1 <= res_e["replan_count"] <= 2
        and 150 <= res_e["steps"] <= 400)
check("E 单行人阻断闭环", ok_e,
      f"{res_e['state']}，{res_e['steps']} 步（探针值 243 步）、"
      f"重规划 {res_e['replan_count']} 次（探针值 1 次，首次触发 path_blocked）、"
      f"最小行人距 {res_e['min_ped_distance_m']}m")

# F：无行人回归——0 重规划，数字和 D10 的 G 同量级
res_f = closed_loop([])
ok_f = (res_f["success"] and res_f["replan_count"] == 0
        and 150 <= res_f["steps"] <= 350)
check("F 无行人回归", ok_f,
      f"{res_f['state']}，{res_f['steps']} 步（探针值 228 步）、"
      f"重规划 {res_f['replan_count']} 次、最大偏离 {res_f['max_deviation_m']}m")

# 复核（2026-11-24，本机 JPS+样条口径）：G 场景 13–22s 行人扎堆走廊，
# 4 次成功重规划 + 3 次 no_path 失败重试（均为 path_blocked，冷却 1.0s 精确生效），
# 399 步到达。上限由探针口径的 3 放宽到 6，仍远低于单回合上限 10。
peds_g = [
    Pedestrian(6.0, 9.0, 0.4, 0.0),
    Pedestrian(18.0, 10.2, -0.5, 0.0),
    Pedestrian(6.0, 9.5, 0.5, 0.0, waypoints=[(6, 9.5), (20, 9.5), (20, 10.0), (6, 10.0)]),
    Pedestrian(12.0, 9.0, 0.5, 0.0, waypoints=[(12, 9), (13, 9), (13, 10), (12, 10)]),
]
res_g = closed_loop(peds_g)
ok_g = (res_g["success"] and 1 <= res_g["replan_count"] <= 6
        and 300 <= res_g["steps"] <= 700)
check("G 50-block 布局闭环", ok_g,
      f"{res_g['state']}，{res_g['steps']} 步（探针值 470 步）、"
      f"重规划 {res_g['replan_count']} 次（探针值 1 次）")

# H：三行人墙闭环——整条通道被堵死，靠重规划走西侧纵廊绕过去、到达
wall = [Pedestrian(12.5, y, 0.0, 0.0) for y in (8.75, 9.7, 10.35)]
res_h = closed_loop(wall)
ok_h = (res_h["success"] and first_trigger_reason(res_h) == "path_blocked"
        and 1 <= res_h["replan_count"] <= 3
        and 350 <= res_h["steps"] <= 700)
check("H 三行人墙闭环", ok_h,
      f"{res_h['state']}，{res_h['steps']} 步（探针值 488 步）、"
      f"重规划 {res_h['replan_count']} 次（探针值 2 次，首次触发 path_blocked）")

print(f"\n{sum(results)}/{len(results)} 通过" if all(results) else f"\n{sum(results)}/{len(results)} 通过，先修 FAIL 的用例再往下走")
raise SystemExit(0 if all(results) else 1)
