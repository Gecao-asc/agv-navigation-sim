"""仿真主循环 + 重规划状态机（大纲 §4.1、§7，D11 实现）。

主循环每个 dt=0.1s 严格按 §4.1 的 9 步顺序执行。
状态：IDLE → PLANNING → TRACKING ⇄ REPLANNING → ARRIVED / FAILED。
重规划三触发：路径阻断 / DWA 持续受阻 1s / 横向偏离 > 1.0m；
冷却 >= 1.0s，单回合上限 10 次。
"""

from __future__ import annotations

import math

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from src.common.types import Pose
from src.control.kinematics import update_pose
from src.control.pure_pursuit import pure_pursuit_control
from src.maps.grid_map import GridMap
from src.metrics import path_length
from src.planner.jps import JPSPlanner
from src.planner.smoother import smooth_path
from src.maps.warehouse import GOAL, START, build_warehouse_map
from pathlib import Path
from src.local.dwa import DWAPlanner
from check_d9 import target_ahead

class Simulator:
    def __init__(self, *args, **kwargs):
        raise NotImplementedError("TODO (D11)：实现仿真主循环 + 重规划状态机。")

def run_static(grid:GridMap, start, goal):
    result = JPSPlanner().plan(grid, start, goal)
    path, fell_back = smooth_path(grid, result.path)
    dx = path[1][0] - path[0][0]
    dy = path[1][1] - path[0][1]
    theta0 = math.atan2(dy, dx)
    pose = Pose(path[0][0], path[0][1], theta0)
    v_current, omega_current = 0.0, 0.0  
    dwa = DWAPlanner(grid)
    trajectory = [(pose.x, pose.y)]
    t = 0.0
    dt = 0.1
    collided = False  
    while t < 120 and math.hypot(pose.x - goal.x, pose.y - goal.y) >= 0.30:
        v_pp, omega_pp = pure_pursuit_control(pose, path, v_current)   # PP 降级为记录
        local_target = target_ahead(path, pose, 2.0)
        v, omega, blocked = dwa.plan(pose, v_current, omega_current, local_target, [])
        pose = update_pose(pose, v, omega, dt)                          
        v_current, omega_current = v, omega
        trajectory.append((pose.x, pose.y)) 
        t += dt
        if not grid.is_free_world(pose.x, pose.y, inflated = True):
                collided = True   # 记下：这趟是撞停的
                break
    traj_len = path_length(trajectory)   
    path_len = path_length(path)       
    ratio = traj_len / path_len
    max_dev = 0.0
    for tp in trajectory:
        d_min = math.inf
        for a, b in zip(path, path[1:]):
                d_min = min(d_min, _point_segment_distance(tp, a, b))
        max_dev = max(max_dev, d_min)
    fig, ax = plt.subplots(figsize=(10, 8))
    ax.imshow(grid.inflated, cmap="Greys", origin="upper",
        extent=(0, grid.width_m, 0, grid.height_m))
    px = [p[0] for p in path]
    py = [p[1] for p in path]
    ax.plot(px, py, color="tab:blue", linewidth=2.0, label="global path")
    txs = [p[0] for p in trajectory]
    tys = [p[1] for p in trajectory]
    ax.plot(txs, tys, color="tab:orange", linewidth=1.5, label="trajectory")
    ax.scatter([start.x], [start.y], c="green", s=80, marker="o", label="start")
    ax.scatter([goal.x], [goal.y], c="red", s=80, marker="*", label="goal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title("D7: static run (warehouse)")
    ax.legend(loc="upper right")
    ax.set_aspect("equal")
    out_path = Path("results/d7_drive.png")
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=150, bbox_inches="tight")
    plt.close(fig)
    arrived = math.hypot(goal.x - pose.x, goal.y - pose.y) < 0.30
    return {"success": arrived and not collided, "collision": collided,
        "time_s": t, "length_ratio": ratio, "max_deviation_m": max_dev,
        "fell_back": fell_back}
   
        
def _point_segment_distance(p, a, b):
        dx, dy = b[0] - a[0], b[1] - a[1]              # 线段的方向向量
        L2 = dx * dx + dy * dy                          # 段长的平方
        if L2 == 0:                                     # a、b 重合，退化成一个点
            return math.hypot(p[0] - a[0], p[1] - a[1])
        s = ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L2   # 投影比例：p 的影子落在段上几分之几处
        s = max(0.0, min(1.0, s))                       # 夹住：影子跑出段外就钉在端点上
        qx, qy = a[0] + s * dx, a[1] + s * dy           # 线段上离 p 最近的点 q
        return math.hypot(p[0] - qx, p[1] - qy)

if __name__ == "__main__":
    grid = build_warehouse_map()
    start = Pose(*START)
    goal = Pose(*GOAL)
    out = run_static(grid, start, goal)
    for k, v in out.items():
        print(k, "=", v)



