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
from src.sim.obstacles import Pedestrian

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

def _densify_path(path, spacing_m=0.1):
    if len(path) < 2:
        return path
    dense = [path[0]]
    for a, b in zip(path, path[1:]):
        seg_len = math.hypot(b[0] - a[0], b[1] - a[1])
        m = max(1, math.ceil(seg_len / spacing_m))
        for k in range(1, m):
            t = k / m
            dense.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
        dense.append(b)
    return dense

def run_static(grid:GridMap, start, goal):
    result = JPSPlanner().plan(grid, start, goal)
    path, fell_back = smooth_path(grid, result.path)
    path = _densify_path(path)

    dx = path[1][0] - path[0][0]
    dy = path[1][1] - path[0][1]
    theta0 = math.atan2(dy, dx)
    pose = Pose(path[0][0], path[0][1], theta0)
    v_current, omega_current = 0.0, 0.0  
    dwa = DWAPlanner(grid)
    pedestrians = [
    Pedestrian(4.0, 9.0, 0.4, 0.0),
    Pedestrian(20.0, 10.2, -0.4, 0.0),
    Pedestrian(12.5, 9.0, 0.0, 0.5, waypoints=[(12.5, 9.0), (12.5, 14.0)]),
    Pedestrian(18.5, 9.0, 0.0, 0.4),
]
    collided_ped = False

    trajectory = [(pose.x, pose.y)]
    t = 0.0
    dt = 0.1
    collided = False  
    while t < 120 and math.hypot(pose.x - goal.x, pose.y - goal.y) >= 0.30:
        for p in pedestrians:                      # ← 新增：先更新行人
            p.update(dt, grid)
        obstacles = [p.circle() for p in pedestrians] 
        v_pp, omega_pp = pure_pursuit_control(pose, path, v_current)   # PP 降级为记录
        local_target = target_ahead(path, pose, 2.0)
        v, omega, blocked = dwa.plan(pose, v_current, omega_current, local_target, obstacles)
        pose = update_pose(pose, v, omega, dt)                          
        v_current, omega_current = v, omega
        trajectory.append((pose.x, pose.y)) 
        t += dt
        if not grid.is_free_world(pose.x, pose.y, inflated = True):
                collided = True   # 记下：这趟是撞停的
                break
        for p in pedestrians:
            px, py = p.position
            if math.hypot(pose.x - px, pose.y - py) < 0.55:
                collided_ped = True
                break
        if collided_ped:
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
    ax.set_title("D10: dynamic run (warehouse)")
    ax.legend(loc="upper right")
    ax.set_aspect("equal")
    out_path = Path("results/d10_drive.png")
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=150, bbox_inches="tight")
    plt.close(fig)
    arrived = math.hypot(goal.x - pose.x, goal.y - pose.y) < 0.30
    return {"success": arrived and not collided and not collided_ped, "collision": collided,
        "time_s": t, "length_ratio": ratio, "max_deviation_m": max_dev,
        "fell_back": fell_back, "collision_pedestrian": collided_ped}
           
def _point_segment_distance(p, a, b):
        dx, dy = b[0] - a[0], b[1] - a[1]              # 线段的方向向量
        L2 = dx * dx + dy * dy                          # 段长的平方
        if L2 == 0:                                     # a、b 重合，退化成一个点
            return math.hypot(p[0] - a[0], p[1] - a[1])
        s = ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L2   # 投影比例：p 的影子落在段上几分之几处
        s = max(0.0, min(1.0, s))                       # 夹住：影子跑出段外就钉在端点上
        qx, qy = a[0] + s * dx, a[1] + s * dy           # 线段上离 p 最近的点 q
        return math.hypot(p[0] - qx, p[1] - qy)

def count_blocked_ahead(path, pose:Pose, obstacles, ahead_m = 1.5, robot_radius = 0.30):
     best_i, best_d = 0, math.inf
     for i, (px, py) in enumerate(path):
        d = math.hypot(px - pose.x, py - pose.y)
        if d < best_d:
            best_d, best_i = d, i
     best = cur = 0
     for i in range(best_i, len(path)):
         flag = False
         if math.hypot(path[i][0] - pose.x, path[i][1] - pose.y) > ahead_m:
                 break
         for (ox, oy, ob_r) in obstacles:
            if math.hypot(path[i][0] - ox, path[i][1] - oy) < ob_r + robot_radius:
                flag = True
         if flag:
              cur += 1
              best = max(best, cur)
         else:
              cur = 0
     return best
              
def is_path_blocked(path, pose:Pose, obstacles, ahead_m = 1.5, robot_radius = 0.30, min_consecutive = 3):
    return count_blocked_ahead(path, pose, obstacles, ahead_m, robot_radius) >= min_consecutive          

def lateral_error(pose:Pose, path):
     best = math.inf
     for a,b in zip(path, path[1:]):
          best = min(best, _point_segment_distance((pose.x, pose.y), a, b))
     return best

def build_blocked_grid(grid:GridMap, obstacles, robot_radius = 0.30):
     tmp = GridMap(grid.grid.copy(), grid.resolution, grid.inflation_radius_m)
     blocked = tmp.inflated.copy()
     for (ox, oy, ob_r) in obstacles:
          r = ob_r + robot_radius
          cr, cc = grid.world_to_grid(ox, oy)
          w = math.ceil(r / grid.resolution)
          n_rows, n_cols = grid.grid.shape
          for dr in range(-w, w + 1):
              for dc in range(-w, w + 1):
                  row, col = cr + dr, cc + dc
                  if row < 0 or row >= n_rows or col < 0 or col >= n_cols:
                    continue
                  cx, cy = grid.grid_to_world(row, col)
                  if math.hypot(cx - ox, cy - oy) < r:
                      blocked[row, col] = 1
     tmp.inflated = blocked
     return tmp

def replan_path(grid:GridMap, pose:Pose, goal, obstacles, planner = None):
     if planner is None:
       planner = JPSPlanner()
     tmp = build_blocked_grid(grid, obstacles)
     res = planner.plan(tmp, Pose(pose.x, pose.y, pose.theta), Pose(goal[0], goal[1]))
     if not res.success or not res.path:
        return None        # 这次重规划失败，调用方保留旧路
     path, fell_back = smooth_path(tmp, res.path)
     return (_densify_path(path), fell_back)

class Simulator:
    def __init__(self, grid, start, goal, pedestrians=None, planner=None,
            dt=0.1, cooldown_s=1.0, max_replans=10, enable_replan = True):
        self.grid, self.start, self.goal = grid, start, goal
        self.pedestrians = list(pedestrians or [])
        self.planner = planner or JPSPlanner()
        self.dt, self.cooldown_s, self.max_replans = dt, cooldown_s, max_replans
        self.state = "IDLE"
        self.transitions = []            # 每条是 (t, 旧状态, 新状态, 原因)
        self.replan_count = 0            # 成功换路次数，只计成功
        self.replan_failures = 0         # 尝试失败次数
        self._last_replan_t = -math.inf  # 上次尝试的时刻，成功失败都记
        self._blocked_streak = 0         # DWA 连续受阻周期数
        self._lateral_streak = 0         # 偏离连续超限周期数
        self.enable_replan = enable_replan
        self._traj_len = 0.0
        self._init_path_len = 0.0

    def _set_state(self, t, new_state, reason):
        self.transitions.append((t, self.state, new_state, reason))
        self.state = new_state

    def _check_triggers(self, path, pose:Pose, obstacles):
        if lateral_error(pose, path) > 1.0:
            self._lateral_streak += 1
        else:
            self._lateral_streak = 0

        if is_path_blocked(path, pose, obstacles):
            return "path_blocked"
        if self._blocked_streak >= 10:
            return "dwa_blocked"
        if self._lateral_streak >= 10:
            return "lateral_error"
        return None

    def run(self, max_time_s=120.0):
        last = None
        for frame in self.run_iter(max_time_s):
            last = frame
        return last

    def run_iter(self, max_time_s = 120.0):
        t = 0.0
        self._set_state(0.0, "PLANNING", "start")
        res =self.planner.plan(self.grid, self.start, self.goal)
        if not res.success:
            self._set_state(0.0, "FAILED", "initial_plan_failed")
            yield {
                "success": False,
                "state": self.state,
                "failure_reason": "initial_plan_failed",
                "time_s": 0.0,
                "steps": 0,
                "replan_count": 0,
                "replan_failures": 0,
                "transitions": self.transitions,
                "max_deviation_m": 0.0,
                "min_ped_distance_m": math.inf,
                "blocked_total": 0,
                "max_blocked_streak": 0,
                "trajectory_length_m":self._traj_len,
                "initial_path_length_m":self._init_path_len,
            }
            return
        path, _ = smooth_path(self.grid, res.path)
        path = _densify_path(path)
        self._init_path_len = path_length(path) 
        pose = Pose(path[0][0], path[0][1], math.atan2(path[1][1] - path[0][1], path[1][0] - path[0][0]))
        self._set_state(0.0, "TRACKING", "plan_ok")
        v, w = 0.0, 0.0
        steps = 0
        blocked_total = 0
        max_streak = 0
        max_dev = 0
        min_ped = math.inf
        traj = [(pose.x, pose.y)]
        dwa = DWAPlanner(self.grid) 
        yield self._frame(t, steps, pose, v, w, path, traj)


        while t < max_time_s:
            for p in self.pedestrians:
                p.update(self.dt, self.grid)
           
            obstacles = [p.circle() for p in self.pedestrians]

            reason = self._check_triggers(path, pose, obstacles) if self.enable_replan else None
            if reason is not None:
                if self.replan_count >= self.max_replans:
                    self._set_state(t, "FAILED", "replan_exceeded")
                    yield {
                                "success": False,
                                "state": self.state,
                                "failure_reason": "replan_exceeded",
                                "time_s": t,
                                "steps": steps,
                                "replan_count": self.replan_count,
                                "replan_failures": self.replan_failures,
                                "transitions": self.transitions,
                                "max_deviation_m": max_dev,
                                "min_ped_distance_m": min_ped,
                                "blocked_total": blocked_total,
                                "max_blocked_streak": max_streak,
                                "trajectory_length_m":self._traj_len,
                                "initial_path_length_m":self._init_path_len,
                            }
                    return
                if t - self._last_replan_t >= self.cooldown_s:
                    self._set_state(t, "REPLANNING", reason)
                    self._last_replan_t = t
                    got = replan_path(self.grid, pose, (self.goal.x, self.goal.y),
                                    obstacles, self.planner)
                    if got is None:
                        self.replan_failures += 1
                        self._set_state(t, "TRACKING", "replan_failed: no_path")
                    else:
                        path, _ = got
                        self.replan_count += 1
                        self._blocked_streak = 0
                        self._lateral_streak = 0
                        self._set_state(t, "TRACKING", f"replan_ok #{self.replan_count}")

            local_target = target_ahead(path, pose, 2.0)
            v, w, blocked = dwa.plan(pose, v, w, local_target, obstacles)

            if blocked:
                self._blocked_streak += 1
                max_streak = max(max_streak, self._blocked_streak)
                blocked_total += 1
                v, w = 0.0, 0.0
                t += self.dt
                steps += 1
                yield self._frame(t, steps, pose, v, w, path, traj)
                continue

            else:
                self._blocked_streak = 0
                old_x, old_y = pose.x, pose.y
                pose = update_pose(pose, v, w, self.dt)
                self._traj_len += math.hypot(pose.x - old_x, pose.y - old_y)
                traj.append((pose.x, pose.y))
            
            max_dev = max(max_dev, lateral_error(pose, path))

            if not self.grid.is_free_world(pose.x, pose.y, inflated = True):
                self._set_state(t, "FAILED", "collision_static")
                yield {
                    "success": False,
                    "state": self.state,
                    "failure_reason": "collision_static",
                    "time_s": t,
                    "steps": steps,
                    "replan_count": self.replan_count,
                    "replan_failures": self.replan_failures,
                    "transitions": self.transitions,
                    "max_deviation_m": max_dev,
                    "min_ped_distance_m": min_ped,
                    "blocked_total": blocked_total,
                    "max_blocked_streak": max_streak,
                    "trajectory_length_m":self._traj_len,
                    "initial_path_length_m":self._init_path_len,
                }
                return

            for p in self.pedestrians:
                px, py = p.position
                d = math.hypot(pose.x - px, pose.y - py)
                if d < min_ped:
                    min_ped = d
                if d < 0.55:
                    self._set_state(t, "FAILED", "collision_pedestrian")
                    yield  {
                                "success": False,
                                "state": self.state,
                                "failure_reason": "collision_pedestrian",
                                "time_s": t,
                                "steps": steps,
                                "replan_count": self.replan_count,
                                "replan_failures": self.replan_failures,
                                "transitions": self.transitions,
                                "max_deviation_m": max_dev,
                                "min_ped_distance_m": min_ped,
                                "blocked_total": blocked_total,
                                "max_blocked_streak": max_streak,
                                "trajectory_length_m":self._traj_len,
                                "initial_path_length_m":self._init_path_len,
                            }
                    return

            if math.hypot(pose.x - self.goal.x, pose.y - self.goal.y) < 0.30:
                    self._set_state(t, "ARRIVED", "goal")
                    yield {
                        "success": True,
                        "state": self.state,
                        "failure_reason": None,
                        "time_s": t,
                        "steps": steps,
                        "replan_count": self.replan_count,
                        "replan_failures": self.replan_failures,
                        "transitions": self.transitions,
                        "max_deviation_m": max_dev,
                        "min_ped_distance_m": min_ped,
                        "blocked_total": blocked_total,
                        "max_blocked_streak": max_streak,
                        "trajectory_length_m":self._traj_len,
                        "initial_path_length_m":self._init_path_len,
                    }    
                    return
        
            t += self.dt
            steps += 1
            yield self._frame(t, steps, pose, v, w, path, traj)


        self._set_state(t, "FAILED", "timeout")
        yield {
                    "success": False,
                    "state": self.state,
                    "failure_reason": "timeout",
                    "time_s": t,
                    "steps": steps,
                    "replan_count": self.replan_count,
                    "replan_failures": self.replan_failures,
                    "transitions": self.transitions,
                    "max_deviation_m": max_dev,
                    "min_ped_distance_m": min_ped,
                    "blocked_total": blocked_total,
                    "max_blocked_streak": max_streak,
                    "trajectory_length_m":self._traj_len,
                    "initial_path_length_m":self._init_path_len,
                }  

    def _frame(self, t, steps, pose, v, w, path, traj):
        return {
            "kind": "step", "t": t, "steps": steps, "pose": pose, "v": v, "w": w,
            "state": self.state, "path": path, "trajectory": traj,
            "pedestrians": [(p.x, p.y, p.radius, p.vx, p.vy) for p in self.pedestrians],
            "goal": (self.goal.x, self.goal.y),
            "replan_count": self.replan_count,
            "planner_name": self.planner.__class__.__name__.replace("Planner", "").lower(),
        }

if __name__ == "__main__":
    grid = build_warehouse_map()
    start = Pose(*START)
    goal = Pose(*GOAL)
    out = run_static(grid, start, goal)
    for k, v in out.items():
        print(k, "=", v)



