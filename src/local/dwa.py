"""DWA 局部避障（大纲 §6.3，D8–D9 实现）。

采样：当前速度 ± 加速度·dt 的动态窗口 ∩ [0, v_max] × [-ω_max, ω_max]；
v 步长 0.05 m/s、ω 步长 0.1 rad/s；每组 (v, ω) 向前模拟 2.0s，任一步碰撞则淘汰。
评价：score = 0.4·heading + 0.4·clearance + 0.2·velocity。
全部轨迹被淘汰时输出 (0, 0) 并置位 dwa_blocked=True（供状态机触发重规划）。
"""

from __future__ import annotations

import math

from src.maps.grid_map import GridMap
from src.common.types import Pose
from src.control.kinematics import update_pose
from scipy.ndimage import distance_transform_edt   # 顶部 import

class DWAPlanner:
    def __init__(self, grid:GridMap, v_max = 1.0, omega_max = 1.5, a_max = 0.8, alpha_max = 2.0,
                 dt = 0.1, predict_time_s = 2.0, v_step = 0.05, omega_step = 0.1, 
                 robot_radius_m =0.30, w_heading = 0.4, w_clearance = 0.4, w_velocity = 0.2):
        self.grid = grid
        self.v_max = v_max
        self.omega_max = omega_max
        self.a_max = a_max
        self.alpha_max = alpha_max
        self.dt = dt
        self.predict_time_s = predict_time_s
        self.v_step = v_step
        self.omega_step = omega_step
        self.robot_radius_m = robot_radius_m
        self.w_heading = w_heading
        self.w_clearance = w_clearance
        self.w_velocity = w_velocity
        self._static_dist = distance_transform_edt(grid.grid == 0) * grid.resolution
        

    def plan(self, pose:Pose, v_current, omega_current, local_target:tuple[float,float], obstacles:list[tuple[float,float,float]] = ()) -> tuple[float,float,bool]:
        v_lo = max(0.0, v_current - self.a_max * self.dt)
        v_hi = min(self.v_max, v_current + self.a_max * self.dt)
        w_lo = max(-self.omega_max, omega_current - self.alpha_max * self.dt)
        w_hi = min(self.omega_max, omega_current + self.alpha_max * self.dt)

        n_v = int(round((v_hi - v_lo)/self.v_step)) + 1
        v_list = [min(v_hi, v_lo + i * self.v_step) for i in range(n_v)]

        w_v = int(round((w_hi - w_lo)/self.omega_step)) + 1
        w_list = [min(w_hi, w_lo + i * self.omega_step) for i in range(w_v)]

        self.last_sample_count = len(v_list) * len(w_list)
        path_list = []
        for v in v_list:
            for w in w_list:
                p = pose
                trajectory = []
                flag =  False
                for i in range(0,int(self.predict_time_s / self.dt)):
                    p = update_pose(p, v, w)
                    trajectory.append((p.x, p.y))
                for point in trajectory:
                    (x, y) = point
                    if not self.grid.is_free_world(x, y, inflated = True):
                        flag =  True
                        break
                    for ob in obstacles:
                        if math.hypot(x - ob[0], y - ob[1]) < self.robot_radius_m + ob[2]:
                            flag =  True
                            break
                if not flag:
                    path_list.append((v, w, trajectory))

                else:
                    continue
        if not path_list:
            return (0.0, 0.0, True)
        
        else:
            score = -1
            judge_v = False
            for i in range(0, len(path_list)):
                if path_list[i][0] > 0:
                    judge_v = True
                    total, *_ = self._evaluate(path_list[i][2], path_list[i][0], local_target, obstacles, pose)
                    if total > score:
                        score = total
                        index = i
            if not judge_v:
                return (0.0, 0.0, True)
            return (path_list[index][0], path_list[index][1], False)

    def _evaluate(self, traj, v, target, obstacles, pose):
          progress = math.hypot(target[0] - pose.x, target[1] - pose.y) \
                     - math.hypot(target[0] - traj[-1][0], target[1] - traj[-1][1])
          heading = max(0.0, min(1.0, progress / (self.v_max * self.predict_time_s)))

          clearance = 1.0
          for (x, y) in traj:
              r, c = self.grid.world_to_grid(x, y)
              static_clear = self._static_dist[r, c] - self.robot_radius_m
              clearance = min(clearance, static_clear)
              for (ox, oy, ob_r) in obstacles:
                  dynamic_clear = math.hypot(x - ox, y - oy) - ob_r - 0.30
                  clearance = min(clearance, dynamic_clear)
          clearance = max(0.0, min(1.0, clearance))

          velocity = v / self.v_max
          score = self.w_heading * heading + self.w_clearance * clearance + self.w_velocity * velocity

          return (score, heading, clearance, velocity)




          

            

                    



                


    
        
