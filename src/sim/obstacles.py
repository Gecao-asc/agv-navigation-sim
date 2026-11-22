"""动态行人模型（大纲 §3.3，D10 实现）。

圆形行人，半径 0.25m，速度 0.3–0.6 m/s；运动模式：直线匀速往复 或 固定航点巡逻。
特殊事件：阻断事件——指定时刻让 1 个行人停在当前通道中央 >= 5s，触发重规划。
"""

from __future__ import annotations
import math

from src.maps.grid_map import GridMap


class Pedestrian:
    def __init__(self, x, y, vx, vy, radius = 0.25, waypoints = None):
        self.x = x
        self.y = y
        self.vx = vx
        self.vy = vy
        self.speed = math.hypot(vx, vy)
        self.radius = radius
        self.waypoints = waypoints
        self._wp_i = 0
        self._frozen_s = 0.0
        self._seek = None
        self._saved = None

    def update(self, dt, grid:GridMap):
        if self._frozen_s > 0:
            self._frozen_s -= dt
            if self._frozen_s <= 0.0:
               self._frozen_s = 0.0
               if self._seek == "Arrived":
                   (self.vx, self.vy, self._wp_i) = self._saved
                   self._saved =  None
                   self._seek = None
            return

        if self._seek is not None:
            (tx, ty, hold_s) = self._seek
            dx = tx - self.x
            dy = ty - self.y         
            d = math.hypot(dx, dy)                  
            step = self.speed * dt                  
            if d <= step + 1e-9:
                self.x = tx
                self.y = ty
                self._seek = "Arrived"
                self.freeze(hold_s)
            else:
                self.x += dx/d * step
                self.y += dy/d * step
        else:
            if self.waypoints is not None:
                (tx, ty) = self.waypoints[self._wp_i]
                dx, dy = tx - self.x, ty - self.y
                d = math.hypot(dx, dy)
                step = self.speed * dt                  
                if d <= step + 1e-9:
                    self.x, self.y = tx, ty
                    self._wp_i = (self._wp_i + 1)% len(self.waypoints)
                else:
                    self.x += dx/d * step
                    self.y += dy/d * step
            else:
                nx = self.x + self.vx * dt
                if grid.is_free_world(nx, self.y, inflated = False):
                    self.x = nx
                else:
                    self.vx = -self.vx
                ny = self.y + self.vy * dt
                if grid.is_free_world(self.x, ny, inflated = False):
                    self.y = ny
                else:
                    self.vy = -self.vy

    def freeze(self, seconds):
        self._frozen_s = seconds

    def block_at(self, x, y, hold_s):
        if self._seek is None and self._frozen_s <= 0:
            self._saved = (self.vx, self.vy, self._wp_i)
            self._seek = (x, y, hold_s)  

    def circle(self):
        return (self.x, self.y, self.radius)

    @property
    def position(self):
       return (self.x, self.y)
   
    

            


    
    
            

    

        
