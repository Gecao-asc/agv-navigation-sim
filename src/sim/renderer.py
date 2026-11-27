"""Pygame 渲染与交互（大纲 §8，D13 实现）。

渲染分层：原始地图 → 膨胀层（半透明，可开关）→ 全局路径 → 已行驶轨迹 →
动态障碍 → 机器人 → 目标点。HUD 显示状态机状态、(v, ω)、已用时间、重规划次数、
规划器名称。键盘：Space 暂停/继续，R 重跑，1/2 切换 A*/JPS，D 投放阻断障碍，Esc 退出。
"""

from __future__ import annotations

import math
import pygame
from src.maps.grid_map import GridMap

class Renderer:
    def __init__(self, grid: GridMap, scale=32, show_inflated=True):
        if not pygame.font.get_init():
            pygame.font.init()
        self.grid = grid
        self.scale = scale
        self.show_inflated = show_inflated
        self.width_px = round(grid.width_m * scale) # 800：width_m 是米，别用 cols（100 格 × 32 = 3200）
        self.height_px = round(grid.height_m * scale) # 640
        self.screen = pygame.display.set_mode((self.width_px, self.height_px))
        pygame.display.set_caption("AGV Navigation Sim")
        self.clock = pygame.time.Clock()
        self.font = pygame.font.Font(None, 20)
        self._inflated_surf = None # 膨胀层缓存，见 §2.2 的注

    def world_to_screen(self, x, y):
        sx = round(x * self.scale)
        sy = round((self.grid.height_m - y) * self.scale) # ★ y 要反：屏幕原点在左上角
        return (sx, sy)

    def draw_frame(self, surface, frame):
        surface.fill((245, 245, 245)) # 1 层：背景
        if self.show_inflated:
            self._draw_inflated(surface) # 2 层：膨胀层（半透明）
        self._draw_obstacles(surface) # 3 层：原始障碍
        self._draw_polyline(surface, frame["path"], (255, 140, 0), 3) # 4 层：全局路径
        self._draw_polyline(surface, frame["trajectory"], (30, 60, 180), 2) # 5 层：轨迹
        for (x, y, r, vx, vy) in frame["pedestrians"]: # 6 层：行人
            cx, cy = self.world_to_screen(x, y)
            pygame.draw.circle(surface, (220, 0, 0), (cx, cy), round(r * self.scale))
            if vx != 0 or vy != 0: # 冻住的行人速度为 0，不画箭头
                ex, ey = self.world_to_screen(x + vx * 0.8, y + vy * 0.8)
                pygame.draw.line(surface, (220, 0, 0), (cx, cy), (ex, ey), 2)
        px, py = self.world_to_screen(frame["pose"].x, frame["pose"].y) # 7 层：机器人
        pygame.draw.circle(surface, (0, 120, 220), (px, py), round(0.30 * self.scale))
        hx, hy = self.world_to_screen(frame["pose"].x + 0.45 * math.cos(frame["pose"].theta),
                                      frame["pose"].y + 0.45 * math.sin(frame["pose"].theta))
        pygame.draw.line(surface, (255, 255, 255), (px, py), (hx, hy), 3) # 箭头从圆心出发：圆心像素是白的，验机器人蓝要取偏离箭头轴的点（见导览 §4.3）
        gx, gy = self.world_to_screen(*frame["goal"]) # 8 层：目标点
        pygame.draw.circle(surface, (0, 180, 0), (gx, gy), round(0.35 * self.scale))
        for i, line in enumerate(self.hud_lines(frame)): # HUD：左上角，一行一行往下
           surface.blit(self.font.render(line, True, (20, 20, 20)), (8, 8 + i * 22))
    
    def _draw_obstacles(self, surface):
        for row in range(self.grid.rows):
            for col in range(self.grid.cols):
                if self.grid.grid[row, col] == 1:
                    x0 = col * self.grid.resolution * self.scale # 格子左上角（屏幕坐标）
                    y0 = row * self.grid.resolution * self.scale # row 从上往下数，和屏幕 y 同向，不用反
                    w = math.ceil(self.grid.resolution * self.scale)
                    pygame.draw.rect(surface, (40, 40, 40), (x0, y0, w, w))

    def _draw_inflated(self, surface):
        if self._inflated_surf is None: # 膨胀层每帧都一样，建一次缓存起来
            self._inflated_surf = pygame.Surface((self.width_px, self.height_px), pygame.SRCALPHA)
            for row in range(self.grid.rows):
                for col in range(self.grid.cols):
                    if self.grid.inflated[row, col] == 1 and self.grid.grid[row, col] == 0:
                        x0 = col * self.grid.resolution * self.scale
                        y0 = row * self.grid.resolution * self.scale
                        w = math.ceil(self.grid.resolution * self.scale)
                        pygame.draw.rect(self._inflated_surf, (255, 80, 80, 80), (x0, y0, w, w))
        surface.blit(self._inflated_surf, (0, 0))

    def _draw_polyline(self, surface, pts, color, width):
        if len(pts) < 2:
           return # 只有一个点画不出线段，直接跳过
        sp = [self.world_to_screen(x, y) for (x, y) in pts]
        pygame.draw.lines(surface, color, False, sp, width)

    def handle_key(self, key):
        return {
        pygame.K_SPACE: "pause",
        pygame.K_r: "rerun",
        pygame.K_1: "planner_astar",
        pygame.K_2: "planner_jps",
        pygame.K_d: "drop_block",
        pygame.K_i: "toggle_inflated",
        pygame.K_ESCAPE: "quit",
        }.get(key, None) # 不在表里的键返回 None，主循环忽略

    def hud_lines(self, frame):
        return [f"state: {frame['state']}",
                f"v={frame['v']:.2f} m/s  w={frame['w']:.2f} rad/s",
        f"t={frame['t']:.1f} s",
        f"replans: {frame['replan_count']}",
        f"planner: {frame['planner_name']}",
                ]