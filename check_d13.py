"""D13 自验：渲染器 + run_iter + 无界面 + 演示 GIF（大纲 §8、§12）。

用法（在项目根目录 D:\\agv-navigation-sim，(.venv) 终端里）：
    python check_d13.py
A–F 全 PASS 再去录像；G 是录像核对，没录之前显示 SKIP、不计分，
录完 GIF 再跑一次，G 绿了再提交 D13。
哪个 FAIL 就只看它那一行。

注意：本脚本在 import pygame 之前先把 SDL_VIDEODRIVER 设成 dummy，
所以它不开窗口——跑它用的终端和跑 run_sim.py 的终端别混用。
"""
import os

os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
os.environ.setdefault("SDL_AUDIODRIVER", "dummy")

import math
import subprocess
import sys
from pathlib import Path

import pygame

from src.common.types import Pose
from src.maps.warehouse import START, GOAL, build_warehouse_map
from src.sim.obstacles import Pedestrian
from src.sim.renderer import Renderer
from src.sim.simulator import Simulator

ROOT = Path(__file__).resolve().parent
grid = build_warehouse_map()
results = []
skipped = []


def check(name, ok, detail):
    print(f"[{'PASS' if ok else 'FAIL'}] {name}: {detail}")
    results.append(ok)


def skip(name, detail):
    print(f"[SKIP] {name}: {detail}")
    skipped.append(name)


def close(a, b, tol=1e-6):
    return abs(a - b) < tol


def make_peds():
    """D10 的 D 场景：2 个往复 + 1 个竖缝巡逻 + 1 个竖向往复（导览 §5.1 照抄）。"""
    return [
        Pedestrian(4.0, 9.0, 0.4, 0.0),
        Pedestrian(20.0, 10.2, -0.4, 0.0),
        Pedestrian(12.5, 9.0, 0.0, 0.5, waypoints=[(12.5, 9.0), (12.5, 14.0)]),
        Pedestrian(18.5, 9.0, 0.0, 0.4),
    ]


def make_frame(**over):
    """一帧定长画面：直线路径 y=10，轨迹 2→3，行人在 (12.5,10)，机器人在 (5,10)。"""
    frame = {
        "kind": "step",
        "t": 1.0,
        "steps": 10,
        "pose": Pose(5.0, 10.0, 0.0),
        "v": 0.5,
        "w": 0.0,
        "state": "TRACKING",
        "path": [(2.0 + 0.1 * i, 10.0) for i in range(211)],
        "trajectory": [(2.0, 10.0), (3.0, 10.0)],
        "pedestrians": [(12.5, 10.0, 0.25, 0.5, 0.0)],
        "goal": (23.0, 10.0),
        "replan_count": 0,
        "planner_name": "jps",
    }
    frame.update(over)
    return frame


# A：坐标换算——起点 (2,10)→(64,320)，左下角 (0,0)→(0,640)，右上角 (25,20)→(800,0)
r = Renderer(grid)
ok_a = (r.world_to_screen(2.0, 10.0) == (64, 320)
        and r.world_to_screen(0.0, 0.0) == (0, 640)
        and r.world_to_screen(25.0, 20.0) == (800, 0))
check("A 坐标换算", ok_a,
      f"(2,10)->{r.world_to_screen(2.0, 10.0)}（预期 (64, 320)）；"
      f"(0,0)->{r.world_to_screen(0.0, 0.0)}（预期 (0, 640)）；"
      f"(25,20)->{r.world_to_screen(25.0, 20.0)}（预期 (800, 0)）")

# B：图层像素——离屏 Surface 上画一帧，逐个点名（颜色按导览 §4.3 的表）
pygame.init()
surf = pygame.Surface((800, 640))
r.draw_frame(surf, make_frame())


def px(wx, wy):
    """世界坐标点的屏幕像素（取整后 get_at，忽略 alpha）。"""
    sx, sy = r.world_to_screen(wx, wy)
    c = surf.get_at((sx, sy))
    return (c.r, c.g, c.b)


def cell_px(row, col):
    """某栅格中心点的屏幕像素。"""
    wx, wy = grid.grid_to_world(row, col)
    return px(wx, wy)


# B1：地图层——底角墙格是障碍色；空格是背景色；墙边的膨胀格比背景红
wall = cell_px(79, 1)          # 最底行墙（row 79 是南墙）
free = cell_px(20, 8)          # (2.125, 14.875)：空格，离墙和货架都远
infl = cell_px(78, 1)          # (0.375, 0.375)：空格，但离南墙 0.25m ≤ 0.40m 膨胀
ok_b1 = (wall == (40, 40, 40) and free == (245, 245, 245)
         and infl[0] > infl[1] + 20 and infl[0] > 200)
check("B1 地图层", ok_b1,
      f"墙格 {wall}（预期 (40, 40, 40)）；空格 {free}（预期 (245, 245, 245)）；"
      f"膨胀格 {infl}（预期比背景红：R>G+20）")

# B2：路径 + 轨迹——路径橙、轨迹深蓝；轨迹后画，压在路径上面
path_px = px(8.0, 10.0)        # 路径上、轨迹够不着的点
traj_px = px(2.5, 10.0)        # 轨迹上（也被路径盖着，但轨迹后画）
ok_b2 = path_px == (255, 140, 0) and traj_px == (30, 60, 180)
check("B2 路径轨迹", ok_b2,
      f"路径像素 {path_px}（预期 (255, 140, 0)）；轨迹像素 {traj_px}（预期 (30, 60, 180)）")

# B3：行人 + 机器人 + 目标——圆心像素各是各的颜色；机器人朝向箭头从圆心出发，
#     所以圆心像素是白的，机器人蓝取圆内偏离箭头轴的点 (5.0, 10.2)
ped_px = px(12.5, 10.0)
ped_arrow = px(12.8, 10.0)     # 箭头上（圆外 0.3m 处）：红
robot_px = px(5.0, 10.2)       # 圆内、偏离水平箭头轴 0.2m：蓝
head_px = px(5.35, 10.0)       # 朝向箭头上（圆内沿 +x 0.35m 处）：白
goal_px = px(23.0, 10.0)
ok_b3 = (ped_px == (220, 0, 0) and ped_arrow[0] > 150 and ped_arrow[1] < 80
         and robot_px == (0, 120, 220) and head_px == (255, 255, 255)
         and goal_px == (0, 180, 0))
check("B3 行人机器人目标", ok_b3,
      f"行人圆心 {ped_px}（预期 (220, 0, 0)）、箭头 {ped_arrow}（预期红）；"
      f"机器人圆内 {robot_px}（预期 (0, 120, 220)）、朝向箭头 {head_px}（预期白）；"
      f"目标 {goal_px}（预期 (0, 180, 0)）")

# C：键盘映射——7 个键各有动作，未知键返回 None
got = {
    "space": r.handle_key(pygame.K_SPACE),
    "r": r.handle_key(pygame.K_r),
    "1": r.handle_key(pygame.K_1),
    "2": r.handle_key(pygame.K_2),
    "d": r.handle_key(pygame.K_d),
    "i": r.handle_key(pygame.K_i),
    "esc": r.handle_key(pygame.K_ESCAPE),
    "a": r.handle_key(pygame.K_a),
}
want = {"space": "pause", "r": "rerun", "1": "planner_astar", "2": "planner_jps",
        "d": "drop_block", "i": "toggle_inflated", "esc": "quit", "a": None}
ok_c = got == want
check("C 键盘映射", ok_c, f"得到 {got}（预期 {want}）")

# D：HUD 字串——5 行，格式按导览 §6，一字不差
lines = r.hud_lines(make_frame())
want_lines = ["state: TRACKING", "v=0.50 m/s  w=0.00 rad/s", "t=1.0 s",
              "replans: 0", "planner: jps"]
ok_d = lines == want_lines
check("D HUD 字串", ok_d, f"得到 {lines}（预期 {want_lines}）")

# E：run_iter——首帧在 path[0]、t 每次 +0.1、planner_name 是 jps、
#     最后吐出的汇总字典和 run() 的返回值完全相等（run() 行为一点没变）
sim_a = Simulator(grid, Pose(START[0], START[1], 0.0), Pose(GOAL[0], GOAL[1], 0.0),
                  pedestrians=make_peds())
out_a = sim_a.run()
sim_b = Simulator(grid, Pose(START[0], START[1], 0.0), Pose(GOAL[0], GOAL[1], 0.0),
                  pedestrians=make_peds())
frames = list(sim_b.run_iter())
steps_frames = [f for f in frames if f.get("kind") == "step"]
summary = frames[-1]
first = steps_frames[0]
ok_e1 = (close(first["pose"].x, first["path"][0][0])
         and close(first["pose"].y, first["path"][0][1])
         and close(first["t"], 0.0))
ts = [f["t"] for f in steps_frames]
ok_e2 = all(close(b - a, 0.1) for a, b in zip(ts, ts[1:]))
ok_e3 = all(f["planner_name"] == "jps" for f in steps_frames)
ok_e4 = (summary == out_a and len(steps_frames) == out_a["steps"] + 1)
check("E run_iter", ok_e1 and ok_e2 and ok_e3 and ok_e4,
      f"首帧位姿 ({first['pose'].x:.3f}, {first['pose'].y:.3f})（预期 path[0] {first['path'][0]}）、"
      f"t 步进 {'0.1' if ok_e2 else '不等'}、planner_name={'jps' if ok_e3 else '不对'}；"
      f"step 帧 {len(steps_frames)} 个（预期 steps+1={out_a['steps'] + 1}）、"
      f"汇总与 run() {'完全相等' if summary == out_a else '不一致'}、"
      f"run() 结果 success={out_a['success']} state={out_a['state']}")

# F：无界面——子进程跑 run_benchmark.py 和 run_sim.py --headless，都不弹窗且出结果
env = dict(os.environ, SDL_VIDEODRIVER="dummy", SDL_AUDIODRIVER="dummy")
try:
    bench = subprocess.run([sys.executable, "run_benchmark.py"], cwd=ROOT,
                           capture_output=True, text=True, timeout=120, env=env)
    ok_f1 = bench.returncode == 0 and "success=True" in bench.stdout
    detail_f1 = f"退出码 {bench.returncode}、输出含 success=True" if ok_f1 else \
        f"退出码 {bench.returncode}、输出：{bench.stdout.strip()[:200]}、报错：{bench.stderr.strip()[:200]}"
except subprocess.TimeoutExpired:
    ok_f1, detail_f1 = False, "120 秒超时"
check("F1 run_benchmark", ok_f1, detail_f1)
try:
    headless = subprocess.run([sys.executable, "run_sim.py", "--headless"], cwd=ROOT,
                              capture_output=True, text=True, timeout=120, env=env)
    ok_f2 = headless.returncode == 0 and "ARRIVED" in headless.stdout
    detail_f2 = f"退出码 {headless.returncode}、输出含 ARRIVED" if ok_f2 else \
        f"退出码 {headless.returncode}、输出：{headless.stdout.strip()[:200]}、报错：{headless.stderr.strip()[:200]}"
except subprocess.TimeoutExpired:
    ok_f2, detail_f2 = False, "120 秒超时"
check("F2 run_sim --headless", ok_f2, detail_f2)

# G：demo.gif——宽 960、总时长 < 60 秒；没录之前 SKIP、不计分
gif_path = ROOT / "assets" / "demo.gif"
if not gif_path.exists():
    skip("G demo.gif", "还没录：按导览 §8 录完、ffmpeg 转好再跑这组")
else:
    try:
        from PIL import Image
        im = Image.open(gif_path)
        # 别用 im.n_frames：Pillow 存 GIF 时会把完全相同的连续帧合并，
        # 一张每帧都一样的 GIF 读出来 n_frames 只有 1——改用 seek 数到 EOF 为止。
        n = 0
        total_ms = 0
        try:
            while True:
                im.seek(n)
                total_ms += im.info.get("duration", 0)
                n += 1
        except EOFError:
            pass
        total_s = total_ms / 1000.0
        ok_g = im.width == 960 and 4.0 <= total_s < 60.0 and n >= 24
        check("G demo.gif", ok_g,
              f"宽 {im.width}（预期 960）、{n} 帧、总时长 {total_s:.1f}s（预期 4–60s 内）")
    except Exception as e:  # noqa: BLE001 - 录像文件坏了也要报出来，不要炸掉整个检查
        check("G demo.gif", False, f"打不开：{e}")

n_pass = sum(results)
n_total = len(results)
tail = f"；G 待录像（{', '.join(skipped)}）" if skipped else ""
if all(results):
    print(f"\n{n_pass}/{n_total} 通过{tail}")
else:
    print(f"\n{n_pass}/{n_total} 通过，先修 FAIL 的用例再往下走{tail}")
raise SystemExit(0 if all(results) else 1)
