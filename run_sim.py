import argparse, math, os, sys

parser = argparse.ArgumentParser()
parser.add_argument("--headless", action="store_true")
parser.add_argument("--planner", choices=["jps", "astar"], default="jps")
args = parser.parse_args()
if args.headless:
  os.environ["SDL_VIDEODRIVER"] = "dummy" # ★ 必须在 import pygame 之前

import pygame
from src.common.types import Pose
from src.maps.warehouse import START, GOAL, build_warehouse_map
from src.planner.astar import AStarPlanner
from src.planner.jps import JPSPlanner
from src.sim.obstacles import Pedestrian
from src.sim.renderer import Renderer
from src.sim.simulator import Simulator, target_ahead

def make_scene(planner_name):
    grid = build_warehouse_map()
    peds = [ Pedestrian(4.0, 9.0, 0.4, 0.0),
            Pedestrian(20.0, 10.2, -0.4, 0.0),
            Pedestrian(12.5, 9.0, 0.0, 0.5, waypoints=[(12.5, 9.0), (12.5, 14.0)]),
            Pedestrian(18.5, 9.0, 0.0, 0.4) ]
    planner = JPSPlanner() if planner_name == "jps" else AStarPlanner()
    sim = Simulator(grid, Pose(START[0], START[1], 0.0), Pose(GOAL[0], GOAL[1], 0.0),
                   pedestrians=peds, planner=planner)
    return grid, sim

def drop_block(sim, path, pose):
    ped = min(sim.pedestrians, key=lambda p: math.hypot(p.x - pose.x, p.y - pose.y))
    ahead = target_ahead(path, pose, 1.5) # 机器人前方 1.5m 的路径点，不是脚下
    ped.block_at(ahead[0], ahead[1], 5.0) # 走过去冻 5 秒；正忙的行人调用无效

def main():
    grid, sim = make_scene(args.planner)
    renderer = Renderer(grid)
    it = sim.run_iter()
    paused = False
    last_frame = None
    summary = None
    
    while True:
        action = None
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                return
            if event.type == pygame.KEYDOWN:
                action = renderer.handle_key(event.key)
        if action == "quit": return
        elif action == "pause": paused = not paused
        elif action == "rerun":
            grid, sim = make_scene(args.planner); it = sim.run_iter()
            paused = False; summary = None
        elif action in ("planner_astar", "planner_jps"):
            args.planner = "astar" if action == "planner_astar" else "jps"
            grid, sim = make_scene(args.planner); it = sim.run_iter()
            paused = False; summary = None
        elif action == "toggle_inflated":
            renderer.show_inflated = not renderer.show_inflated
        elif action == "drop_block" and last_frame is not None:
            drop_block(sim, last_frame["path"], last_frame["pose"])
        if not paused and summary is None:
            frame = next(it, None)
            if frame is None or "success" in frame: # 汇总字典 = 跑完了
                summary = frame
                print(f"RESULT success={summary['success']} state={summary['state']} "
                        f"time_s={summary['time_s']:.1f} steps={summary['steps']} "
                        f"replans={summary['replan_count']}")
            else:
                last_frame = frame
                renderer.draw_frame(renderer.screen, frame)
                pygame.display.flip()
        if not args.headless:
            renderer.clock.tick(10) # 10 Hz，和 dt=0.1 对齐；headless 不限速、跑完就走
        elif summary is not None:
            return
    
if __name__ == "__main__":
    main()