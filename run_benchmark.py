from src.common.types import Pose
from src.maps.warehouse import START, GOAL, build_warehouse_map
from src.sim.obstacles import Pedestrian
from src.sim.simulator import Simulator

grid = build_warehouse_map()

peds = [ Pedestrian(4.0, 9.0, 0.4, 0.0),
         Pedestrian(20.0, 10.2, -0.4, 0.0),
         Pedestrian(12.5, 9.0, 0.0, 0.5, waypoints=[(12.5, 9.0), (12.5, 14.0)]),
         Pedestrian(18.5, 9.0, 0.0, 0.4) ]
out = Simulator(grid, Pose(START[0], START[1], 0.0), Pose(GOAL[0], GOAL[1], 0.0),
                pedestrians=peds).run()

print(f"RESULT success={out['success']} state={out['state']} "
      f"time_s={out['time_s']:.1f} steps={out['steps']} replans={out['replan_count']}")