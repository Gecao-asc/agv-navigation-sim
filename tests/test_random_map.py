"""test_random_map：随机图在膨胀后起点→目标必须连通（D3 实验一的前提）。

生成器的起点/目标格固定为 (75, 4) 与 (4, 95)，对应世界坐标用 grid_to_world 换算。
回归用例：seed=7 曾因兜底挖路时没清空目标周围 3×3，导致目标被膨胀压住而
A* 返回 goal_blocked；修好后 seeds 0–9 都应跑通。
"""

from src.common.types import Pose
from src.maps.random_map import generate_random_map
from src.planner.astar import AStarPlanner


def test_random_maps_are_connected_for_many_seeds():
    for seed in range(10):
        grid = generate_random_map(seed=seed, obstacle_density=0.25)
        start = Pose(*grid.grid_to_world(75, 4))
        goal = Pose(*grid.grid_to_world(4, 95))
        assert grid.is_free_world(start.x, start.y, inflated=True), f"seed={seed} 起点被压住"
        assert grid.is_free_world(goal.x, goal.y, inflated=True), f"seed={seed} 目标被压住"
        result = AStarPlanner().plan(grid, start, goal)
        assert result.success, f"seed={seed} A* 失败：{result.failure_reason}"
