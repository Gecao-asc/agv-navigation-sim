"""test_jps：与 A* 的一致性测试（大纲 §11，D4–D5 实现 JPS 后取消 skip）。

JPS 与 A* 在同图上路径长度差 <= 2%、无解一致性、仓库图扩展节点 <= A*。
在 JPS 实现之前，这些测试保持 skip，不算失败——D4 的第一步就是让它们变绿。
"""

import pytest

from src.planner.jps import JPSPlanner


@pytest.mark.skip(reason="TODO (D4–D5)：JPS 尚未实现")
def test_jps_matches_astar_length():
    raise NotImplementedError


@pytest.mark.skip(reason="TODO (D4–D5)：JPS 尚未实现")
def test_jps_no_path_consistent_with_astar():
    raise NotImplementedError


@pytest.mark.skip(reason="TODO (D4–D5)：JPS 尚未实现")
def test_jps_expands_fewer_nodes_than_astar_on_warehouse():
    raise NotImplementedError


def test_jps_planner_exists_with_correct_interface():
    planner = JPSPlanner()
    assert hasattr(planner, "plan")
