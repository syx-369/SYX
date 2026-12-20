"""已知终点导航的纯 Python 终止判定与终点邻域图目标选择。"""

from dataclasses import dataclass
import math
from typing import Optional

from terrain_graph.drl_observation import PolicyEdge, PolicyNode
from terrain_graph.execution_manager import (
    ExecutionEdge, ExecutionNode, SafePath, safe_shortest_path,
)


@dataclass(frozen=True)
class NearGoalChoice:
    node: PolicyNode
    path: SafePath
    goal_error_m: float


def choose_near_goal_node(nodes, edges, robot_position, goal_position,
                          search_radius_m=2.5,
                          max_target_risk=0.8,
                          excluded_node_ids=frozenset()) -> Optional[NearGoalChoice]:
    """只在已观测图中寻找可安全抵达的终点邻域节点；不读取真值地图。"""
    if (search_radius_m <= 0 or not 0 < max_target_risk <= 1 or
            not all(math.isfinite(v) for v in (*robot_position, *goal_position))):
        raise ValueError('invalid goal-navigation parameters')
    graph_nodes = tuple(ExecutionNode(n.node_id, n.x, n.y,
                                      n.terrain_risk, n.visited) for n in nodes)
    graph_edges = tuple(ExecutionEdge(e.from_id, e.to_id, e.distance,
                                      e.mean_risk, e.max_risk,
                                      e.execution_safe, e.unknown_ratio)
                        for e in edges)
    choices = []
    for node in nodes:
        error = math.hypot(node.x - goal_position[0],
                           node.y - goal_position[1])
        if (node.node_id in excluded_node_ids or node.visited or
                node.terrain_risk >= max_target_risk or
                error > search_radius_m):
            continue
        path = safe_shortest_path(
            graph_nodes, graph_edges, robot_position, node.node_id,
            max_robot_node_distance=3.0,
            waypoint_lookahead_distance=3.0,
            path_planner='terrain_astar')
        if path is not None:
            choices.append((error, path.distance,
                            path.mean_risk, node.node_id, node, path))
    if not choices:
        return None
    error, _, _, _, node, path = min(choices)
    return NearGoalChoice(node, path, error)


class GoalArrivalTracker:
    """只用于评估端的 world 真值位置；不参与策略选点。"""

    def __init__(self, goal_x, goal_y, radius_m, dwell_sim_s):
        if (not all(math.isfinite(v) for v in
                    (goal_x, goal_y, radius_m, dwell_sim_s)) or
                radius_m <= 0 or dwell_sim_s < 0):
            raise ValueError('invalid goal arrival configuration')
        self.goal_x, self.goal_y = goal_x, goal_y
        self.radius_m, self.dwell_sim_s = radius_m, dwell_sim_s
        self.entered_time_s = None
        self.first_arrival_time_s = None
        self.last_time_s = None
        self.last_error_m = None

    def update(self, x, y, sim_time_s):
        if (not all(math.isfinite(v) for v in (x, y, sim_time_s)) or
                (self.last_time_s is not None and sim_time_s < self.last_time_s)):
            raise ValueError('invalid or regressing world pose')
        self.last_time_s = sim_time_s
        self.last_error_m = math.hypot(x - self.goal_x, y - self.goal_y)
        if self.last_error_m <= self.radius_m:
            if self.entered_time_s is None:
                self.entered_time_s = sim_time_s
            if (self.first_arrival_time_s is None and
                    sim_time_s - self.entered_time_s >= self.dwell_sim_s):
                self.first_arrival_time_s = self.entered_time_s
        else:
            self.entered_time_s = None
        return self.first_arrival_time_s is not None
