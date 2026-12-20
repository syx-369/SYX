"""已知目标评估用的最小路径接近约束；不参与 PPO 更新。"""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class GoalPathGuardConfig:
    trigger_distance_m: float = 8.0
    path_goal_distance_m: float = 3.0
    arrival_path_distance_m: float = 1.5
    max_path_mean_risk: float = 0.35
    max_path_max_risk: float = 0.65
    risk_tolerance: float = 0.05

    def validate(self):
        values = tuple(self.__dict__.values())
        if not all(math.isfinite(v) and v >= 0.0 for v in values):
            raise ValueError('goal-path guard values must be finite/nonnegative')
        if self.trigger_distance_m <= 0 or self.path_goal_distance_m <= 0:
            raise ValueError('goal-path guard distance must be positive')
        if self.arrival_path_distance_m > self.path_goal_distance_m:
            raise ValueError('arrival path threshold exceeds candidate threshold')
        if self.max_path_mean_risk > 1 or self.max_path_max_risk > 1:
            raise ValueError('goal-path guard risk must be <= 1')


def path_goal_distance(candidate, nodes_by_id, goal_xy):
    """候选路径经过的最近已观测节点到目标的距离，缺节点则不合格。"""
    if not candidate.path_node_ids:
        return math.inf
    positions = []
    for node_id in candidate.path_node_ids:
        node = nodes_by_id.get(node_id)
        if node is None:
            return math.inf
        positions.append(math.hypot(node.x - goal_xy[0], node.y - goal_xy[1]))
    return min(positions)


def choose_guarded_candidate(observation, proposed_node_id, nodes,
                             robot_xy, goal_xy,
                             config=GoalPathGuardConfig()):
    """仅在近终点且有低风险合法路径经过终点邻域时约束动作。"""
    config.validate()
    proposed = observation.candidate_for_node(proposed_node_id)
    node_lookup = {node.node_id: node for node in nodes}
    proposed_min = path_goal_distance(proposed, node_lookup, goal_xy)
    robot_distance = math.hypot(robot_xy[0] - goal_xy[0],
                                robot_xy[1] - goal_xy[1])
    details = {'robot_goal_distance_m': robot_distance,
               'proposed_path_goal_distance_m':
               proposed_min if math.isfinite(proposed_min) else None,
               'eligible_count': 0, 'reason': 'OUTSIDE_TRIGGER'}
    if robot_distance > config.trigger_distance_m:
        return proposed, details
    if proposed_min <= config.arrival_path_distance_m:
        details['reason'] = 'PPO_PATH_REACHES_ARRIVAL_NEIGHBORHOOD'
        return proposed, details
    eligible = []
    for candidate in observation.candidates:
        path_min = path_goal_distance(candidate, node_lookup, goal_xy)
        if (path_min <= config.path_goal_distance_m and
                candidate.path_mean_risk <= config.max_path_mean_risk and
                candidate.path_max_risk <= config.max_path_max_risk and
                candidate.path_mean_risk <= proposed.path_mean_risk +
                config.risk_tolerance and
                candidate.path_max_risk <= proposed.path_max_risk +
                config.risk_tolerance):
            eligible.append((path_min, candidate.path_distance,
                             candidate.path_integrated_risk,
                             candidate.node_id, candidate))
    details['eligible_count'] = len(eligible)
    if not eligible:
        details['reason'] = 'NO_ACCEPTABLE_NEAR_GOAL_PATH'
        return proposed, details
    selected = min(eligible)[-1]
    details['reason'] = 'GUARD_OVERRIDE'
    details['selected_path_goal_distance_m'] = path_goal_distance(
        selected, node_lookup, goal_xy)
    return selected, details
