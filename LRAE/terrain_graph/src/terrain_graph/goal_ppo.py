"""目标条件图观测与 PPO 奖励；独立于旧覆盖探索回合。"""

from dataclasses import dataclass, replace
import math

from terrain_graph.drl_observation import (
    ActionCandidate, GraphObservation, ObservationConfig, build_observation,
)
from terrain_graph.known_goal_core import choose_near_goal_node


def goal_observation(nodes, edges, robot_position, goal_position,
                     excluded_node_ids=frozenset(),
                     config=ObservationConfig(path_planner='terrain_astar'),
                     goal_scale_m=40.0):
    """合法 Frontier + 已观测的终点邻域安全节点；节点特征增加 goal 相对量。"""
    if goal_scale_m <= 0 or not all(math.isfinite(v) for v in goal_position):
        raise ValueError('invalid goal observation scale/position')
    original = build_observation(
        nodes, edges, robot_position, config,
        excluded_node_ids=frozenset(excluded_node_ids))
    features = tuple(tuple(row) + (
        max(-1.0, min(1.0, (goal_position[0] - node.x) / goal_scale_m)),
        max(-1.0, min(1.0, (goal_position[1] - node.y) / goal_scale_m)))
        for row, node in zip(original.node_features,
                             sorted(nodes, key=lambda item: item.node_id)))
    candidates = list(original.candidates)
    near = choose_near_goal_node(
        nodes, edges, robot_position, goal_position,
        excluded_node_ids=frozenset(excluded_node_ids))
    if (near is not None and near.path.distance >= 0.3 and
            near.node.node_id not in {candidate.node_id for candidate in candidates}):
        index = original.node_ids.index(near.node.node_id)
        distance = near.path.distance
        candidates.append(ActionCandidate(
            node_id=near.node.node_id, node_index=index,
            x=near.node.x, y=near.node.y,
            frontier_utility=near.node.frontier_utility,
            terrain_risk=near.node.terrain_risk,
            path_distance=distance,
            path_mean_risk=near.path.mean_risk,
            path_max_risk=near.path.max_risk,
            path_integrated_risk=distance * near.path.mean_risk,
            path_node_ids=near.path.node_ids))
    candidates.sort(key=lambda item: item.node_id)
    return replace(
        original, node_features=features,
        candidates=tuple(candidates),
        candidate_indices=tuple(item.node_index for item in candidates),
        feature_names=original.feature_names +
                      ('relative_goal_x', 'relative_goal_y'))


@dataclass(frozen=True)
class GoalRewardConfig:
    progress_per_m: float = 1.0
    travel_per_m: float = 0.05
    terrain_risk_per_m: float = 0.5
    unknown_risk_per_m: float = 0.2
    failure_penalty: float = 2.0
    arrival_bonus: float = 15.0

    def validate(self):
        if not all(math.isfinite(v) and v >= 0 for v in self.__dict__.values()):
            raise ValueError('goal reward weights must be finite/nonnegative')


def goal_step_reward(distance_before_m, distance_after_m, travel_m,
                     risk_integral_m, unknown_risk_distance_m,
                     execution_failed=False, arrived=False,
                     config=GoalRewardConfig()):
    config.validate()
    values = (distance_before_m, distance_after_m, travel_m,
              risk_integral_m, unknown_risk_distance_m)
    if (not all(math.isfinite(v) and v >= 0 for v in values) or
            unknown_risk_distance_m > travel_m + 1e-5):
        raise ValueError('invalid goal reward measurement')
    terms = {
        'progress': config.progress_per_m *
                    (distance_before_m - distance_after_m),
        'travel': -config.travel_per_m * travel_m,
        'terrain_risk': -config.terrain_risk_per_m * risk_integral_m,
        'unknown_risk': -config.unknown_risk_per_m *
                        unknown_risk_distance_m,
        'failure': -config.failure_penalty if execution_failed else 0.0,
        'arrival': config.arrival_bonus if arrived else 0.0,
    }
    return sum(terms.values()), terms
