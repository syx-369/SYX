"""已知终点的独立资格规则：优先安全且终点真正接近目标的合法动作。"""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class GoalTerminalGuardConfig:
    trigger_distance_m: float = 8.0
    endpoint_distance_m: float = 3.0
    arrival_distance_m: float = 1.5
    max_path_mean_risk: float = 0.35
    max_path_max_risk: float = 0.65

    def validate(self):
        values = tuple(self.__dict__.values())
        if not all(math.isfinite(value) and value >= 0 for value in values):
            raise ValueError('terminal guard values must be finite/nonnegative')
        if (self.trigger_distance_m <= 0 or self.endpoint_distance_m <= 0 or
                self.arrival_distance_m <= 0 or
                self.arrival_distance_m > self.endpoint_distance_m or
                self.max_path_mean_risk > 1 or self.max_path_max_risk > 1):
            raise ValueError('invalid terminal guard thresholds')


def choose_terminal_guard_candidate(observation, proposed_node_id, robot_xy,
                                    goal_xy,
                                    config=GoalTerminalGuardConfig()):
    """仅选已进入 action mask 且路径风险达标、终点靠近目标的候选。

    不用路径中途经过目标附近来替代候选终点接近目标；不读取场景真值。
    如果没有合格终点，则保持 PPO 原动作。规则只供冻结评估，不供 PPO 更新。
    """
    config.validate()
    if not all(math.isfinite(value) for value in (*robot_xy, *goal_xy)):
        raise ValueError('robot and goal coordinates must be finite')
    proposed = observation.candidate_for_node(proposed_node_id)
    robot_distance = math.hypot(robot_xy[0] - goal_xy[0],
                                robot_xy[1] - goal_xy[1])
    proposed_distance = math.hypot(proposed.x - goal_xy[0],
                                   proposed.y - goal_xy[1])
    details = {'robot_goal_distance_m': robot_distance,
               'proposed_endpoint_goal_distance_m': proposed_distance,
               'eligible_count': 0, 'reason': 'OUTSIDE_TRIGGER'}
    if robot_distance > config.trigger_distance_m:
        return proposed, details
    if proposed_distance <= config.arrival_distance_m:
        details['reason'] = 'PPO_ENDPOINT_IN_ARRIVAL_NEIGHBORHOOD'
        return proposed, details
    legal_indices = set(observation.candidate_indices)
    eligible = []
    for candidate in observation.candidates:
        if candidate.node_index not in legal_indices:
            raise ValueError('candidate missing from action mask')
        if not candidate.path_node_ids:
            continue
        endpoint_distance = math.hypot(candidate.x - goal_xy[0],
                                       candidate.y - goal_xy[1])
        values = (endpoint_distance, candidate.path_distance,
                  candidate.path_mean_risk, candidate.path_max_risk,
                  candidate.path_integrated_risk)
        if not all(math.isfinite(value) for value in values):
            raise ValueError('candidate has nonfinite path features')
        if (endpoint_distance <= config.endpoint_distance_m and
                candidate.path_mean_risk <= config.max_path_mean_risk and
                candidate.path_max_risk <= config.max_path_max_risk):
            eligible.append((
                0 if endpoint_distance <= config.arrival_distance_m else 1,
                endpoint_distance, candidate.path_distance,
                candidate.path_integrated_risk, candidate.node_id,
                candidate))
    details['eligible_count'] = len(eligible)
    if not eligible:
        details['reason'] = 'NO_SAFE_NEAR_GOAL_ENDPOINT'
        return proposed, details
    selected = min(eligible)[-1]
    if selected.node_id == proposed.node_id:
        details['reason'] = 'PPO_ENDPOINT_BEST'
    else:
        details['reason'] = 'TERMINAL_OVERRIDE'
    details['selected_endpoint_goal_distance_m'] = math.hypot(
        selected.x - goal_xy[0], selected.y - goal_xy[1])
    return selected, details
