"""已知终点、未知地图导航的目标引导 Frontier 基线（不依赖 ROS）。

只选择现有 GraphObservation 中已通过 action mask 的候选，不读取完整场景。
这只是在线未知区域阶段的子目标选择器；终点可见后的最后一段执行另行验证。
"""

from dataclasses import dataclass
import math
from typing import Optional

from terrain_graph.drl_observation import ActionCandidate, GraphObservation


@dataclass(frozen=True)
class GoalFrontierConfig:
    path_distance_weight: float = 0.35
    integrated_risk_weight: float = 0.70
    frontier_utility_weight: float = 1.0

    def validate(self):
        values = (self.path_distance_weight, self.integrated_risk_weight,
                  self.frontier_utility_weight)
        if not all(math.isfinite(value) and value >= 0.0 for value in values):
            raise ValueError('goal frontier weights must be finite and nonnegative')


@dataclass(frozen=True)
class GoalFrontierChoice:
    candidate: ActionCandidate
    score: float
    remaining_straight_distance_m: float


def choose_goal_frontier(observation: GraphObservation, goal_x: float,
                         goal_y: float,
                         config: GoalFrontierConfig = GoalFrontierConfig()
                         ) -> Optional[GoalFrontierChoice]:
    """最小化到终点的直线余距、当前安全路径长度和累计地形风险。

Frontier utility 只作弱探索引导。直线余距不是未知环境中的真实路径长度，
因此本函数不保证全局最优，也不能替代终点已可见时的图搜索。
    """
    config.validate()
    if not math.isfinite(goal_x) or not math.isfinite(goal_y):
        raise ValueError('goal coordinates must be finite')
    legal_indices = set(observation.candidate_indices)
    ranked = []
    for candidate in observation.candidates:
        if candidate.node_index not in legal_indices:
            raise ValueError('candidate is not in the action mask')
        remaining = math.hypot(candidate.x - goal_x, candidate.y - goal_y)
        if not all(math.isfinite(value) for value in
                   (remaining, candidate.path_distance,
                    candidate.path_integrated_risk,
                    candidate.frontier_utility)):
            raise ValueError('candidate has nonfinite features')
        score = (-remaining
                 - config.path_distance_weight * candidate.path_distance
                 - config.integrated_risk_weight * candidate.path_integrated_risk
                 + config.frontier_utility_weight * candidate.frontier_utility)
        ranked.append((score, -candidate.node_id, candidate, remaining))
    if not ranked:
        return None
    score, _, candidate, remaining = max(ranked)
    return GoalFrontierChoice(candidate, score, remaining)
