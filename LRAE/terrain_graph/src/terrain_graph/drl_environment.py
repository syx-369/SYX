"""Terrain-Graph-DRL-v0 的 episode、reward 与异步执行环境核心。"""

from dataclasses import asdict, dataclass
import math
from typing import Dict, FrozenSet, Optional, Sequence, Tuple

from terrain_graph.drl_observation import (
    ActionCandidate, GraphObservation, ObservationConfig, PolicyEdge, PolicyNode,
    build_observation,
)


@dataclass(frozen=True)
class RewardConfig:
    exploration_gain_scale_m2: float = 10.0
    w_exploration: float = 1.0
    w_travel: float = 0.05
    w_terrain: float = 0.2
    failure_penalty: float = 2.0
    finish_bonus: float = 5.0

    def validate(self):
        if self.exploration_gain_scale_m2 <= 0.0:
            raise ValueError('exploration_gain_scale_m2 must be > 0')
        if min(self.w_exploration, self.w_travel, self.w_terrain,
               self.failure_penalty, self.finish_bonus) < 0.0:
            raise ValueError('reward weights must be non-negative')


@dataclass(frozen=True)
class EpisodeConfig:
    max_steps: int = 8
    max_sim_time_s: float = 180.0
    success_known_area_gain_m2: float = 150.0
    mask_failed_entry_edges: bool = False
    mask_stalled_entry_edges: bool = False

    def validate(self):
        if self.max_steps < 1:
            raise ValueError('max_steps must be >= 1')
        if self.max_sim_time_s <= 0.0:
            raise ValueError('max_sim_time_s must be > 0')
        if self.success_known_area_gain_m2 <= 0.0:
            raise ValueError('success_known_area_gain_m2 must be > 0')


@dataclass(frozen=True)
class PendingStep:
    action: ActionCandidate
    known_area_before_m2: float
    travel_before_m: float
    started_sim_time_s: float


@dataclass(frozen=True)
class RewardBreakdown:
    reward: float
    exploration_gain_raw_m2: float
    exploration_gain_positive_m2: float
    travel_distance_m: float
    terrain_cost_risk_m: float
    exploration_term: float
    travel_term: float
    terrain_term: float
    failure_term: float
    finish_term: float


@dataclass(frozen=True)
class StepResult:
    observation: Optional[GraphObservation]
    reward: float
    done: bool
    info: Dict[str, object]


class TerrainGraphRLEnvironment:
    """ROS 外壳驱动的标准环境核心；begin/complete 对应异步 step(action)。"""

    FAILURE_OUTCOMES = frozenset(('FAILED', 'TIMEOUT', 'SAFE_STOP'))
    NORMAL_CANCELLATION_REASONS = frozenset((
        'target became visited', 'target disappeared',
        'greedy target became invalid',
    ))

    def __init__(self, observation_config: ObservationConfig,
                 reward_config: RewardConfig, episode_config: EpisodeConfig):
        observation_config.validate()
        reward_config.validate()
        episode_config.validate()
        self.observation_config = observation_config
        self.reward_config = reward_config
        self.episode_config = episode_config
        self.nodes: Tuple[PolicyNode, ...] = ()
        self.edges: Tuple[PolicyEdge, ...] = ()
        self.robot_position: Optional[Tuple[float, float]] = None
        self.known_area_m2 = 0.0
        self.travel_distance_m = 0.0
        self.sim_time_s = 0.0
        self.initial_known_area_m2 = 0.0
        self.initial_travel_distance_m = 0.0
        self.started_sim_time_s = 0.0
        self.steps = 0
        self.total_reward = 0.0
        self.failure_count = 0
        self.attempted_node_ids: FrozenSet[int] = frozenset()
        self.failed_entry_edges: FrozenSet[Tuple[int, int]] = frozenset()
        self.pending: Optional[PendingStep] = None
        self._reset = False

    def update_state(self, nodes: Sequence[PolicyNode], edges: Sequence[PolicyEdge],
                     robot_position: Tuple[float, float], known_area_m2: float,
                     travel_distance_m: float, sim_time_s: float) -> None:
        self.nodes = tuple(nodes)
        self.edges = tuple(edges)
        self.robot_position = tuple(robot_position)
        self.known_area_m2 = float(known_area_m2)
        self.travel_distance_m = float(travel_distance_m)
        self.sim_time_s = float(sim_time_s)

    def reset(self) -> GraphObservation:
        if not self.nodes or self.robot_position is None:
            raise ValueError('state must be populated before reset')
        self.initial_known_area_m2 = self.known_area_m2
        self.initial_travel_distance_m = self.travel_distance_m
        self.started_sim_time_s = self.sim_time_s
        self.steps = 0
        self.total_reward = 0.0
        self.failure_count = 0
        self.attempted_node_ids = frozenset()
        self.failed_entry_edges = frozenset()
        self.pending = None
        self._reset = True
        return self.get_observation()

    def get_observation(self) -> GraphObservation:
        if not self._reset:
            raise RuntimeError('environment must be reset first')
        return build_observation(
            self.nodes, self.edges, self.robot_position,
            self.observation_config, self.attempted_node_ids,
            self.failed_entry_edges)

    def get_action_mask(self) -> Tuple[bool, ...]:
        return self.get_observation().action_mask

    def begin_step(self, action_node_id: int) -> ActionCandidate:
        if self.pending is not None:
            raise RuntimeError('previous action is still executing')
        observation = self.get_observation()
        action = observation.candidate_for_node(action_node_id)
        self.pending = PendingStep(
            action=action, known_area_before_m2=self.known_area_m2,
            travel_before_m=self.travel_distance_m,
            started_sim_time_s=self.sim_time_s)
        return action

    @classmethod
    def is_execution_failure(cls, outcome: str, outcome_reason: str = '') -> bool:
        if outcome in cls.FAILURE_OUTCOMES:
            return True
        if outcome != 'CANCELLED':
            return False
        return outcome_reason not in cls.NORMAL_CANCELLATION_REASONS

    def compute_reward(self, outcome: str, finish: bool,
                       outcome_reason: str = '') -> RewardBreakdown:
        if self.pending is None:
            raise RuntimeError('no pending action')
        raw_gain = self.known_area_m2 - self.pending.known_area_before_m2
        positive_gain = max(0.0, raw_gain)
        travel = max(0.0, self.travel_distance_m - self.pending.travel_before_m)
        terrain_cost = self.pending.action.path_mean_risk * travel
        exploration_term = (self.reward_config.w_exploration * positive_gain /
                            self.reward_config.exploration_gain_scale_m2)
        travel_term = -self.reward_config.w_travel * travel
        terrain_term = -self.reward_config.w_terrain * terrain_cost
        failure_term = (-self.reward_config.failure_penalty
                        if self.is_execution_failure(
                            outcome, outcome_reason) else 0.0)
        finish_term = self.reward_config.finish_bonus if finish else 0.0
        reward = (exploration_term + travel_term + terrain_term +
                  failure_term + finish_term)
        return RewardBreakdown(
            reward=reward, exploration_gain_raw_m2=raw_gain,
            exploration_gain_positive_m2=positive_gain,
            travel_distance_m=travel, terrain_cost_risk_m=terrain_cost,
            exploration_term=exploration_term, travel_term=travel_term,
            terrain_term=terrain_term, failure_term=failure_term,
            finish_term=finish_term)

    def is_done(self, candidate_count: Optional[int] = None,
                terminal_on_no_candidate: bool = True):
        gain = self.known_area_m2 - self.initial_known_area_m2
        success = gain >= self.episode_config.success_known_area_gain_m2
        timed_out = (self.sim_time_s - self.started_sim_time_s >=
                     self.episode_config.max_sim_time_s)
        step_limit = self.steps >= self.episode_config.max_steps
        no_candidate = candidate_count == 0 if candidate_count is not None else False
        return (success or timed_out or step_limit or
                (terminal_on_no_candidate and no_candidate)), {
            'success': success, 'time_limit': timed_out,
            'step_limit': step_limit, 'no_candidate': no_candidate,
        }

    def complete_step(self, outcome: str, outcome_reason: str = '') -> StepResult:
        if self.pending is None:
            raise RuntimeError('no pending action')
        attempted = self.pending.action.node_id
        self.steps += 1
        execution_failure = self.is_execution_failure(outcome, outcome_reason)
        if execution_failure:
            self.failure_count += 1
        newly_blocked_entry_edge = None
        path_node_ids = self.pending.action.path_node_ids
        block_entry = (
            (self.episode_config.mask_failed_entry_edges and
             outcome_reason == 'local planner has no path') or
            (self.episode_config.mask_stalled_entry_edges and
             outcome == 'FAILED' and
             outcome_reason == 'execution stalled: no goal progress'))
        if (block_entry and
                len(path_node_ids) >= 2):
            newly_blocked_entry_edge = (
                int(path_node_ids[0]), int(path_node_ids[1]))
            self.failed_entry_edges = frozenset(
                set(self.failed_entry_edges) | {newly_blocked_entry_edge})
        self.attempted_node_ids = frozenset(
            set(self.attempted_node_ids) | {attempted})

        gain = self.known_area_m2 - self.initial_known_area_m2
        finish = gain >= self.episode_config.success_known_area_gain_m2
        provisional = self.compute_reward(outcome, finish, outcome_reason)
        self.total_reward += provisional.reward
        self.pending = None

        observation = None
        observation_error = None
        candidate_count = 0
        try:
            observation = self.get_observation()
            candidate_count = len(observation.candidates)
        except ValueError as error:
            observation_error = str(error)
        # Informative Graph 以 1 Hz 异步重建。动作刚结束时短暂无候选并不表示
        # episode 真正结束；ROS 适配层会给新图一个有限等待窗口。
        done, terminal = self.is_done(
            candidate_count, terminal_on_no_candidate=False)
        if observation_error is not None:
            terminal['observation_error'] = observation_error
        info = {
            'outcome': outcome, 'outcome_reason': outcome_reason,
            'execution_failure': execution_failure,
            'action_node_id': attempted,
            'step': self.steps, 'known_area_m2': self.known_area_m2,
            'known_area_gain_m2': gain,
            'exploration_ratio': min(1.0, max(
                0.0, gain / self.episode_config.success_known_area_gain_m2)),
            'total_travel_distance_m': (
                self.travel_distance_m - self.initial_travel_distance_m),
            'failure_count': self.failure_count,
            'newly_blocked_entry_edge': newly_blocked_entry_edge,
            'failed_entry_edges': tuple(sorted(self.failed_entry_edges)),
            'failed_entry_edge_count': len(self.failed_entry_edges),
            'candidate_count': candidate_count,
            'reward_terms': asdict(provisional),
            'terminal': terminal,
        }
        return StepResult(observation, provisional.reward, done, info)

    def step(self, action_node_id: int, outcome: str,
             outcome_reason: str = '') -> StepResult:
        """同步测试接口；真实 ROS 执行使用 begin_step()/complete_step()。"""
        self.begin_step(action_node_id)
        return self.complete_step(outcome, outcome_reason)
