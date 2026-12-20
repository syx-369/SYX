"""与 ROS 解耦的 Greedy 闭环执行状态机和安全图路径工具。"""

from dataclasses import dataclass
import heapq
import math
from typing import Dict, List, Optional, Sequence, Tuple


IDLE = 'IDLE'
WAITING_FOR_VALID_TARGET = 'WAITING_FOR_VALID_TARGET'
SENDING_TARGET = 'SENDING_TARGET'
EXECUTING = 'EXECUTING'
REACHED = 'REACHED'
FAILED = 'FAILED'
CANCELLED = 'CANCELLED'
SAFE_STOP = 'SAFE_STOP'


@dataclass(frozen=True)
class ExecutionNode:
    node_id: int
    x: float
    y: float
    terrain_risk: float
    visited: bool


@dataclass(frozen=True)
class ExecutionEdge:
    from_id: int
    to_id: int
    distance: float
    mean_risk: float
    max_risk: float
    execution_safe: bool
    unknown_ratio: float = 0.0


@dataclass(frozen=True)
class TargetInput:
    target_id: int
    x: float
    y: float
    score: float
    frontier_utility: float
    terrain_risk: float
    path_distance: float
    path_mean_risk: float
    valid: bool
    received_time: float
    reason: str = ''


@dataclass(frozen=True)
class ExecutionConfig:
    enable_execution: bool = False
    max_robot_node_distance: float = 3.0
    max_target_terrain_risk: float = 0.8
    waypoint_lookahead_distance: float = 3.0
    goal_tolerance: float = 1.5
    base_timeout: float = 20.0
    timeout_per_meter: float = 8.0
    stale_timeout: float = 5.0
    planner_grace_time: float = 5.0
    planner_failure_timeout: float = 5.0
    graph_revalidation_grace_time: float = 2.5
    target_reassociation_distance: float = 2.1
    terminal_hold_time: float = 1.0
    max_target_failures: int = 2
    blacklist_duration: float = 30.0
    max_odom_jump: float = 2.0
    path_planner: str = 'distance_dijkstra'
    terrain_mean_weight: float = 2.0
    terrain_max_weight: float = 1.0
    unknown_weight: float = 0.5
    risk_constraint_max_edge_risk: float = 0.65
    risk_constraint_max_unknown_ratio: float = 0.5
    progress_timeout: float = 0.0
    progress_min_distance: float = 0.5
    progress_grace_time: float = 10.0

    def validate(self):
        positive = (
            self.max_robot_node_distance, self.max_target_terrain_risk,
            self.waypoint_lookahead_distance, self.goal_tolerance,
            self.base_timeout, self.timeout_per_meter, self.stale_timeout,
            self.planner_grace_time, self.planner_failure_timeout,
            self.max_odom_jump)
        if any(value <= 0.0 for value in positive):
            raise ValueError('execution manager positive parameters must be > 0')
        if self.terminal_hold_time < 0.0 or self.blacklist_duration < 0.0:
            raise ValueError('hold/blacklist durations must be non-negative')
        if (self.graph_revalidation_grace_time < 0.0 or
                self.target_reassociation_distance < 0.0):
            raise ValueError('graph grace/reassociation parameters must be non-negative')
        if self.progress_timeout < 0.0 or self.progress_grace_time < 0.0:
            raise ValueError('progress timeout/grace must be non-negative')
        if self.progress_min_distance <= 0.0:
            raise ValueError('progress_min_distance must be > 0')
        if not 0.0 < self.max_target_terrain_risk <= 1.0:
            raise ValueError('max_target_terrain_risk must be in (0, 1]')
        if self.max_target_failures < 1:
            raise ValueError('max_target_failures must be >= 1')
        if self.path_planner not in (
                'distance_dijkstra', 'terrain_astar', 'risk_constrained'):
            raise ValueError('unsupported path_planner: ' + self.path_planner)
        if any(value < 0.0 for value in (
                self.terrain_mean_weight, self.terrain_max_weight,
                self.unknown_weight)):
            raise ValueError('path cost weights must be non-negative')
        if not 0.0 <= self.risk_constraint_max_edge_risk <= 1.0:
            raise ValueError('risk_constraint_max_edge_risk must be in [0, 1]')
        if not 0.0 <= self.risk_constraint_max_unknown_ratio <= 1.0:
            raise ValueError(
                'risk_constraint_max_unknown_ratio must be in [0, 1]')


@dataclass(frozen=True)
class SafePath:
    node_ids: Tuple[int, ...]
    distance: float
    mean_risk: float
    max_risk: float
    waypoint_node_id: int
    waypoint_x: float
    waypoint_y: float


@dataclass(frozen=True)
class ExecutionAction:
    kind: str
    reason: str = ''
    target_id: Optional[int] = None
    waypoint_x: Optional[float] = None
    waypoint_y: Optional[float] = None
    cycle: Optional[dict] = None


def _nearest_node(nodes: Dict[int, ExecutionNode], position: Tuple[float, float],
                  maximum_distance: float) -> Optional[int]:
    if not nodes:
        return None
    x, y = position
    nearest = min(nodes.values(), key=lambda node: (
        math.hypot(node.x - x, node.y - y), node.node_id))
    if math.hypot(nearest.x - x, nearest.y - y) > maximum_distance + 1e-9:
        return None
    return nearest.node_id


def safe_shortest_path(nodes: Sequence[ExecutionNode], edges: Sequence[ExecutionEdge],
                       robot_position: Tuple[float, float], target_id: int,
                       max_robot_node_distance: float,
                       waypoint_lookahead_distance: float,
                       path_planner: str = 'distance_dijkstra',
                       terrain_mean_weight: float = 2.0,
                       terrain_max_weight: float = 1.0,
                       unknown_weight: float = 0.5,
                       risk_constraint_max_edge_risk: float = 0.65,
                       risk_constraint_max_unknown_ratio: float = 0.5
                       ) -> Optional[SafePath]:
    """只用 execution_safe 边计算路径；默认保留原 Dijkstra。"""
    by_id = {node.node_id: node for node in nodes}
    if target_id not in by_id:
        return None
    source_id = _nearest_node(by_id, robot_position, max_robot_node_distance)
    if source_id is None:
        return None
    adjacency = {node_id: [] for node_id in by_id}
    for edge in edges:
        if (not edge.execution_safe or edge.distance <= 0.0 or
                edge.from_id not in by_id or edge.to_id not in by_id):
            continue
        adjacency[edge.from_id].append((edge.to_id, edge))
        adjacency[edge.to_id].append((edge.from_id, edge))
    for neighbors in adjacency.values():
        neighbors.sort(key=lambda item: item[0])

    if path_planner not in (
            'distance_dijkstra', 'terrain_astar', 'risk_constrained'):
        raise ValueError('unsupported path_planner: ' + path_planner)
    distances = {source_id: 0.0}
    predecessors = {}
    predecessor_edges = {}
    target_node = by_id[target_id]

    def heuristic(node_id):
        if path_planner == 'distance_dijkstra':
            return 0.0
        node = by_id[node_id]
        return math.hypot(node.x - target_node.x, node.y - target_node.y)

    queue = [(heuristic(source_id), 0.0, source_id)]
    while queue:
        _, distance, node_id = heapq.heappop(queue)
        if distance > distances[node_id] + 1e-12:
            continue
        if node_id == target_id:
            break
        for neighbor_id, edge in adjacency[node_id]:
            if path_planner == 'risk_constrained' and (
                    edge.max_risk > risk_constraint_max_edge_risk or
                    edge.unknown_ratio > risk_constraint_max_unknown_ratio):
                continue
            edge_cost = edge.distance
            if path_planner != 'distance_dijkstra':
                edge_cost *= (
                    1.0 + terrain_mean_weight * edge.mean_risk
                    + terrain_max_weight * edge.max_risk
                    + unknown_weight * edge.unknown_ratio)
            new_distance = distance + edge_cost
            old_distance = distances.get(neighbor_id, math.inf)
            old_predecessor = predecessors.get(neighbor_id, math.inf)
            if (new_distance < old_distance - 1e-12 or
                    (abs(new_distance - old_distance) <= 1e-12 and
                     node_id < old_predecessor)):
                distances[neighbor_id] = new_distance
                predecessors[neighbor_id] = node_id
                predecessor_edges[neighbor_id] = edge
                heapq.heappush(queue, (
                    new_distance + heuristic(neighbor_id), new_distance,
                    neighbor_id))
    if target_id not in distances:
        return None

    node_ids = [target_id]
    path_edges = []
    cursor = target_id
    while cursor != source_id:
        path_edges.append(predecessor_edges[cursor])
        cursor = predecessors[cursor]
        node_ids.append(cursor)
    node_ids.reverse()
    path_edges.reverse()
    total_distance = sum(edge.distance for edge in path_edges)
    integrated_risk = sum(edge.mean_risk * edge.distance for edge in path_edges)
    mean_risk = integrated_risk / total_distance if total_distance > 1e-12 else 0.0
    max_risk = max((edge.max_risk for edge in path_edges), default=0.0)

    waypoint_id = target_id
    accumulated = 0.0
    for index, edge in enumerate(path_edges):
        accumulated += edge.distance
        waypoint_id = node_ids[index + 1]
        if accumulated >= waypoint_lookahead_distance - 1e-9:
            break
    waypoint = by_id[waypoint_id]
    return SafePath(
        node_ids=tuple(node_ids), distance=total_distance,
        mean_risk=mean_risk, max_risk=max_risk,
        waypoint_node_id=waypoint_id,
        waypoint_x=waypoint.x, waypoint_y=waypoint.y)


class ExecutionManagerCore:
    """目标锁、重验证、watchdog 与目标周期记录的确定性状态机。"""

    def __init__(self, config: ExecutionConfig):
        config.validate()
        self.config = config
        self.state = IDLE
        self.state_reason = 'initialized'
        self.nodes: Tuple[ExecutionNode, ...] = ()
        self.edges: Tuple[ExecutionEdge, ...] = ()
        self.graph_time: Optional[float] = None
        self.map_time: Optional[float] = None
        self.pose_time: Optional[float] = None
        self.planner_time: Optional[float] = None
        self.target_time: Optional[float] = None
        self.pose: Optional[Tuple[float, float]] = None
        self.latest_target: Optional[TargetInput] = None
        self.planner_path_size = 0
        self.planner_failure_since: Optional[float] = None
        self.active_target: Optional[TargetInput] = None
        # 策略动作的语义目标保持不变；图重建时只允许执行路径的图目标
        # 做保守的空间重关联，不改变 PPO 动作与回报归属。
        self.active_graph_target_id: Optional[int] = None
        self.active_path: Optional[SafePath] = None
        self.active_waypoint_id: Optional[int] = None
        self.accepted_time: Optional[float] = None
        self.deadline: Optional[float] = None
        self.terminal_time: Optional[float] = None
        self.active_travel_distance = 0.0
        self.total_travel_distance = 0.0
        self._last_pose_for_distance: Optional[Tuple[float, float]] = None
        self._last_pose_distance_time: Optional[float] = None
        self.target_sequence = 0
        self.failure_counts: Dict[int, int] = {}
        self.blacklist_until: Dict[int, float] = {}
        self.graph_issue_reason: Optional[str] = None
        self.graph_issue_since: Optional[float] = None
        self.target_reassociation_count = 0
        self.last_reassociation_distance: Optional[float] = None
        self.best_goal_distance: Optional[float] = None
        self.last_progress_time: Optional[float] = None
        # Informative Graph 以约 1 Hz 更新 visited。目标刚到达后，Selector 可能短暂
        # 继续发布同一 ID；执行层永久记住已到达的稳定格点 ID，避免伪重复周期。
        self.completed_target_ids = set()

    def start(self):
        self.state = WAITING_FOR_VALID_TARGET
        self.state_reason = 'waiting for valid target'

    def update_graph(self, nodes: Sequence[ExecutionNode],
                     edges: Sequence[ExecutionEdge], now: float):
        self.nodes = tuple(nodes)
        self.edges = tuple(edges)
        self.graph_time = now

    def update_map(self, now: float):
        self.map_time = now

    def update_target(self, target: TargetInput, now: float):
        self.latest_target = target
        self.target_time = now

    def update_pose(self, x: float, y: float, now: float):
        position = (x, y)
        if (self._last_pose_for_distance is not None and
                self._last_pose_distance_time is not None and
                now >= self._last_pose_distance_time):
            delta = math.hypot(
                x - self._last_pose_for_distance[0],
                y - self._last_pose_for_distance[1])
            if delta <= self.config.max_odom_jump:
                self.total_travel_distance += delta
                if self.active_target is not None:
                    self.active_travel_distance += delta
        self._last_pose_for_distance = position
        self._last_pose_distance_time = now
        self.pose = position
        self.pose_time = now

    def update_planner_path(self, path_size: int, now: float):
        self.planner_path_size = path_size
        self.planner_time = now
        # Local Planner 在尚无目标时也会持续发布空路径。此时不能启动失败
        # 计时，否则新目标刚被接受就会继承一个已经超时的旧计时器。
        if self.active_target is None or self.state not in (
                SENDING_TARGET, EXECUTING):
            self.planner_failure_since = None
            return
        if path_size <= 1:
            if self.planner_failure_since is None:
                self.planner_failure_since = now
        else:
            self.planner_failure_since = None

    def _node_by_id(self):
        return {node.node_id: node for node in self.nodes}

    def _plan_to(self, target_id: int) -> Optional[SafePath]:
        if self.pose is None:
            return None
        return safe_shortest_path(
            self.nodes, self.edges, self.pose, target_id,
            self.config.max_robot_node_distance,
            self.config.waypoint_lookahead_distance,
            self.config.path_planner,
            self.config.terrain_mean_weight,
            self.config.terrain_max_weight,
            self.config.unknown_weight,
            self.config.risk_constraint_max_edge_risk,
            self.config.risk_constraint_max_unknown_ratio)

    def _clear_graph_issue(self):
        self.graph_issue_reason = None
        self.graph_issue_since = None

    def _defer_graph_issue(self, reason: str, now: float):
        """短时图抖动期间保留目标和 Local Planner，不立即停车。"""
        if self.graph_issue_reason != reason or self.graph_issue_since is None:
            self.graph_issue_reason = reason
            self.graph_issue_since = now
        age = max(0.0, now - self.graph_issue_since)
        if age < self.config.graph_revalidation_grace_time:
            self.state_reason = 'waiting for graph recovery: {} ({:.1f}s)'.format(
                reason, age)
            return []
        return self._finish(CANCELLED, 'CANCELLED', reason, now)

    def _reassociate_active_target(self):
        """寻找原目标坐标附近、仍可从机器人到达的替代图节点。"""
        if (self.active_target is None or
                self.config.target_reassociation_distance <= 0.0):
            return None, None, None
        candidates = []
        for node in self.nodes:
            distance = math.hypot(
                node.x - self.active_target.x,
                node.y - self.active_target.y)
            if (distance <= self.config.target_reassociation_distance + 1e-9 and
                    node.terrain_risk < self.config.max_target_terrain_risk):
                candidates.append((distance, node.node_id))
        for distance, node_id in sorted(candidates):
            path = self._plan_to(node_id)
            if path is not None:
                return node_id, path, distance
        return None, None, None

    def graph_diagnostics(self, now: float) -> dict:
        """导出活动目标与当前图的对应关系，供冷启动审计使用。"""
        issue_age = 0.0
        if self.graph_issue_since is not None:
            issue_age = max(0.0, now - self.graph_issue_since)
        common = {
            'active_graph_target_id': (
                self.active_graph_target_id
                if self.active_graph_target_id is not None else -1),
            'graph_validation_issue': self.graph_issue_reason or '',
            'graph_validation_issue_age_s': issue_age,
            'target_reassociation_count': self.target_reassociation_count,
            'last_reassociation_distance_m': (
                self.last_reassociation_distance
                if self.last_reassociation_distance is not None else -1.0),
            'best_goal_distance_m': (
                self.best_goal_distance
                if self.best_goal_distance is not None else -1.0),
            'goal_progress_age_s': (
                max(0.0, now - self.last_progress_time)
                if self.last_progress_time is not None else -1.0),
        }
        if self.active_target is None:
            common.update({
                'active_target_present': False,
                'active_target_nearest_node_id': -1,
                'active_target_nearest_distance_m': -1.0,
                'current_goal_distance_m': -1.0,
            })
            return common
        by_id = self._node_by_id()
        nearest = None
        if self.nodes:
            nearest = min(self.nodes, key=lambda node: (
                math.hypot(node.x - self.active_target.x,
                           node.y - self.active_target.y), node.node_id))
        common.update({
            'active_target_present': self.active_target.target_id in by_id,
            'active_target_nearest_node_id': nearest.node_id if nearest else -1,
            'active_target_nearest_distance_m': (
                math.hypot(nearest.x - self.active_target.x,
                           nearest.y - self.active_target.y)
                if nearest else -1.0),
            'current_goal_distance_m': (
                math.hypot(self.pose[0] - self.active_target.x,
                           self.pose[1] - self.active_target.y)
                if self.pose is not None else -1.0),
        })
        return common

    def _target_is_acceptable(self, target: TargetInput, now: float):
        if not target.valid:
            return False, 'greedy target invalid', None
        if target.target_id in self.completed_target_ids:
            return False, 'target already completed', None
        if self.blacklist_until.get(target.target_id, -math.inf) > now:
            return False, 'target temporarily blacklisted', None
        node = self._node_by_id().get(target.target_id)
        if node is None:
            return False, 'target disappeared', None
        if node.visited:
            return False, 'target already visited', None
        if node.terrain_risk >= self.config.max_target_terrain_risk:
            return False, 'target terrain risk too high', None
        path = self._plan_to(target.target_id)
        if path is None:
            return False, 'execution-safe path unavailable', None
        return True, 'target accepted', path

    def _watchdog_reason(self, now: float) -> Optional[str]:
        for name, stamp in (
                ('odom', self.pose_time), ('terrain map', self.map_time),
                ('informative graph', self.graph_time),
                ('greedy target', self.target_time)):
            if stamp is None or now - stamp > self.config.stale_timeout:
                return name + ' stale'
        if (self.accepted_time is not None and
                now - self.accepted_time > self.config.planner_grace_time and
                (self.planner_time is None or
                 now - self.planner_time > self.config.stale_timeout)):
            return 'local planner stale'
        return None

    def _cycle_record(self, result: str, now: float, reason: str) -> dict:
        target = self.active_target
        path = self.active_path
        return {
            'target_sequence': self.target_sequence,
            'target_id': target.target_id,
            'selected_time': target.received_time,
            'accepted_time': self.accepted_time,
            'finished_time': now,
            'target_x': target.x,
            'target_y': target.y,
            'initial_score': target.score,
            'initial_frontier_utility': target.frontier_utility,
            'initial_path_distance': path.distance if path else target.path_distance,
            'initial_path_risk': path.mean_risk if path else target.path_mean_risk,
            'result': result,
            'actual_travel_distance': self.active_travel_distance,
            'execution_duration': now - self.accepted_time,
            'cancel_reason': reason,
            'target_reassociation_count': self.target_reassociation_count,
            'last_reassociation_distance_m': (
                self.last_reassociation_distance
                if self.last_reassociation_distance is not None else -1.0),
            'best_goal_distance_m': (
                self.best_goal_distance
                if self.best_goal_distance is not None else -1.0),
            'goal_progress_age_s': (
                max(0.0, now - self.last_progress_time)
                if self.last_progress_time is not None else -1.0),
        }

    def _finish(self, state: str, result: str, reason: str, now: float):
        cycle = self._cycle_record(result, now, reason)
        if result == 'REACHED':
            self.completed_target_ids.add(self.active_target.target_id)
        if result in ('FAILED', 'TIMEOUT'):
            target_id = self.active_target.target_id
            failures = self.failure_counts.get(target_id, 0) + 1
            self.failure_counts[target_id] = failures
            if failures >= self.config.max_target_failures:
                self.blacklist_until[target_id] = now + self.config.blacklist_duration
        self.state = state
        self.state_reason = reason
        self.terminal_time = now
        return [ExecutionAction('STOP', reason, cycle=cycle),
                ExecutionAction('CYCLE_FINISHED', reason, cycle=cycle)]

    def _clear_active(self):
        self.active_target = None
        self.active_graph_target_id = None
        self.active_path = None
        self.active_waypoint_id = None
        self.accepted_time = None
        self.deadline = None
        self.terminal_time = None
        self.active_travel_distance = 0.0
        self.planner_failure_since = None
        self._clear_graph_issue()
        self.target_reassociation_count = 0
        self.last_reassociation_distance = None
        self.best_goal_distance = None
        self.last_progress_time = None

    def resume_from_safe_stop(self):
        if self.state != SAFE_STOP:
            return False
        self._clear_active()
        self.state = WAITING_FOR_VALID_TARGET
        self.state_reason = 'manual resume'
        return True

    def tick(self, now: float) -> List[ExecutionAction]:
        if self.state == IDLE:
            self.start()

        if self.state in (REACHED, FAILED, CANCELLED):
            if now - self.terminal_time >= self.config.terminal_hold_time:
                self._clear_active()
                self.state = WAITING_FOR_VALID_TARGET
                self.state_reason = 'waiting for next target'
                return [ExecutionAction('STATE_CHANGED', self.state_reason)]
            return []

        if self.state == SAFE_STOP:
            return [ExecutionAction('STOP', self.state_reason)]

        if self.state == WAITING_FOR_VALID_TARGET:
            if self.latest_target is None or self.pose is None or not self.nodes:
                return [ExecutionAction('STOP', 'waiting for inputs')]
            acceptable, reason, path = self._target_is_acceptable(
                self.latest_target, now)
            if not acceptable:
                self.state_reason = reason
                return [ExecutionAction('STOP', reason)]
            self.target_sequence += 1
            self.active_target = self.latest_target
            self.active_graph_target_id = self.latest_target.target_id
            self.active_path = path
            self.active_waypoint_id = path.waypoint_node_id
            self.accepted_time = now
            # 每个目标必须拥有独立的 Planner 生命周期。目标下发前积累的
            # 空路径状态不能污染本次执行。
            self.planner_failure_since = None
            self._clear_graph_issue()
            self.target_reassociation_count = 0
            self.last_reassociation_distance = None
            self.best_goal_distance = math.hypot(
                self.pose[0] - self.active_target.x,
                self.pose[1] - self.active_target.y)
            self.last_progress_time = now
            self.deadline = (now + self.config.base_timeout +
                             self.config.timeout_per_meter * path.distance)
            self.active_travel_distance = 0.0
            self.state = SENDING_TARGET
            self.state_reason = 'sending target to local planner'
            return [ExecutionAction(
                'SEND_GOAL', self.state_reason, self.active_target.target_id,
                path.waypoint_x, path.waypoint_y)]

        if self.state == SENDING_TARGET:
            self.state = EXECUTING
            self.state_reason = ('dry-run target locked' if not self.config.enable_execution
                                 else 'target locked and executing')
            kind = 'STOP' if not self.config.enable_execution else 'RELEASE_STOP'
            return [ExecutionAction(kind, self.state_reason,
                                    self.active_target.target_id)]

        if self.state != EXECUTING:
            return []

        distance_to_goal = math.hypot(
            self.pose[0] - self.active_target.x,
            self.pose[1] - self.active_target.y)
        if distance_to_goal <= self.config.goal_tolerance:
            return self._finish(REACHED, 'REACHED', 'goal tolerance reached', now)

        if (self.best_goal_distance is None or
                distance_to_goal <= (self.best_goal_distance -
                                     self.config.progress_min_distance)):
            self.best_goal_distance = distance_to_goal
            self.last_progress_time = now

        if not self.config.enable_execution:
            return [ExecutionAction('STOP', 'dry-run: execution disabled')]

        stale_reason = self._watchdog_reason(now)
        if stale_reason is not None:
            cycle = self._cycle_record('CANCELLED', now, stale_reason)
            self.state = SAFE_STOP
            self.state_reason = stale_reason
            self.terminal_time = now
            return [ExecutionAction('STOP', stale_reason, cycle=cycle),
                    ExecutionAction('CYCLE_FINISHED', stale_reason, cycle=cycle)]

        if (self.config.progress_timeout > 0.0 and
                self.accepted_time is not None and
                self.last_progress_time is not None and
                now - self.accepted_time >= self.config.progress_grace_time and
                now - self.last_progress_time >= self.config.progress_timeout):
            return self._finish(
                FAILED, 'FAILED', 'execution stalled: no goal progress', now)

        # active target 已锁定。Selector 随新图发布的 invalid 仅表示当前没有
        # 新候选，不能取消正在执行的旧目标；安全性由下方独立重验证。
        node = self._node_by_id().get(self.active_target.target_id)
        if (node is not None and
                node.terrain_risk >= self.config.max_target_terrain_risk):
            return self._finish(
                CANCELLED, 'CANCELLED', 'target terrain became unsafe', now)

        # visited 是探索记账而不是导航完成条件。visited_radius 大于
        # goal_tolerance 时，按 visited 取消会在冷启动阶段提前终止目标。
        path = self._plan_to(self.active_target.target_id) if node else None
        graph_target_id = self.active_target.target_id if path else None
        reassociation_distance = None
        if path is None:
            (graph_target_id, path,
             reassociation_distance) = self._reassociate_active_target()
        if path is None:
            reason = ('target disappeared' if node is None else
                      'execution-safe path disappeared')
            return self._defer_graph_issue(reason, now)

        recovered_from_graph_issue = self.graph_issue_reason is not None
        self._clear_graph_issue()
        if graph_target_id != self.active_graph_target_id:
            self.active_graph_target_id = graph_target_id
            if graph_target_id != self.active_target.target_id:
                self.target_reassociation_count += 1
                self.last_reassociation_distance = reassociation_distance
        if graph_target_id != self.active_target.target_id:
            self.state_reason = 'target spatially reassociated'
        elif recovered_from_graph_issue:
            self.state_reason = 'graph recovered; target locked and executing'
        self.active_path = path
        if path.waypoint_node_id != self.active_waypoint_id:
            self.active_waypoint_id = path.waypoint_node_id
            return [ExecutionAction(
                'SEND_GOAL', 'advanced graph lookahead waypoint',
                self.active_target.target_id, path.waypoint_x, path.waypoint_y)]

        if self.deadline is not None and now >= self.deadline:
            return self._finish(FAILED, 'TIMEOUT', 'execution timeout', now)
        # 先给新目标完整的规划宽限，再要求空路径连续保持 failure_timeout。
        # 这样 planner_grace_time 与 planner_failure_timeout 的语义相互独立。
        failure_start = None
        if (self.planner_failure_since is not None and
                self.accepted_time is not None):
            failure_start = max(
                self.planner_failure_since,
                self.accepted_time + self.config.planner_grace_time)
        if (failure_start is not None and
                now - failure_start >= self.config.planner_failure_timeout):
            return self._finish(FAILED, 'FAILED', 'local planner has no path', now)
        return []
