"""与 ROS 解耦的 execution-safe Greedy 目标选择核心。"""

from dataclasses import dataclass, replace
from functools import cmp_to_key
import heapq
import math
import time
from typing import Dict, Iterable, List, Optional, Sequence, Tuple


@dataclass(frozen=True)
class SelectorNode:
    node_id: int
    x: float
    y: float
    terrain_risk: float
    frontier_utility: float
    visited: bool = False


@dataclass(frozen=True)
class SelectorEdge:
    from_id: int
    to_id: int
    distance: float
    mean_risk: float
    max_risk: float
    execution_safe: bool


@dataclass(frozen=True)
class SelectorConfig:
    max_robot_node_distance: float = 3.0
    min_frontier_utility: float = 0.1
    max_target_terrain_risk: float = 0.8
    w_info: float = 1.0
    w_dist: float = 0.3
    w_risk: float = 0.5
    target_switch_margin: float = 0.1
    tie_epsilon: float = 1e-9

    def validate(self) -> None:
        if self.max_robot_node_distance < 0.0:
            raise ValueError('max_robot_node_distance must be non-negative')
        if not 0.0 <= self.min_frontier_utility <= 1.0:
            raise ValueError('min_frontier_utility must be in [0, 1]')
        if not 0.0 <= self.max_target_terrain_risk <= 1.0:
            raise ValueError('max_target_terrain_risk must be in [0, 1]')
        if self.target_switch_margin < 0.0:
            raise ValueError('target_switch_margin must be non-negative')
        if self.tie_epsilon < 0.0:
            raise ValueError('tie_epsilon must be non-negative')


@dataclass(frozen=True)
class CandidateRanking:
    rank: int
    node_id: int
    x: float
    y: float
    frontier_utility: float
    terrain_risk: float
    path_distance: float
    normalized_distance: float
    path_mean_risk: float
    path_max_risk: float
    path_integrated_risk: float
    score: float
    path_node_ids: Tuple[int, ...]


@dataclass(frozen=True)
class SelectionResult:
    valid: bool
    reason: str
    current_node_id: Optional[int]
    current_node_distance: float
    selected_target_id: Optional[int]
    selected: Optional[CandidateRanking]
    candidates: Tuple[CandidateRanking, ...]
    frontier_only_target_id: Optional[int]
    distance_aware_target_id: Optional[int]
    terrain_aware_best_id: Optional[int]
    kept_by_hysteresis: bool
    target_switched: bool
    eligible_candidate_count: int
    reachable_candidate_count: int
    safe_edge_count: int
    dijkstra_runtime_ms: float
    score_runtime_ms: float
    total_runtime_ms: float


def _invalid(reason: str, start: float, current_node_id: Optional[int] = None,
             current_node_distance: float = math.inf, safe_edge_count: int = 0,
             eligible_candidate_count: int = 0,
             reachable_candidate_count: int = 0,
             dijkstra_runtime_ms: float = 0.0) -> SelectionResult:
    return SelectionResult(
        valid=False, reason=reason, current_node_id=current_node_id,
        current_node_distance=current_node_distance, selected_target_id=None,
        selected=None, candidates=(), frontier_only_target_id=None,
        distance_aware_target_id=None, terrain_aware_best_id=None,
        kept_by_hysteresis=False, target_switched=False,
        eligible_candidate_count=eligible_candidate_count,
        reachable_candidate_count=reachable_candidate_count,
        safe_edge_count=safe_edge_count,
        dijkstra_runtime_ms=dijkstra_runtime_ms, score_runtime_ms=0.0,
        total_runtime_ms=(time.perf_counter() - start) * 1000.0)


def _build_safe_adjacency(nodes: Dict[int, SelectorNode],
                          edges: Iterable[SelectorEdge]):
    adjacency = {node_id: [] for node_id in nodes}
    safe_edge_count = 0
    for edge in edges:
        if (not edge.execution_safe or edge.distance < 0.0 or
                edge.from_id not in nodes or edge.to_id not in nodes):
            continue
        adjacency[edge.from_id].append((edge.to_id, edge))
        adjacency[edge.to_id].append((edge.from_id, edge))
        safe_edge_count += 1
    for neighbors in adjacency.values():
        neighbors.sort(key=lambda item: item[0])
    return adjacency, safe_edge_count


def _dijkstra(adjacency, source_id: int):
    distances = {source_id: 0.0}
    predecessors = {}
    predecessor_edges = {}
    queue = [(0.0, source_id)]
    while queue:
        distance, node_id = heapq.heappop(queue)
        if distance > distances[node_id] + 1e-12:
            continue
        for neighbor_id, edge in adjacency[node_id]:
            candidate_distance = distance + edge.distance
            old_distance = distances.get(neighbor_id, math.inf)
            old_predecessor = predecessors.get(neighbor_id, math.inf)
            if (candidate_distance < old_distance - 1e-12 or
                    (abs(candidate_distance - old_distance) <= 1e-12 and
                     node_id < old_predecessor)):
                distances[neighbor_id] = candidate_distance
                predecessors[neighbor_id] = node_id
                predecessor_edges[neighbor_id] = edge
                heapq.heappush(queue, (candidate_distance, neighbor_id))
    return distances, predecessors, predecessor_edges


def _path_details(target_id: int, source_id: int, predecessors,
                  predecessor_edges):
    node_ids = [target_id]
    edges = []
    cursor = target_id
    while cursor != source_id:
        edges.append(predecessor_edges[cursor])
        cursor = predecessors[cursor]
        node_ids.append(cursor)
    node_ids.reverse()
    edges.reverse()
    distance = sum(edge.distance for edge in edges)
    integrated = sum(edge.mean_risk * edge.distance for edge in edges)
    mean_risk = integrated / distance if distance > 1e-12 else 0.0
    max_risk = max((edge.max_risk for edge in edges), default=0.0)
    return tuple(node_ids), distance, mean_risk, max_risk, integrated


def _candidate_comparator(epsilon: float):
    def compare(left: CandidateRanking, right: CandidateRanking) -> int:
        if abs(left.score - right.score) > epsilon:
            return -1 if left.score > right.score else 1
        if abs(left.frontier_utility - right.frontier_utility) > epsilon:
            return -1 if left.frontier_utility > right.frontier_utility else 1
        if abs(left.path_distance - right.path_distance) > epsilon:
            return -1 if left.path_distance < right.path_distance else 1
        if left.node_id != right.node_id:
            return -1 if left.node_id < right.node_id else 1
        return 0
    return compare


def _strategy_best(candidates: Sequence[CandidateRanking], score_fn,
                   epsilon: float) -> Optional[int]:
    rescored = [replace(candidate, score=score_fn(candidate)) for candidate in candidates]
    if not rescored:
        return None
    return sorted(rescored, key=cmp_to_key(_candidate_comparator(epsilon)))[0].node_id


def _previous_invalid_reason(previous_target_id: Optional[int], nodes,
                             distances, config) -> str:
    if previous_target_id is None:
        return ''
    node = nodes.get(previous_target_id)
    if node is None:
        return 'previous target disappeared'
    if node.visited:
        return 'previous target became visited'
    if node.frontier_utility <= config.min_frontier_utility:
        return 'previous target lost frontier utility'
    if node.terrain_risk >= config.max_target_terrain_risk:
        return 'previous target exceeded terrain risk limit'
    if previous_target_id not in distances:
        return 'previous target became unsafe or unreachable'
    return ''


def select_greedy_target(nodes: Sequence[SelectorNode], edges: Sequence[SelectorEdge],
                         robot_position: Optional[Tuple[float, float]],
                         config: SelectorConfig = SelectorConfig(),
                         previous_target_id: Optional[int] = None) -> SelectionResult:
    """在 execution-safe 子图上进行一次可解释、确定性的目标选择。"""
    start = time.perf_counter()
    config.validate()
    node_by_id = {node.node_id: node for node in nodes}
    if not node_by_id:
        return _invalid('no graph', start)
    if robot_position is None:
        return _invalid('no robot pose', start)

    robot_x, robot_y = robot_position
    current = min(node_by_id.values(), key=lambda node: (
        math.hypot(node.x - robot_x, node.y - robot_y), node.node_id))
    current_distance = math.hypot(current.x - robot_x, current.y - robot_y)
    if current_distance > config.max_robot_node_distance + config.tie_epsilon:
        return _invalid('no current graph node', start,
                        current.node_id, current_distance)

    adjacency, safe_edge_count = _build_safe_adjacency(node_by_id, edges)
    dijkstra_start = time.perf_counter()
    distances, predecessors, predecessor_edges = _dijkstra(adjacency, current.node_id)
    dijkstra_ms = (time.perf_counter() - dijkstra_start) * 1000.0

    all_zero = all(node.frontier_utility <= config.tie_epsilon
                   for node in node_by_id.values())
    eligible = [node for node in node_by_id.values()
                if (not node.visited and
                    node.frontier_utility > config.min_frontier_utility and
                    node.terrain_risk < config.max_target_terrain_risk)]
    if not eligible:
        reason = 'frontier utility all zero' if all_zero else 'no candidate'
        return _invalid(reason, start, current.node_id, current_distance,
                        safe_edge_count, 0, 0, dijkstra_ms)

    reachable = [node for node in eligible if node.node_id in distances]
    if not reachable:
        return _invalid('all candidates unreachable', start, current.node_id,
                        current_distance, safe_edge_count, len(eligible), 0,
                        dijkstra_ms)

    score_start = time.perf_counter()
    path_rows = []
    for node in reachable:
        path = _path_details(node.node_id, current.node_id, predecessors,
                             predecessor_edges)
        path_rows.append((node, path))
    max_distance = max((path[1] for _, path in path_rows), default=0.0)
    candidates: List[CandidateRanking] = []
    for node, (path_ids, distance, mean_risk, max_risk, integrated) in path_rows:
        normalized_distance = distance / max_distance if max_distance > 1e-12 else 0.0
        score = (config.w_info * node.frontier_utility -
                 config.w_dist * normalized_distance -
                 config.w_risk * mean_risk)
        candidates.append(CandidateRanking(
            rank=0, node_id=node.node_id, x=node.x, y=node.y,
            frontier_utility=node.frontier_utility,
            terrain_risk=node.terrain_risk, path_distance=distance,
            normalized_distance=normalized_distance,
            path_mean_risk=mean_risk, path_max_risk=max_risk,
            path_integrated_risk=integrated, score=score,
            path_node_ids=path_ids))
    candidates.sort(key=cmp_to_key(_candidate_comparator(config.tie_epsilon)))
    candidates = [replace(candidate, rank=index + 1)
                  for index, candidate in enumerate(candidates)]

    frontier_only_id = _strategy_best(
        candidates, lambda candidate: candidate.frontier_utility,
        config.tie_epsilon)
    distance_aware_id = _strategy_best(
        candidates,
        lambda candidate: candidate.frontier_utility -
        config.w_dist * candidate.normalized_distance,
        config.tie_epsilon)
    best = candidates[0]
    selected = best
    kept_by_hysteresis = False
    invalid_previous = _previous_invalid_reason(
        previous_target_id, node_by_id, distances, config)
    by_candidate_id = {candidate.node_id: candidate for candidate in candidates}
    previous = by_candidate_id.get(previous_target_id)
    if previous is not None and best.node_id != previous.node_id:
        if best.score < previous.score + config.target_switch_margin:
            selected = previous
            kept_by_hysteresis = True

    target_switched = (previous_target_id is not None and
                       selected.node_id != previous_target_id)
    if kept_by_hysteresis:
        reason = 'kept previous target by hysteresis'
    elif invalid_previous:
        reason = 'reselected: ' + invalid_previous
    elif target_switched:
        reason = 'switched: new target exceeded margin'
    elif previous_target_id == selected.node_id:
        reason = 'kept current best target'
    else:
        reason = 'selected highest terrain-aware score'
    score_ms = (time.perf_counter() - score_start) * 1000.0
    return SelectionResult(
        valid=True, reason=reason, current_node_id=current.node_id,
        current_node_distance=current_distance,
        selected_target_id=selected.node_id, selected=selected,
        candidates=tuple(candidates), frontier_only_target_id=frontier_only_id,
        distance_aware_target_id=distance_aware_id,
        terrain_aware_best_id=best.node_id,
        kept_by_hysteresis=kept_by_hysteresis,
        target_switched=target_switched,
        eligible_candidate_count=len(eligible),
        reachable_candidate_count=len(reachable),
        safe_edge_count=safe_edge_count,
        dijkstra_runtime_ms=dijkstra_ms, score_runtime_ms=score_ms,
        total_runtime_ms=(time.perf_counter() - start) * 1000.0)
