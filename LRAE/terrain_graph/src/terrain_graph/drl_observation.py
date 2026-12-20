"""Terrain-aware Informative Graph 到 DRL observation 的确定性适配器。

本模块不依赖 ROS 和 PyTorch，便于单元测试 action mask、节点索引和归一化。
网络中的数组索引只在一帧 observation 内有效；跨帧动作始终使用稳定 node ID。
"""

from dataclasses import dataclass
import heapq
import math
from typing import Dict, FrozenSet, Iterable, Optional, Sequence, Tuple


@dataclass(frozen=True)
class PolicyNode:
    node_id: int
    x: float
    y: float
    frontier_utility: float
    terrain_risk: float
    visited: bool


@dataclass(frozen=True)
class PolicyEdge:
    from_id: int
    to_id: int
    distance: float
    mean_risk: float
    max_risk: float
    execution_safe: bool
    unknown_ratio: float = 0.0


@dataclass(frozen=True)
class ObservationConfig:
    coordinate_scale: float = 20.0
    max_robot_node_distance: float = 3.0
    min_frontier_utility: float = 0.1
    max_target_terrain_risk: float = 0.8
    max_nodes: int = 256
    use_terrain_feature: bool = True
    # v1 默认值保持 distance_dijkstra；PPO-v2 在独立配置中启用 terrain_astar。
    path_planner: str = 'distance_dijkstra'
    terrain_mean_weight: float = 2.0
    terrain_max_weight: float = 1.0
    unknown_weight: float = 0.5
    risk_constraint_max_edge_risk: float = 0.65
    risk_constraint_max_unknown_ratio: float = 0.5

    def validate(self) -> None:
        if self.coordinate_scale <= 0.0:
            raise ValueError('coordinate_scale must be > 0')
        if self.max_robot_node_distance < 0.0:
            raise ValueError('max_robot_node_distance must be non-negative')
        if not 0.0 <= self.min_frontier_utility <= 1.0:
            raise ValueError('min_frontier_utility must be in [0, 1]')
        if not 0.0 < self.max_target_terrain_risk <= 1.0:
            raise ValueError('max_target_terrain_risk must be in (0, 1]')
        if self.max_nodes < 1:
            raise ValueError('max_nodes must be >= 1')
        if self.path_planner not in (
                'distance_dijkstra', 'terrain_astar', 'risk_constrained'):
            raise ValueError('unsupported path_planner: ' + self.path_planner)
        for name in ('terrain_mean_weight', 'terrain_max_weight',
                     'unknown_weight'):
            if getattr(self, name) < 0.0:
                raise ValueError(name + ' must be non-negative')
        if not 0.0 <= self.risk_constraint_max_edge_risk <= 1.0:
            raise ValueError('risk_constraint_max_edge_risk must be in [0, 1]')
        if not 0.0 <= self.risk_constraint_max_unknown_ratio <= 1.0:
            raise ValueError(
                'risk_constraint_max_unknown_ratio must be in [0, 1]')


@dataclass(frozen=True)
class ActionCandidate:
    node_id: int
    node_index: int
    x: float
    y: float
    frontier_utility: float
    terrain_risk: float
    path_distance: float
    path_mean_risk: float
    path_max_risk: float
    path_integrated_risk: float
    path_node_ids: Tuple[int, ...]


@dataclass(frozen=True)
class GraphObservation:
    node_ids: Tuple[int, ...]
    node_features: Tuple[Tuple[float, ...], ...]
    adjacency: Tuple[Tuple[bool, ...], ...]
    current_index: int
    candidate_indices: Tuple[int, ...]
    candidates: Tuple[ActionCandidate, ...]
    feature_names: Tuple[str, ...]
    # v3 only; None preserves all previous graph-only observations.
    map_patch: Optional[Tuple[Tuple[Tuple[float, ...], ...], ...]] = None

    def candidate_for_node(self, node_id: int) -> ActionCandidate:
        for candidate in self.candidates:
            if candidate.node_id == node_id:
                return candidate
        raise KeyError('node {} is not a legal action'.format(node_id))

    @property
    def action_mask(self) -> Tuple[bool, ...]:
        legal = set(self.candidate_indices)
        return tuple(index in legal for index in range(len(self.node_ids)))


def nodes_from_message(message_nodes: Iterable[object]) -> Tuple[PolicyNode, ...]:
    return tuple(PolicyNode(
        node_id=int(node.id), x=float(node.position.x), y=float(node.position.y),
        frontier_utility=float(node.normalized_frontier_utility),
        terrain_risk=float(node.terrain_risk), visited=bool(node.visited),
    ) for node in message_nodes)


def edges_from_message(message_edges: Iterable[object]) -> Tuple[PolicyEdge, ...]:
    return tuple(PolicyEdge(
        from_id=int(edge.from_id), to_id=int(edge.to_id),
        distance=float(edge.distance), mean_risk=float(edge.mean_risk),
        max_risk=float(edge.max_risk),
        execution_safe=bool(edge.execution_safe),
        unknown_ratio=float(edge.unknown_ratio),
    ) for edge in message_edges)


def _safe_adjacency(nodes: Dict[int, PolicyNode], edges: Sequence[PolicyEdge]):
    adjacency = {node_id: [] for node_id in nodes}
    edge_by_pair = {}
    for edge in edges:
        if (not edge.execution_safe or edge.distance <= 0.0 or
                edge.from_id not in nodes or edge.to_id not in nodes):
            continue
        adjacency[edge.from_id].append((edge.to_id, edge))
        adjacency[edge.to_id].append((edge.from_id, edge))
        edge_by_pair[(min(edge.from_id, edge.to_id),
                      max(edge.from_id, edge.to_id))] = edge
    for neighbors in adjacency.values():
        neighbors.sort(key=lambda item: item[0])
    return adjacency, edge_by_pair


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
            candidate = distance + edge.distance
            old = distances.get(neighbor_id, math.inf)
            old_predecessor = predecessors.get(neighbor_id, math.inf)
            if (candidate < old - 1e-12 or
                    (abs(candidate - old) <= 1e-12 and
                     node_id < old_predecessor)):
                distances[neighbor_id] = candidate
                predecessors[neighbor_id] = node_id
                predecessor_edges[neighbor_id] = edge
                heapq.heappush(queue, (candidate, neighbor_id))
    return distances, predecessors, predecessor_edges


def _edge_search_cost(edge: PolicyEdge, config: ObservationConfig) -> float:
    """A* 的非负广义边代价；距离下界保证欧氏启发式可采纳。"""
    return edge.distance * (
        1.0 + config.terrain_mean_weight * edge.mean_risk
        + config.terrain_max_weight * edge.max_risk
        + config.unknown_weight * edge.unknown_ratio)


def _astar(adjacency, nodes: Dict[int, PolicyNode], source_id: int,
           target_id: int, config: ObservationConfig,
           constrain_risk: bool = False):
    """确定性 terrain-aware A*；返回与 Dijkstra 相同的前驱接口。"""
    costs = {source_id: 0.0}
    predecessors = {}
    predecessor_edges = {}

    def heuristic(node_id):
        node, target = nodes[node_id], nodes[target_id]
        # 广义边代价不小于几何距离，因此该启发式不会高估。
        return math.hypot(node.x - target.x, node.y - target.y)

    queue = [(heuristic(source_id), 0.0, source_id)]
    while queue:
        _, cost, node_id = heapq.heappop(queue)
        if cost > costs[node_id] + 1e-12:
            continue
        if node_id == target_id:
            return cost, predecessors, predecessor_edges
        for neighbor_id, edge in adjacency[node_id]:
            if constrain_risk and (
                    edge.max_risk > config.risk_constraint_max_edge_risk or
                    edge.unknown_ratio >
                    config.risk_constraint_max_unknown_ratio):
                continue
            candidate = cost + _edge_search_cost(edge, config)
            old = costs.get(neighbor_id, math.inf)
            old_predecessor = predecessors.get(neighbor_id, math.inf)
            if (candidate < old - 1e-12 or
                    (abs(candidate - old) <= 1e-12 and
                     node_id < old_predecessor)):
                costs[neighbor_id] = candidate
                predecessors[neighbor_id] = node_id
                predecessor_edges[neighbor_id] = edge
                heapq.heappush(queue, (
                    candidate + heuristic(neighbor_id), candidate,
                    neighbor_id))
    return math.inf, predecessors, predecessor_edges


def _path_details(target_id, source_id, predecessors, predecessor_edges):
    node_ids = [target_id]
    edges = []
    cursor = target_id
    while cursor != source_id:
        edge = predecessor_edges[cursor]
        edges.append(edge)
        cursor = predecessors[cursor]
        node_ids.append(cursor)
    node_ids.reverse()
    edges.reverse()
    distance = sum(edge.distance for edge in edges)
    integrated = sum(edge.mean_risk * edge.distance for edge in edges)
    mean_risk = integrated / distance if distance > 1e-12 else 0.0
    max_risk = max((edge.max_risk for edge in edges), default=0.0)
    return tuple(node_ids), distance, mean_risk, max_risk, integrated


def build_observation(nodes: Sequence[PolicyNode], edges: Sequence[PolicyEdge],
                      robot_position: Optional[Tuple[float, float]],
                      config: ObservationConfig = ObservationConfig(),
                      excluded_node_ids: FrozenSet[int] = frozenset(),
                      excluded_entry_edges: FrozenSet[Tuple[int, int]] = frozenset()
                      ) -> GraphObservation:
    """构造一帧图 observation，并只暴露当前 execution-safe 可达候选。

    ``excluded_entry_edges`` 保存底层 Local Planner 已经明确判为无路径的
    有向首跳。多个远端目标经常共享同一首跳；按首跳屏蔽可避免在同一受困
    位置逐个消耗这些等价候选，同时仍保留从其他方向离开的目标。
    """
    config.validate()
    if not nodes:
        raise ValueError('cannot build observation without graph nodes')
    if robot_position is None:
        raise ValueError('cannot build observation without robot pose')
    by_id = {node.node_id: node for node in nodes}
    if len(by_id) != len(nodes):
        raise ValueError('graph contains duplicate node IDs')
    if len(by_id) > config.max_nodes:
        raise ValueError('graph has {} nodes, exceeding max_nodes={}'.format(
            len(by_id), config.max_nodes))

    ordered = tuple(sorted(by_id.values(), key=lambda node: node.node_id))
    index_by_id = {node.node_id: index for index, node in enumerate(ordered)}
    robot_x, robot_y = robot_position
    current = min(ordered, key=lambda node: (
        math.hypot(node.x - robot_x, node.y - robot_y), node.node_id))
    current_distance = math.hypot(current.x - robot_x, current.y - robot_y)
    if current_distance > config.max_robot_node_distance + 1e-9:
        raise ValueError('no current graph node within configured distance')

    safe_adjacency, edge_by_pair = _safe_adjacency(by_id, edges)
    distances = predecessors = predecessor_edges = None
    if config.path_planner == 'distance_dijkstra':
        distances, predecessors, predecessor_edges = _dijkstra(
            safe_adjacency, current.node_id)

    feature_names = ('relative_x', 'relative_y', 'frontier_utility', 'visited')
    if config.use_terrain_feature:
        feature_names += ('terrain_risk',)
    features = []
    for node in ordered:
        row = [
            max(-1.0, min(1.0, (node.x - robot_x) / config.coordinate_scale)),
            max(-1.0, min(1.0, (node.y - robot_y) / config.coordinate_scale)),
            max(0.0, min(1.0, node.frontier_utility)),
            1.0 if node.visited else 0.0,
        ]
        if config.use_terrain_feature:
            row.append(max(0.0, min(1.0, node.terrain_risk)))
        features.append(tuple(row))

    size = len(ordered)
    adjacency_matrix = [[False] * size for _ in range(size)]
    for index in range(size):
        adjacency_matrix[index][index] = True
    for left_id, right_id in edge_by_pair:
        left = index_by_id[left_id]
        right = index_by_id[right_id]
        adjacency_matrix[left][right] = True
        adjacency_matrix[right][left] = True

    candidates = []
    for node in ordered:
        if (node.node_id == current.node_id or node.node_id in excluded_node_ids or
                node.visited or
                node.frontier_utility <= config.min_frontier_utility or
                node.terrain_risk >= config.max_target_terrain_risk):
            continue
        if config.path_planner == 'distance_dijkstra':
            if node.node_id not in distances:
                continue
            node_predecessors = predecessors
            node_predecessor_edges = predecessor_edges
        else:
            cost, node_predecessors, node_predecessor_edges = _astar(
                safe_adjacency, by_id, current.node_id, node.node_id, config,
                constrain_risk=config.path_planner == 'risk_constrained')
            if not math.isfinite(cost):
                continue
        path = _path_details(node.node_id, current.node_id,
                             node_predecessors, node_predecessor_edges)
        if (len(path[0]) >= 2 and
                (path[0][0], path[0][1]) in excluded_entry_edges):
            continue
        candidates.append(ActionCandidate(
            node_id=node.node_id, node_index=index_by_id[node.node_id],
            x=node.x, y=node.y, frontier_utility=node.frontier_utility,
            terrain_risk=node.terrain_risk, path_node_ids=path[0],
            path_distance=path[1], path_mean_risk=path[2],
            path_max_risk=path[3], path_integrated_risk=path[4],
        ))

    return GraphObservation(
        node_ids=tuple(node.node_id for node in ordered),
        node_features=tuple(features),
        adjacency=tuple(tuple(row) for row in adjacency_matrix),
        current_index=index_by_id[current.node_id],
        candidate_indices=tuple(candidate.node_index for candidate in candidates),
        candidates=tuple(candidates), feature_names=feature_names,
    )
