"""与 ROS 解耦的 terrain query 和 graph 构建核心，便于确定性单元测试。"""

from dataclasses import dataclass
import math
from typing import Iterable, List, Sequence, Tuple


UNKNOWN_RISK = 0.5


@dataclass(frozen=True)
class QueryResult:
    known: bool
    blocked: bool
    raw_cost: int
    normalized_risk: float


@dataclass(frozen=True)
class NodeData:
    node_id: int
    x: float
    y: float
    terrain_risk: float
    terrain_known: bool
    neighborhood_mean_risk: float
    neighborhood_max_risk: float
    unknown_ratio: float
    frontier_utility: float = 0.0
    visited: bool = False


@dataclass(frozen=True)
class EdgeData:
    from_id: int
    to_id: int
    distance: float
    mean_risk: float
    max_risk: float
    unknown_ratio: float
    blocked: bool


@dataclass(frozen=True)
class GraphData:
    nodes: Tuple[NodeData, ...]
    edges: Tuple[EdgeData, ...]
    blocked_edge_count: int


class TerrainGrid:
    """一帧 OccupancyGrid 的不可变快照；忽略 LRAE 非法的零四元数并按零 yaw 处理。"""

    def __init__(self, origin_x: float, origin_y: float, resolution: float,
                 width: int, height: int, data: Sequence[int]):
        if resolution <= 0.0 or width <= 0 or height <= 0:
            raise ValueError('invalid grid geometry')
        if len(data) != width * height:
            raise ValueError('grid data size does not match width*height')
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)
        self.resolution = float(resolution)
        self.width = int(width)
        self.height = int(height)
        self.data = tuple(int(value) for value in data)

    def query(self, x: float, y: float) -> QueryResult:
        col = math.floor((x - self.origin_x) / self.resolution)
        row = math.floor((y - self.origin_y) / self.resolution)
        if col < 0 or row < 0 or col >= self.width or row >= self.height:
            return QueryResult(False, False, -1, UNKNOWN_RISK)
        raw = self.data[col + self.width * row]
        if raw < 0:
            return QueryResult(False, False, -1, UNKNOWN_RISK)
        if raw >= 99:
            return QueryResult(True, True, raw, 1.0)
        return QueryResult(True, False, raw, raw / 98.0)

    def neighborhood(self, x: float, y: float, radius: float) -> Tuple[float, float, float]:
        cell_radius = int(math.ceil(radius / self.resolution))
        center_col = math.floor((x - self.origin_x) / self.resolution)
        center_row = math.floor((y - self.origin_y) / self.resolution)
        risks: List[float] = []
        total = 0
        unknown = 0
        for row in range(center_row - cell_radius, center_row + cell_radius + 1):
            for col in range(center_col - cell_radius, center_col + cell_radius + 1):
                cell_x = self.origin_x + (col + 0.5) * self.resolution
                cell_y = self.origin_y + (row + 0.5) * self.resolution
                if math.hypot(cell_x - x, cell_y - y) > radius + 1e-9:
                    continue
                total += 1
                result = self.query(cell_x, cell_y)
                if result.known:
                    risks.append(result.normalized_risk)
                else:
                    unknown += 1
        mean_risk = sum(risks) / len(risks) if risks else UNKNOWN_RISK
        max_risk = max(risks) if risks else UNKNOWN_RISK
        unknown_ratio = unknown / total if total else 1.0
        return mean_risk, max_risk, unknown_ratio

    def line_statistics(self, x0: float, y0: float, x1: float, y1: float,
                        sample_step: float) -> Tuple[float, float, float, bool]:
        distance = math.hypot(x1 - x0, y1 - y0)
        segments = max(1, int(math.ceil(distance / sample_step)))
        risks: List[float] = []
        unknown = 0
        blocked = False
        for sample in range(segments + 1):
            ratio = sample / segments
            result = self.query(x0 + ratio * (x1 - x0), y0 + ratio * (y1 - y0))
            if not result.known:
                unknown += 1
            else:
                risks.append(result.normalized_risk)
                blocked = blocked or result.blocked
        count = segments + 1
        return (
            sum(risks) / len(risks) if risks else UNKNOWN_RISK,
            max(risks) if risks else UNKNOWN_RISK,
            unknown / count,
            blocked,
        )


def _lattice_values(lower: float, upper: float, spacing: float) -> Iterable[float]:
    start_index = int(math.ceil(lower / spacing))
    # Python 3.8（ROS Noetic）没有 math.nextafter；微小 epsilon 用于排除右开边界。
    end_index = int(math.floor((upper - spacing * 1e-9) / spacing))
    for index in range(start_index, end_index + 1):
        yield index * spacing


def _stable_node_id(x: float, y: float, spacing: float) -> int:
    """用带符号格点索引的 Cantor pairing 生成跨重建稳定的非负 int32 ID。"""
    ix = int(round(x / spacing))
    iy = int(round(y / spacing))
    ux = 2 * ix if ix >= 0 else -2 * ix - 1
    uy = 2 * iy if iy >= 0 else -2 * iy - 1
    paired = (ux + uy) * (ux + uy + 1) // 2 + uy
    if paired > 2_147_483_647:
        raise ValueError('map lattice is too large for int32 node id')
    return paired


def build_graph(grid: TerrainGrid, node_resolution: float = 2.0,
                edge_radius: float = 4.5, neighborhood_radius: float = 0.9,
                sample_step: float = 0.15) -> GraphData:
    """在固定 map-frame lattice 上重建图，避免 origin 微漂导致节点坐标跟着漂移。"""
    max_x = grid.origin_x + grid.width * grid.resolution
    max_y = grid.origin_y + grid.height * grid.resolution
    nodes: List[NodeData] = []
    for y in _lattice_values(grid.origin_y, max_y, node_resolution):
        for x in _lattice_values(grid.origin_x, max_x, node_resolution):
            query = grid.query(x, y)
            if not query.known or query.blocked:
                continue
            mean_risk, max_risk, unknown_ratio = grid.neighborhood(x, y, neighborhood_radius)
            nodes.append(NodeData(
                node_id=_stable_node_id(x, y, node_resolution), x=x, y=y,
                terrain_risk=query.normalized_risk, terrain_known=True,
                neighborhood_mean_risk=mean_risk,
                neighborhood_max_risk=max_risk,
                unknown_ratio=unknown_ratio,
            ))

    edges: List[EdgeData] = []
    blocked_count = 0
    for left_index, left in enumerate(nodes):
        for right in nodes[left_index + 1:]:
            distance = math.hypot(right.x - left.x, right.y - left.y)
            if distance > edge_radius + 1e-9:
                continue
            mean_risk, max_risk, unknown_ratio, blocked = grid.line_statistics(
                left.x, left.y, right.x, right.y, sample_step)
            if blocked:
                blocked_count += 1
                continue
            edges.append(EdgeData(
                from_id=left.node_id, to_id=right.node_id, distance=distance,
                mean_risk=mean_risk, max_risk=max_risk,
                unknown_ratio=unknown_ratio, blocked=False,
            ))
    return GraphData(tuple(nodes), tuple(edges), blocked_count)
