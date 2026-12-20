"""与 ROS 解耦的 Frontier、信息效用、visited 与边安全判定。"""

from dataclasses import dataclass
import math
from typing import Dict, Iterable, List, Sequence, Set, Tuple

from terrain_graph.core import TerrainGrid


NEIGHBOR_OFFSETS = tuple(
    (delta_col, delta_row)
    for delta_row in (-1, 0, 1)
    for delta_col in (-1, 0, 1)
    if delta_col != 0 or delta_row != 0
)


@dataclass(frozen=True)
class FrontierCell:
    col: int
    row: int
    x: float
    y: float
    raw_cost: int
    terrain_risk: float
    unknown_neighbors: int
    valid_neighbors: int


@dataclass(frozen=True)
class FrontierCluster:
    cluster_id: int
    centroid_x: float
    centroid_y: float
    number_of_cells: int
    physical_size: float
    mean_terrain_risk: float
    max_terrain_risk: float
    unknown_neighborhood_ratio: float
    cells: Tuple[FrontierCell, ...]


@dataclass(frozen=True)
class FrontierUtility:
    raw_count: int
    normalized: float


def _cell_center(grid: TerrainGrid, col: int, row: int) -> Tuple[float, float]:
    return (
        grid.origin_x + (col + 0.5) * grid.resolution,
        grid.origin_y + (row + 0.5) * grid.resolution,
    )


def detect_frontiers(grid: TerrainGrid) -> Tuple[FrontierCell, ...]:
    """返回已知可通行且 8 邻域内至少含一个显式 -1 的格子。"""
    frontiers: List[FrontierCell] = []
    for row in range(grid.height):
        for col in range(grid.width):
            raw = grid.data[col + grid.width * row]
            if raw < 0 or raw >= 99:
                continue
            unknown = 0
            valid = 0
            for delta_col, delta_row in NEIGHBOR_OFFSETS:
                neighbor_col = col + delta_col
                neighbor_row = row + delta_row
                if (neighbor_col < 0 or neighbor_row < 0 or
                        neighbor_col >= grid.width or neighbor_row >= grid.height):
                    continue
                valid += 1
                if grid.data[neighbor_col + grid.width * neighbor_row] < 0:
                    unknown += 1
            if unknown == 0:
                continue
            x, y = _cell_center(grid, col, row)
            frontiers.append(FrontierCell(
                col=col, row=row, x=x, y=y, raw_cost=raw,
                terrain_risk=raw / 98.0,
                unknown_neighbors=unknown, valid_neighbors=valid,
            ))
    return tuple(frontiers)


def cluster_frontiers(frontiers: Sequence[FrontierCell],
                      resolution: float) -> Tuple[FrontierCluster, ...]:
    """按 frontier 栅格索引做确定性的 8-connected connected component。"""
    cell_by_index = {(cell.col, cell.row): cell for cell in frontiers}
    pending = dict(cell_by_index)
    components: List[Tuple[FrontierCell, ...]] = []
    while pending:
        seed_key = min(pending, key=lambda key: (key[1], key[0]))
        queue = [seed_key]
        component: List[FrontierCell] = []
        del pending[seed_key]
        while queue:
            col, row = queue.pop()
            cell = cell_by_index[(col, row)]
            component.append(cell)
            for delta_col, delta_row in NEIGHBOR_OFFSETS:
                neighbor = (col + delta_col, row + delta_row)
                if neighbor in pending:
                    del pending[neighbor]
                    queue.append(neighbor)
        components.append(tuple(sorted(component, key=lambda cell: (cell.row, cell.col))))

    clusters: List[FrontierCluster] = []
    for cluster_id, cells in enumerate(components):
        count = len(cells)
        total_neighbors = sum(cell.valid_neighbors for cell in cells)
        clusters.append(FrontierCluster(
            cluster_id=cluster_id,
            centroid_x=sum(cell.x for cell in cells) / count,
            centroid_y=sum(cell.y for cell in cells) / count,
            number_of_cells=count,
            physical_size=count * resolution * resolution,
            mean_terrain_risk=sum(cell.terrain_risk for cell in cells) / count,
            max_terrain_risk=max(cell.terrain_risk for cell in cells),
            unknown_neighborhood_ratio=(
                sum(cell.unknown_neighbors for cell in cells) / total_neighbors
                if total_neighbors else 0.0),
            cells=cells,
        ))
    return tuple(clusters)


def associate_frontier_utilities(nodes: Iterable[object],
                                 frontiers: Sequence[FrontierCell],
                                 radius: float) -> Dict[int, FrontierUtility]:
    """raw utility 为节点半径内的 frontier cell 数，再按当帧最大值归一化。"""
    if radius < 0.0:
        raise ValueError('frontier radius must be non-negative')
    raw: Dict[int, int] = {}
    for node in nodes:
        node_id = getattr(node, 'node_id', getattr(node, 'id', None))
        if node_id is None:
            raise ValueError('node must provide node_id or id')
        x = getattr(node, 'x', None)
        y = getattr(node, 'y', None)
        if x is None or y is None:
            x = node.position.x
            y = node.position.y
        raw[node_id] = sum(
            1 for cell in frontiers
            if math.hypot(cell.x - x, cell.y - y) <= radius + 1e-9)
    maximum = max(raw.values(), default=0)
    return {
        node_id: FrontierUtility(count, count / maximum if maximum else 0.0)
        for node_id, count in raw.items()
    }


class VisitedTracker:
    """用稳定节点 ID 保存跨图重建的“机器人到过附近”状态。"""

    def __init__(self):
        self._visited: Set[int] = set()

    @property
    def visited_ids(self) -> frozenset:
        return frozenset(self._visited)

    def update(self, nodes: Sequence[object], robot_x: float, robot_y: float,
               visited_radius: float) -> int:
        if visited_radius < 0.0:
            raise ValueError('visited radius must be non-negative')
        if not nodes:
            return 0
        nearest = min(nodes, key=lambda node: math.hypot(
            node.position.x - robot_x, node.position.y - robot_y))
        distance = math.hypot(nearest.position.x - robot_x, nearest.position.y - robot_y)
        if distance <= visited_radius + 1e-9:
            self._visited.add(nearest.id)
        return len(self._visited)

    def contains(self, node_id: int) -> bool:
        return node_id in self._visited


def is_execution_safe(blocked: bool, unknown_ratio: float,
                      max_execution_unknown_ratio: float) -> bool:
    if not 0.0 <= max_execution_unknown_ratio <= 1.0:
        raise ValueError('max execution unknown ratio must be in [0, 1]')
    return not blocked and unknown_ratio <= max_execution_unknown_ratio + 1e-9
