"""与 ROS 解耦的 Frontier、信息效用、visited 与边安全判定。"""

from dataclasses import dataclass
import math
from typing import Dict, Iterable, List, Optional, Sequence, Set, Tuple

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


class SparseTerrainMemory:
    """把滚动 ``TerrainGrid`` 合并为固定世界坐标下的稀疏全局记忆。

    这里只保存已经观测到的格子；没有进入记忆的格子保持 unknown。固定以
    世界原点为栅格锚点，避免局部地图 origin 移动后同一区域重复计数。
    """

    def __init__(self):
        self._resolution: Optional[float] = None
        self._known: Dict[Tuple[int, int], int] = {}

    @property
    def resolution(self) -> Optional[float]:
        return self._resolution

    @property
    def known_cell_count(self) -> int:
        return len(self._known)

    @property
    def known_area_m2(self) -> float:
        if self._resolution is None:
            return 0.0
        return len(self._known) * self._resolution ** 2

    def update(self, grid: TerrainGrid) -> int:
        if self._resolution is None:
            self._resolution = grid.resolution
        elif not math.isclose(
                self._resolution, grid.resolution, rel_tol=0.0, abs_tol=1e-9):
            raise ValueError('terrain memory resolution changed')
        resolution = self._resolution
        for row in range(grid.height):
            y = grid.origin_y + (row + 0.5) * resolution
            global_row = math.floor(y / resolution)
            offset = row * grid.width
            for col in range(grid.width):
                raw = grid.data[offset + col]
                if raw < 0:
                    continue
                x = grid.origin_x + (col + 0.5) * resolution
                global_col = math.floor(x / resolution)
                self._known[(global_col, global_row)] = raw
        return len(self._known)

    def to_grid(self, padding_cells: int = 1) -> Optional[TerrainGrid]:
        if padding_cells < 0:
            raise ValueError('padding_cells must be non-negative')
        if self._resolution is None or not self._known:
            return None
        columns = [key[0] for key in self._known]
        rows = [key[1] for key in self._known]
        min_col = min(columns) - padding_cells
        max_col = max(columns) + padding_cells
        min_row = min(rows) - padding_cells
        max_row = max(rows) + padding_cells
        width = max_col - min_col + 1
        height = max_row - min_row + 1
        data = [-1] * (width * height)
        for (col, row), raw in self._known.items():
            data[(col - min_col) + width * (row - min_row)] = raw
        return TerrainGrid(
            min_col * self._resolution, min_row * self._resolution,
            self._resolution, width, height, data)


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
    """同时保存稳定节点 ID 与机器人实际轨迹的持久空间记忆。"""

    def __init__(self):
        self._visited: Set[int] = set()
        self._positions: List[Tuple[float, float]] = []

    @property
    def visited_ids(self) -> frozenset:
        return frozenset(self._visited)

    @property
    def position_count(self) -> int:
        return len(self._positions)

    def record_position(self, robot_x: float, robot_y: float,
                        minimum_spacing: float = 0.5) -> bool:
        if minimum_spacing < 0.0:
            raise ValueError('minimum_spacing must be non-negative')
        position = (float(robot_x), float(robot_y))
        if (self._positions and minimum_spacing > 0.0 and
                math.hypot(position[0] - self._positions[-1][0],
                           position[1] - self._positions[-1][1]) <
                minimum_spacing - 1e-9):
            return False
        self._positions.append(position)
        return True

    def contains_position(self, x: float, y: float, radius: float) -> bool:
        if radius < 0.0:
            raise ValueError('radius must be non-negative')
        return any(math.hypot(x - px, y - py) <= radius + 1e-9
                   for px, py in self._positions)

    def mark_trajectory_neighborhood(self, nodes: Sequence[object],
                                     radius: float) -> int:
        """把轨迹邻域内的当前图节点并入永久 visited ID 集合。"""
        if radius < 0.0:
            raise ValueError('radius must be non-negative')
        if radius == 0.0 or not self._positions:
            return len(self._visited)
        for node in nodes:
            x = getattr(node, 'x', None)
            y = getattr(node, 'y', None)
            if x is None or y is None:
                x = node.position.x
                y = node.position.y
            if self.contains_position(x, y, radius):
                node_id = getattr(node, 'node_id', None)
                if node_id is None:
                    node_id = node.id
                self._visited.add(node_id)
        return len(self._visited)

    def update(self, nodes: Sequence[object], robot_x: float, robot_y: float,
               visited_radius: float) -> int:
        if visited_radius < 0.0:
            raise ValueError('visited radius must be non-negative')
        if not nodes:
            return 0
        self.record_position(robot_x, robot_y)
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
    # TerrainEdge.unknown_ratio 经 ROS float32 序列化后，0.4 会成为约
    # 0.400000006；1e-9 无法覆盖该表示误差，会把边界合法值误判为不安全。
    return not blocked and unknown_ratio <= max_execution_unknown_ratio + 1e-6
