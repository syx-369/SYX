"""基于冻结参考掩码的完整探索评估；不参与策略或训练奖励。"""

from collections import deque
from dataclasses import dataclass
import json
import math


def _rotation(quaternion):
    x, y, z, w = (float(value) for value in quaternion)
    norm = math.sqrt(x*x + y*y + z*z + w*w)
    if not math.isfinite(norm) or norm <= 0:
        raise ValueError('invalid orientation quaternion')
    x, y, z, w = x/norm, y/norm, z/norm, w/norm
    return (
        (1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)),
        (2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)),
        (2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)),
    )


@dataclass(frozen=True)
class MapToWorld:
    """由同一机器人在 world/map 两坐标系中的同步位姿求得的平面投影。"""
    r00: float
    r01: float
    r10: float
    r11: float
    tx: float
    ty: float

    @classmethod
    def from_pose_pair(cls, world_position, world_quaternion,
                       map_position, map_quaternion):
        if (len(world_position) != 3 or len(map_position) != 3 or
                not all(math.isfinite(float(v)) for v in
                        tuple(world_position) + tuple(map_position))):
            raise ValueError('invalid paired odometry positions')
        world_r, map_r = _rotation(world_quaternion), _rotation(map_quaternion)
        # R_world_map = R_world_robot * R_map_robot^T
        rotation = tuple(tuple(sum(world_r[i][k] * map_r[j][k]
                                   for k in range(3)) for j in range(3))
                         for i in range(3))
        tx = float(world_position[0]) - sum(
            rotation[0][k] * float(map_position[k]) for k in range(3))
        ty = float(world_position[1]) - sum(
            rotation[1][k] * float(map_position[k]) for k in range(3))
        return cls(rotation[0][0], rotation[0][1],
                   rotation[1][0], rotation[1][1], tx, ty)

    def apply(self, x, y):
        return (self.r00 * x + self.r01 * y + self.tx,
                self.r10 * x + self.r11 * y + self.ty)


@dataclass(frozen=True)
class ReferenceMask:
    scene_id: str
    origin_x: float
    origin_y: float
    resolution: float
    width: int
    height: int
    traversable: tuple
    spawn_cell: tuple

    @classmethod
    def from_json(cls, path):
        with open(path, encoding='utf-8') as stream:
            payload = json.load(stream)
        mask = cls(
            scene_id=str(payload['scene_id']),
            origin_x=float(payload['origin_x']),
            origin_y=float(payload['origin_y']),
            resolution=float(payload['resolution']),
            width=int(payload['width']),
            height=int(payload['height']),
            traversable=tuple(payload['traversable']),
            spawn_cell=tuple(payload['spawn_cell']),
        )
        mask.validate()
        return mask

    @property
    def cell_count(self):
        return sum(self.traversable)

    @property
    def area_m2(self):
        return self.cell_count * self.resolution ** 2

    def validate(self):
        if not self.scene_id or self.width <= 0 or self.height <= 0:
            raise ValueError('scene_id and positive mask dimensions are required')
        if (not all(math.isfinite(value) for value in
                    (self.origin_x, self.origin_y, self.resolution)) or
                self.resolution <= 0):
            raise ValueError('mask geometry must be finite and positive')
        if len(self.traversable) != self.width * self.height:
            raise ValueError('traversable length does not match mask dimensions')
        if any(type(value) is not int or value not in (0, 1)
               for value in self.traversable):
            raise ValueError('traversable must contain only integer 0 or 1')
        if len(self.spawn_cell) != 2 or any(
                type(value) is not int for value in self.spawn_cell):
            raise ValueError('spawn_cell must contain two integer indices')
        sx, sy = self.spawn_cell
        if not 0 <= sx < self.width or not 0 <= sy < self.height:
            raise ValueError('spawn_cell is outside the reference mask')
        start = sy * self.width + sx
        if not self.traversable[start]:
            raise ValueError('spawn_cell is not traversable')
        reached = {start}
        queue = deque([start])
        while queue:
            index = queue.popleft()
            x, y = index % self.width, index // self.width
            for nx, ny in ((x - 1, y), (x + 1, y),
                           (x, y - 1), (x, y + 1)):
                if 0 <= nx < self.width and 0 <= ny < self.height:
                    neighbor = ny * self.width + nx
                    if self.traversable[neighbor] and neighbor not in reached:
                        reached.add(neighbor)
                        queue.append(neighbor)
        if len(reached) != self.cell_count:
            raise ValueError('reference mask has cells disconnected from spawn')


class FullExplorationCoverage:
    """累计已知参考格；窗口外格子保持已知，非参考格不计入覆盖。"""

    def __init__(self, reference, threshold=0.95):
        reference.validate()
        if not 0.0 < threshold <= 1.0:
            raise ValueError('threshold must be in (0, 1]')
        self.reference = reference
        self.threshold = float(threshold)
        self.known = set()
        self.first_complete_time_s = None
        self._last_time_s = None

    @property
    def coverage(self):
        return len(self.known) / self.reference.cell_count

    @property
    def complete(self):
        return self.coverage >= self.threshold

    def update(self, origin_x, origin_y, resolution, width, height, data,
               time_s, map_to_world=None):
        if (width <= 0 or height <= 0 or len(data) != width * height or
                not math.isfinite(time_s) or
                (self._last_time_s is not None and time_s < self._last_time_s)):
            raise ValueError('invalid occupancy snapshot or timestamp')
        ref = self.reference
        if (not math.isclose(resolution, ref.resolution,
                              rel_tol=0.0, abs_tol=1e-6) or
                not all(math.isfinite(value) for value in
                        (origin_x, origin_y, resolution))):
            raise ValueError('snapshot resolution/geometry differs from mask')
        if map_to_world is None:
            col_offset = (origin_x - ref.origin_x) / ref.resolution
            row_offset = (origin_y - ref.origin_y) / ref.resolution
            if (abs(col_offset - round(col_offset)) > 1e-5 or
                    abs(row_offset - round(row_offset)) > 1e-5):
                raise ValueError('snapshot grid is not aligned to reference mask')
            col_offset, row_offset = round(col_offset), round(row_offset)
        elif not isinstance(map_to_world, MapToWorld):
            raise ValueError('map_to_world must be a paired-odometry transform')
        for row in range(height):
            for col in range(width):
                if data[row * width + col] < 0:
                    continue
                if map_to_world is None:
                    ref_col, ref_row = col + col_offset, row + row_offset
                else:
                    map_x = origin_x + (col + 0.5) * resolution
                    map_y = origin_y + (row + 0.5) * resolution
                    world_x, world_y = map_to_world.apply(map_x, map_y)
                    ref_col = math.floor((world_x - ref.origin_x) / ref.resolution)
                    ref_row = math.floor((world_y - ref.origin_y) / ref.resolution)
                if not 0 <= ref_col < ref.width or not 0 <= ref_row < ref.height:
                    continue
                index = ref_row * ref.width + ref_col
                if ref.traversable[index]:
                    self.known.add(index)
        self._last_time_s = time_s
        if self.complete and self.first_complete_time_s is None:
            self.first_complete_time_s = time_s
        return self.coverage
