"""PPO-v3 在线局部地图：只裁剪传感器已观测的 /plane_OccMap。"""

from dataclasses import replace
import math

import torch

from terrain_graph.core import TerrainGrid


MAP_PATCH_SIZE = 32
MAP_CELL_METERS = 0.5
MAP_CHANNELS = ('observed', 'traversable', 'risk')


def crop_terrain_patch(grid: TerrainGrid, robot_xy, size=MAP_PATCH_SIZE,
                       cell_m=MAP_CELL_METERS):
    """世界坐标北向固定裁剪；未知/图外格一律为零且 observed=0。"""
    if size <= 0 or cell_m <= 0 or len(robot_xy) != 2:
        raise ValueError('invalid map crop geometry')
    if not all(math.isfinite(float(value)) for value in robot_xy):
        raise ValueError('nonfinite robot position')
    channels = [[[0.0 for _ in range(size)] for _ in range(size)]
                for _ in MAP_CHANNELS]
    offset = (size - 1) / 2.0
    for row in range(size):
        y = float(robot_xy[1]) + (row - offset) * cell_m
        for col in range(size):
            x = float(robot_xy[0]) + (col - offset) * cell_m
            cell = grid.query(x, y)
            if not cell.known:
                continue
            channels[0][row][col] = 1.0
            channels[1][row][col] = 0.0 if cell.blocked else 1.0
            channels[2][row][col] = float(cell.normalized_risk)
    return tuple(tuple(tuple(row) for row in channel) for channel in channels)


def with_map_patch(observation, grid: TerrainGrid, robot_xy):
    return replace(observation, map_patch=crop_terrain_patch(grid, robot_xy))


def map_patch_tensor(observation, device, size=MAP_PATCH_SIZE):
    if observation.map_patch is None:
        raise ValueError('PPO-v3 requires a contemporaneous observed map patch')
    patch = torch.as_tensor(observation.map_patch, dtype=torch.float32,
                            device=device)
    if tuple(patch.shape) != (3, size, size):
        raise ValueError('invalid PPO-v3 map patch shape')
    if not torch.isfinite(patch).all() or bool(((patch < 0) | (patch > 1)).any()):
        raise ValueError('invalid PPO-v3 map patch values')
    observed = patch[0]
    if bool(((observed != 0) & (observed != 1)).any()):
        raise ValueError('observed mask must be binary')
    if bool((patch[1:, observed == 0] != 0).any()):
        raise ValueError('unknown cells must not contain terrain truth')
    return patch
