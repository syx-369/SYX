#!/usr/bin/env python3
"""Scene 3 冷启动被动诊断探针。

该节点只订阅现有 topic 并写文件，不发布控制、地图、图或目标消息。所有
baseline 参数保持不变；地图快照可供运行后离线复算 lattice/edge 敏感性。
"""

import argparse
import csv
import gzip
import json
import math
import os
import pathlib
import struct
import threading
import time
from collections import deque

import numpy as np
import rospy
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import PointCloud2

from terrain_graph.core import TerrainGrid, build_graph
from terrain_graph.frontier import cluster_frontiers, detect_frontiers
from terrain_graph.msg import GreedyTarget, TerrainGraph


RADII = (2.0, 4.0, 6.0, 8.0)
NODE_RESOLUTION = 2.0
EDGE_RADIUS = 4.5
SAMPLE_STEP = 0.15
MAX_EXECUTION_UNKNOWN_RATIO = 0.3
MAX_ROBOT_NODE_DISTANCE = 3.0
MIN_FRONTIER_UTILITY = 0.1
MAX_TARGET_TERRAIN_RISK = 0.8


def quaternion_rpy(q):
    sinr = 2.0 * (q.w * q.x + q.y * q.z)
    cosr = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
    roll = math.atan2(sinr, cosr)
    sinp = 2.0 * (q.w * q.y - q.z * q.x)
    pitch = math.asin(max(-1.0, min(1.0, sinp)))
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return roll, pitch, math.atan2(siny, cosy)


def pose_values(message, prefix):
    if message is None:
        return {
            prefix + suffix: '' for suffix in
            ('x', 'y', 'z', 'roll_deg', 'pitch_deg', 'yaw_deg')}
    pose = message.pose.pose
    roll, pitch, yaw = quaternion_rpy(pose.orientation)
    return {
        prefix + 'x': pose.position.x,
        prefix + 'y': pose.position.y,
        prefix + 'z': pose.position.z,
        prefix + 'roll_deg': math.degrees(roll),
        prefix + 'pitch_deg': math.degrees(pitch),
        prefix + 'yaw_deg': math.degrees(yaw),
    }


def point_cloud_xyz(message):
    """用 NumPy 零拷贝读取 PointCloud2 的 x/y/z float32 字段。"""
    if message is None or not message.data or message.point_step <= 0:
        return np.empty((0, 3), dtype=np.float32)
    fields = {field.name: field for field in message.fields}
    if not all(name in fields for name in ('x', 'y', 'z')):
        return np.empty((0, 3), dtype=np.float32)
    endian = '>' if message.is_bigendian else '<'
    dtype = np.dtype({
        'names': ['x', 'y', 'z'],
        'formats': [endian + 'f4', endian + 'f4', endian + 'f4'],
        'offsets': [fields[name].offset for name in ('x', 'y', 'z')],
        'itemsize': message.point_step,
    })
    count = message.width * message.height
    values = np.frombuffer(message.data, dtype=dtype, count=count)
    points = np.column_stack((values['x'], values['y'], values['z']))
    return points[np.isfinite(points).all(axis=1)]


def cloud_statistics(message, robot):
    points = point_cloud_xyz(message)
    result = {
        'registered_points': int(len(points)),
        'cloud_min_x': '', 'cloud_max_x': '',
        'cloud_min_y': '', 'cloud_max_y': '',
        'cloud_min_z': '', 'cloud_max_z': '',
        'cloud_xy_voxels_0p5': 0,
        'cloud_local6_points': 0,
        'cloud_local6_density_pts_m2': 0.0,
        'cloud_ground_like_points': 0,
        'cloud_ground_like_density_pts_m2': 0.0,
    }
    if not len(points):
        return result
    mins = points.min(axis=0)
    maxs = points.max(axis=0)
    result.update({
        'cloud_min_x': float(mins[0]), 'cloud_max_x': float(maxs[0]),
        'cloud_min_y': float(mins[1]), 'cloud_max_y': float(maxs[1]),
        'cloud_min_z': float(mins[2]), 'cloud_max_z': float(maxs[2]),
        'cloud_xy_voxels_0p5': int(len(np.unique(
            np.floor(points[:, :2] / 0.5).astype(np.int64), axis=0))),
    })
    if robot is None:
        return result
    position = robot.pose.pose.position
    delta = points[:, :2] - np.array([position.x, position.y])
    local_mask = np.square(delta).sum(axis=1) <= 36.0
    local = points[local_mask]
    area = math.pi * 36.0
    # 操作性定义：机器人基座以下 0.10--2.00 m 的局部回波记作 ground-like。
    # 这不是语义地面分类，仅用于跨 run 比较相同传感器几何下的低位回波密度。
    ground = local[(local[:, 2] <= position.z - 0.10) &
                   (local[:, 2] >= position.z - 2.00)]
    result.update({
        'cloud_local6_points': int(len(local)),
        'cloud_local6_density_pts_m2': float(len(local) / area),
        'cloud_ground_like_points': int(len(ground)),
        'cloud_ground_like_density_pts_m2': float(len(ground) / area),
    })
    return result


def grid_from_message(message):
    return TerrainGrid(
        message.info.origin.position.x, message.info.origin.position.y,
        message.info.resolution, message.info.width, message.info.height,
        message.data)


def query_raw(grid, x, y):
    col = math.floor((x - grid.origin_x) / grid.resolution)
    row = math.floor((y - grid.origin_y) / grid.resolution)
    if col < 0 or row < 0 or col >= grid.width or row >= grid.height:
        return None
    return grid.data[col + grid.width * row]


def local_ratio(grid, robot_x, robot_y, radius):
    resolution = grid.resolution
    extent = int(math.ceil(radius / resolution))
    counts = {'known': 0, 'traversable': 0, 'blocked': 0, 'unknown': 0}
    total = 0
    for dy in range(-extent, extent + 1):
        for dx in range(-extent, extent + 1):
            x = robot_x + dx * resolution
            y = robot_y + dy * resolution
            if math.hypot(x - robot_x, y - robot_y) > radius + 1e-9:
                continue
            total += 1
            raw = query_raw(grid, x, y)
            if raw is None or raw < 0:
                counts['unknown'] += 1
            else:
                counts['known'] += 1
                if raw < 99:
                    counts['traversable'] += 1
                else:
                    counts['blocked'] += 1
    return {
        'local{}_{}_ratio'.format(int(radius), name):
        counts[name] / total if total else 0.0
        for name in ('known', 'traversable', 'blocked', 'unknown')
    }


def local_cells(grid, robot_x, robot_y, radius, predicate):
    result = set()
    for row in range(grid.height):
        y = grid.origin_y + (row + 0.5) * grid.resolution
        for col in range(grid.width):
            x = grid.origin_x + (col + 0.5) * grid.resolution
            if math.hypot(x - robot_x, y - robot_y) > radius + 1e-9:
                continue
            raw = grid.data[col + grid.width * row]
            if predicate(raw):
                result.add((col, row))
    return result


def component_sizes(cells, connectivity=8):
    pending = set(cells)
    sizes = []
    offsets = ((1, 0), (-1, 0), (0, 1), (0, -1))
    if connectivity == 8:
        offsets += ((1, 1), (1, -1), (-1, 1), (-1, -1))
    while pending:
        seed = pending.pop()
        queue = [seed]
        count = 0
        while queue:
            col, row = queue.pop()
            count += 1
            for dx, dy in offsets:
                item = (col + dx, row + dy)
                if item in pending:
                    pending.remove(item)
                    queue.append(item)
        sizes.append(count)
    return sorted(sizes, reverse=True)


def seeded_component(cells, grid, robot_x, robot_y, connectivity=8):
    if not cells:
        return 0, '', set()
    seed = min(cells, key=lambda item: math.hypot(
        grid.origin_x + (item[0] + 0.5) * grid.resolution - robot_x,
        grid.origin_y + (item[1] + 0.5) * grid.resolution - robot_y))
    seed_distance = math.hypot(
        grid.origin_x + (seed[0] + 0.5) * grid.resolution - robot_x,
        grid.origin_y + (seed[1] + 0.5) * grid.resolution - robot_y)
    offsets = ((1, 0), (-1, 0), (0, 1), (0, -1))
    if connectivity == 8:
        offsets += ((1, 1), (1, -1), (-1, 1), (-1, -1))
    reached = {seed}
    queue = deque([seed])
    while queue:
        col, row = queue.popleft()
        for dx, dy in offsets:
            item = (col + dx, row + dy)
            if item in cells and item not in reached:
                reached.add(item)
                queue.append(item)
    return len(reached), seed_distance, reached


def local_connectivity(grid, robot_x, robot_y):
    radius = 6.0
    traversable = local_cells(
        grid, robot_x, robot_y, radius, lambda raw: 0 <= raw < 99)
    blocked99 = local_cells(
        grid, robot_x, robot_y, radius, lambda raw: raw == 99)
    blocked100 = local_cells(
        grid, robot_x, robot_y, radius, lambda raw: raw >= 100)
    unknown = local_cells(
        grid, robot_x, robot_y, radius, lambda raw: raw < 0)
    sizes4 = component_sizes(traversable, 4)
    sizes8 = component_sizes(traversable, 8)
    seed8, seed_distance, reached8 = seeded_component(
        traversable, grid, robot_x, robot_y, 8)
    # 纯离线 counterfactual：把 raw=99 当作可通行，用于判断 inflation 是否切断。
    traversable_with_99 = traversable | blocked99
    seed_with_99, _, _ = seeded_component(
        traversable_with_99, grid, robot_x, robot_y, 8)
    boundary = set()
    for col, row in reached8:
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1),
                       (1, 1), (1, -1), (-1, 1), (-1, -1)):
            if (col + dx, row + dy) not in traversable:
                boundary.add((col, row))
                break
    return {
        'local6_traversable_cells': len(traversable),
        'local6_inflated_99_cells': len(blocked99),
        'local6_blocked_ge100_cells': len(blocked100),
        'local6_unknown_in_map_cells': len(unknown),
        'local6_components4': len(sizes4),
        'local6_largest_component4': sizes4[0] if sizes4 else 0,
        'local6_components8': len(sizes8),
        'local6_largest_component8': sizes8[0] if sizes8 else 0,
        'local6_robot_component8': seed8,
        'local6_robot_component_area_m2': seed8 * grid.resolution ** 2,
        'local6_nearest_traversable_distance': seed_distance,
        'local6_robot_component_with_99': seed_with_99,
        'local6_inflation_component_gain': seed_with_99 - seed8,
        'local6_component_boundary_cells': len(boundary),
    }


def lattice_diagnostics(grid):
    max_x = grid.origin_x + grid.width * grid.resolution
    max_y = grid.origin_y + grid.height * grid.resolution
    start_x = int(math.ceil(grid.origin_x / NODE_RESOLUTION))
    end_x = int(math.floor((max_x - NODE_RESOLUTION * 1e-9) /
                           NODE_RESOLUTION))
    start_y = int(math.ceil(grid.origin_y / NODE_RESOLUTION))
    end_y = int(math.floor((max_y - NODE_RESOLUTION * 1e-9) /
                           NODE_RESOLUTION))
    counts = {
        'GENERATED': 0, 'OUT_OF_MAP': 0, 'UNKNOWN': 0,
        'BLOCKED_99': 0, 'BLOCKED_100': 0, 'OTHER': 0,
    }
    rows = []
    for iy in range(start_y, end_y + 1):
        y = iy * NODE_RESOLUTION
        for ix in range(start_x, end_x + 1):
            x = ix * NODE_RESOLUTION
            raw = query_raw(grid, x, y)
            if raw is None:
                reason = 'OUT_OF_MAP'
            elif raw < 0:
                reason = 'UNKNOWN'
            elif raw == 99:
                reason = 'BLOCKED_99'
            elif raw == 100:
                reason = 'BLOCKED_100'
            elif raw > 100:
                reason = 'OTHER'
            elif raw < 99:
                reason = 'GENERATED'
            else:
                reason = 'OTHER'
            counts[reason] += 1
            rows.append({
                'x': x, 'y': y, 'raw': raw,
                'known': raw is not None and raw >= 0,
                'blocked': raw is not None and raw >= 99,
                'risk': (raw / 98.0 if raw is not None and 0 <= raw < 99
                         else (1.0 if raw is not None and raw >= 99 else 0.5)),
                'generated': reason == 'GENERATED', 'reason': reason,
            })
    return counts, rows


def edge_diagnostics(grid, graph):
    counts = {
        'pairs_total': 0, 'TOO_FAR': 0, 'BLOCKED': 0,
        'UNKNOWN_NOT_SAFE': 0, 'BASE_SAFE': 0,
        'NO_VALID_PATH': 0, 'OTHER': 0,
    }
    histogram = [0] * 10
    rows = []
    nodes = list(graph.nodes)
    for left_index, left in enumerate(nodes):
        for right in nodes[left_index + 1:]:
            counts['pairs_total'] += 1
            distance = math.hypot(right.x - left.x, right.y - left.y)
            record = {
                'from_id': left.node_id, 'to_id': right.node_id,
                'x0': left.x, 'y0': left.y, 'x1': right.x, 'y1': right.y,
                'distance': distance, 'within_edge_radius': distance <= EDGE_RADIUS + 1e-9,
                'sample_count': 0, 'known_count': 0, 'unknown_count': 0,
                'raw_99_count': 0, 'raw_ge100_count': 0,
                'max_risk': '', 'unknown_ratio': '', 'reason': '',
            }
            if distance > EDGE_RADIUS + 1e-9:
                record['reason'] = 'TOO_FAR'
                counts['TOO_FAR'] += 1
                rows.append(record)
                continue
            segments = max(1, int(math.ceil(distance / SAMPLE_STEP)))
            risks = []
            unknown = 0
            raw99 = 0
            raw100 = 0
            for sample in range(segments + 1):
                ratio = sample / segments
                raw = query_raw(
                    grid, left.x + ratio * (right.x - left.x),
                    left.y + ratio * (right.y - left.y))
                if raw is None or raw < 0:
                    unknown += 1
                else:
                    risks.append(1.0 if raw >= 99 else raw / 98.0)
                    raw99 += int(raw == 99)
                    raw100 += int(raw >= 100)
            sample_count = segments + 1
            unknown_ratio = unknown / sample_count
            record.update({
                'sample_count': sample_count,
                'known_count': sample_count - unknown,
                'unknown_count': unknown,
                'raw_99_count': raw99,
                'raw_ge100_count': raw100,
                'max_risk': max(risks) if risks else 0.5,
                'unknown_ratio': unknown_ratio,
            })
            if raw99 or raw100:
                record['reason'] = 'BLOCKED'
                counts['BLOCKED'] += 1
            else:
                histogram[min(9, int(unknown_ratio * 10.0))] += 1
                if unknown_ratio > MAX_EXECUTION_UNKNOWN_RATIO + 1e-9:
                    record['reason'] = 'UNKNOWN_NOT_SAFE'
                    counts['UNKNOWN_NOT_SAFE'] += 1
                else:
                    record['reason'] = 'BASE_SAFE'
                    counts['BASE_SAFE'] += 1
            rows.append(record)
    return counts, histogram, rows


def safe_component_and_funnel(graph, robot):
    result = {
        'graph_nodes': 0, 'base_graph_edges': 0,
        'execution_safe_edges': 0, 'execution_unsafe_edges': 0,
        'current_node_id': '', 'current_node_distance': '',
        'safe_current_component_nodes': 0,
        'funnel_total': 0, 'funnel_unvisited': 0,
        'funnel_utility_gt_0p1': 0, 'funnel_risk_lt_0p8': 0,
        'funnel_reachable_safe': 0, 'funnel_final_candidates': 0,
    }
    if graph is None:
        return result
    nodes = {node.id: node for node in graph.nodes}
    safe_edges = [edge for edge in graph.edges if edge.execution_safe]
    result.update({
        'graph_nodes': len(nodes), 'base_graph_edges': len(graph.edges),
        'execution_safe_edges': len(safe_edges),
        'execution_unsafe_edges': len(graph.edges) - len(safe_edges),
        'funnel_total': len(nodes),
        'funnel_unvisited': sum(not node.visited for node in nodes.values()),
    })
    utility = [node for node in nodes.values()
               if not node.visited and
               node.normalized_frontier_utility > MIN_FRONTIER_UTILITY]
    eligible = [node for node in utility
                if node.terrain_risk < MAX_TARGET_TERRAIN_RISK]
    result['funnel_utility_gt_0p1'] = len(utility)
    result['funnel_risk_lt_0p8'] = len(eligible)
    if robot is None or not nodes:
        return result
    position = robot.pose.pose.position
    current = min(nodes.values(), key=lambda node: (
        math.hypot(node.position.x - position.x,
                   node.position.y - position.y), node.id))
    current_distance = math.hypot(
        current.position.x - position.x, current.position.y - position.y)
    result['current_node_id'] = current.id
    result['current_node_distance'] = current_distance
    if current_distance > MAX_ROBOT_NODE_DISTANCE + 1e-9:
        return result
    adjacency = {node_id: [] for node_id in nodes}
    for edge in safe_edges:
        if edge.from_id in nodes and edge.to_id in nodes:
            adjacency[edge.from_id].append(edge.to_id)
            adjacency[edge.to_id].append(edge.from_id)
    reached = {current.id}
    queue = [current.id]
    while queue:
        node_id = queue.pop()
        for neighbor in adjacency[node_id]:
            if neighbor not in reached:
                reached.add(neighbor)
                queue.append(neighbor)
    reachable = sum(node.id in reached for node in eligible)
    result['safe_current_component_nodes'] = len(reached)
    result['funnel_reachable_safe'] = reachable
    result['funnel_final_candidates'] = reachable
    return result


class Probe:
    def __init__(self, output_dir):
        self.output_dir = pathlib.Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self._lock = threading.Lock()
        self._map = None
        self._laser_odom = None
        self._ground_truth = None
        self._cloud = None
        self._graph = None
        self._target = None
        self._sample_index = 0
        self._csv_path = self.output_dir / 'scene3_coldstart_timeseries.csv'
        self._map_stream = gzip.open(
            self.output_dir / 'map_snapshots.jsonl.gz', 'wt')
        self._detail_stream = gzip.open(
            self.output_dir / 'graph_diagnostics.jsonl.gz', 'wt')
        self._csv_stream = open(self._csv_path, 'w', newline='')
        self._writer = None

        rospy.Subscriber('/plane_OccMap', OccupancyGrid, self._set_map,
                         queue_size=1)
        rospy.Subscriber('/laser_odom_init', Odometry, self._set_laser,
                         queue_size=10)
        rospy.Subscriber('/base_pose_ground_truth', Odometry,
                         self._set_ground_truth, queue_size=10)
        rospy.Subscriber('/registered_point_cloud', PointCloud2,
                         self._set_cloud, queue_size=1)
        rospy.Subscriber('/terrain_graph/informative_graph', TerrainGraph,
                         self._set_graph, queue_size=2)
        rospy.Subscriber('/terrain_graph/greedy_target', GreedyTarget,
                         self._set_target, queue_size=2)
        rospy.on_shutdown(self.close)
        self._timer = rospy.Timer(rospy.Duration(1.0), self.sample)

    def _set_map(self, message):
        with self._lock:
            self._map = message

    def _set_laser(self, message):
        with self._lock:
            self._laser_odom = message

    def _set_ground_truth(self, message):
        with self._lock:
            self._ground_truth = message

    def _set_cloud(self, message):
        with self._lock:
            self._cloud = message

    def _set_graph(self, message):
        with self._lock:
            self._graph = message

    def _set_target(self, message):
        with self._lock:
            self._target = message

    def sample(self, event):
        with self._lock:
            map_message = self._map
            laser = self._laser_odom
            ground = self._ground_truth
            cloud = self._cloud
            graph_message = self._graph
            target = self._target
        if map_message is None:
            return
        try:
            grid = grid_from_message(map_message)
        except ValueError as error:
            rospy.logwarn('诊断探针跳过非法地图: %s', error)
            return
        robot = laser
        robot_x = robot.pose.pose.position.x if robot is not None else 0.0
        robot_y = robot.pose.pose.position.y if robot is not None else 0.0
        data = np.asarray(grid.data, dtype=np.int16)
        graph = build_graph(grid, NODE_RESOLUTION, EDGE_RADIUS, 0.9, SAMPLE_STEP)
        frontiers = detect_frontiers(grid)
        clusters = cluster_frontiers(frontiers, grid.resolution)
        lattice_counts, lattice_rows = lattice_diagnostics(grid)
        edge_counts, edge_histogram, edge_rows = edge_diagnostics(grid, graph)
        row = {
            'sample_index': self._sample_index,
            'wall_timestamp': time.time(),
            'ros_timestamp': event.current_real.to_sec(),
            'map_stamp': map_message.header.stamp.to_sec(),
            'map_sequence': map_message.header.seq,
            'map_resolution': grid.resolution,
            'map_width': grid.width, 'map_height': grid.height,
            'origin_x': grid.origin_x, 'origin_y': grid.origin_y,
            'map_total_cells': len(data),
            'known_cells': int(np.count_nonzero(data >= 0)),
            'continuous_cells_0_98': int(np.count_nonzero(
                (data >= 0) & (data <= 98))),
            'inflated_99': int(np.count_nonzero(data == 99)),
            'blocked_100': int(np.count_nonzero(data == 100)),
            'blocked_gt100': int(np.count_nonzero(data > 100)),
            'unknown_cells': int(np.count_nonzero(data < 0)),
            'known_area_m2': int(np.count_nonzero(data >= 0)) * grid.resolution ** 2,
            'frontier_cells': len(frontiers),
            'frontier_clusters': len(clusters),
            'informative_graph_stamp': (
                graph_message.header.stamp.to_sec()
                if graph_message is not None else ''),
            'greedy_target_stamp': (
                target.header.stamp.to_sec() if target is not None else ''),
            'greedy_valid': bool(target.valid) if target is not None else False,
            'greedy_reason': target.reason if target is not None else 'NO_TARGET_MESSAGE',
            'greedy_target_id': target.node_id if target is not None else -1,
        }
        row.update(pose_values(laser, 'laser_'))
        row.update(pose_values(ground, 'ground_truth_'))
        row.update(cloud_statistics(cloud, robot))
        for radius in RADII:
            row.update(local_ratio(grid, robot_x, robot_y, radius))
        row.update(local_connectivity(grid, robot_x, robot_y))
        row.update(safe_component_and_funnel(graph_message, robot))
        for reason, count in lattice_counts.items():
            row['lattice_' + reason.lower()] = count
        for reason, count in edge_counts.items():
            row['edge_' + reason.lower()] = count
        row['edge_unknown_histogram_0p1'] = json.dumps(edge_histogram)
        row['probe_rebuilt_nodes'] = len(graph.nodes)
        row['probe_rebuilt_base_edges'] = len(graph.edges)
        row['probe_rebuilt_blocked_pairs'] = graph.blocked_edge_count

        if self._writer is None:
            self._writer = csv.DictWriter(self._csv_stream, fieldnames=list(row))
            self._writer.writeheader()
        self._writer.writerow(row)
        self._csv_stream.flush()
        snapshot = {
            'sample_index': self._sample_index,
            'ros_timestamp': row['ros_timestamp'],
            'map_stamp': row['map_stamp'],
            'resolution': grid.resolution, 'width': grid.width,
            'height': grid.height, 'origin_x': grid.origin_x,
            'origin_y': grid.origin_y, 'data': list(grid.data),
        }
        self._map_stream.write(json.dumps(snapshot, separators=(',', ':')) + '\n')
        detail = {
            'sample_index': self._sample_index,
            'ros_timestamp': row['ros_timestamp'],
            'map_stamp': row['map_stamp'],
            'lattice_candidates': lattice_rows,
            'edge_pairs': edge_rows,
        }
        self._detail_stream.write(json.dumps(detail, separators=(',', ':')) + '\n')
        self._map_stream.flush()
        self._detail_stream.flush()
        self._sample_index += 1

    def close(self):
        for stream in (self._csv_stream, self._map_stream, self._detail_stream):
            try:
                stream.close()
            except Exception:
                pass


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output-dir', required=True)
    args, ros_args = parser.parse_known_args()
    rospy.init_node('scene3_coldstart_probe', argv=[os.sys.argv[0]] + ros_args)
    Probe(args.output_dir)
    rospy.spin()


if __name__ == '__main__':
    main()
