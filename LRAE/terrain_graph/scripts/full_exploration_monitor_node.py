#!/usr/bin/env python3
"""只读记录冻结参考掩码上的完整探索覆盖；不参与策略。"""
import argparse
from collections import deque
import csv
from dataclasses import asdict
import hashlib
import json
import math
import os
import threading

import rospy
from nav_msgs.msg import OccupancyGrid, Odometry
from std_msgs.msg import String
from terrain_graph.full_exploration import (FullExplorationCoverage,
                                            MapToWorld, ReferenceMask)


def save_json(path, value):
    temporary = path + '.tmp'
    with open(temporary, 'w', encoding='utf-8') as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2, sort_keys=True,
                  allow_nan=False)
        stream.write('\n')
    os.replace(temporary, path)


class CoverageMonitor:
    def __init__(self, mask_path, output_dir, threshold, scene_id,
                 spawn_x, spawn_y):
        reference = ReferenceMask.from_json(mask_path)
        with open(mask_path, encoding='utf-8') as stream:
            mask_payload = json.load(stream)
        self.reference_frame = mask_payload.get('frame_id', 'map')
        if self.reference_frame not in ('map', 'world'):
            raise ValueError('reference frame_id must be map or world')
        if reference.scene_id != scene_id:
            raise ValueError('reference scene_id differs from episode')
        sx = reference.origin_x + (reference.spawn_cell[0] + 0.5) * reference.resolution
        sy = reference.origin_y + (reference.spawn_cell[1] + 0.5) * reference.resolution
        if abs(spawn_x - sx) > reference.resolution / 2 or abs(spawn_y - sy) > reference.resolution / 2:
            raise ValueError('reference spawn_cell does not contain spawn')
        self.metric = FullExplorationCoverage(reference, threshold)
        with open(mask_path, 'rb') as stream:
            self.mask_sha256 = hashlib.sha256(stream.read()).hexdigest()
        self.output_dir = output_dir
        self.summary_path = os.path.join(output_dir, 'full_coverage.json')
        self.trace_path = os.path.join(output_dir, 'full_coverage_trace.csv')
        self.lock = threading.RLock()
        self.first_map_sim_time_s = None
        self.first_complete_path_length_m = None
        self.path_length_m = None
        self.map_count = 0
        self.error = None
        self.last_map = None
        self.map_to_world = None
        self.world_odom_buffer = deque(maxlen=100)
        self.pending_map_odom = None
        self.alignment_pairs = 0
        self.alignment_max_translation_delta_m = 0.0
        with open(self.trace_path, 'w', newline='', encoding='utf-8') as stream:
            csv.writer(stream).writerow(
                ('sim_time_s', 'coverage', 'known_reference_cells',
                 'reference_cells', 'path_length_m'))
        self.save()
        rospy.Subscriber('/terrain_graph/global_known_map', OccupancyGrid,
                         self.map_callback, queue_size=1)
        rospy.Subscriber('/terrain_graph/execution_state', String,
                         self.execution_callback, queue_size=10)
        if self.reference_frame == 'world':
            rospy.Subscriber('/base_pose_ground_truth', Odometry,
                             self.world_odom_callback, queue_size=100)
            rospy.Subscriber('/laser_odom_init', Odometry,
                             self.map_odom_callback, queue_size=100)
        rospy.on_shutdown(self.on_shutdown)

    def snapshot(self):
        metric = self.metric
        first = metric.first_complete_time_s
        return {
            'status': 'ERROR' if self.error else
                      ('WAITING_FOR_ALIGNMENT' if self.reference_frame == 'world'
                       and self.map_to_world is None else
                       ('OBSERVED' if self.map_count else 'WAITING_FOR_MAP')),
            'error': self.error, 'scene_id': metric.reference.scene_id,
            'reference_frame': self.reference_frame,
            'map_to_world': asdict(self.map_to_world)
                            if self.map_to_world is not None else None,
            'alignment_pairs': self.alignment_pairs,
            'alignment_max_translation_delta_m':
                self.alignment_max_translation_delta_m,
            'reference_sha256': self.mask_sha256,
            'reference_area_m2': metric.reference.area_m2,
            'reference_cells': metric.reference.cell_count,
            'threshold': metric.threshold, 'map_count': self.map_count,
            'known_reference_cells': len(metric.known),
            'coverage': metric.coverage, 'complete': metric.complete,
            'first_map_sim_time_s': self.first_map_sim_time_s,
            'first_complete_sim_time_s': first,
            'first_complete_from_first_map_s': (
                first - self.first_map_sim_time_s
                if first is not None and self.first_map_sim_time_s is not None
                else None),
            'first_complete_path_length_m': self.first_complete_path_length_m,
            'last_path_length_m': self.path_length_m,
        }

    def save(self):
        save_json(self.summary_path, self.snapshot())

    def execution_callback(self, message):
        try:
            value = json.loads(message.data).get('total_travel_distance')
            if value is not None:
                value = float(value)
                if math.isfinite(value):
                    with self.lock:
                        self.path_length_m = value
        except (TypeError, ValueError):
            rospy.logwarn_throttle(10, 'full coverage: invalid execution state')

    @staticmethod
    def _pose(message):
        point = message.pose.pose.position
        quat = message.pose.pose.orientation
        return ((point.x, point.y, point.z),
                (quat.x, quat.y, quat.z, quat.w))

    def _try_pair(self, map_message):
        if not self.world_odom_buffer:
            return False
        stamp = map_message.header.stamp.to_sec()
        world_message = min(self.world_odom_buffer,
                            key=lambda item: abs(item.header.stamp.to_sec() - stamp))
        if abs(world_message.header.stamp.to_sec() - stamp) > 0.05:
            return False
        world_position, world_quaternion = self._pose(world_message)
        map_position, map_quaternion = self._pose(map_message)
        candidate = MapToWorld.from_pose_pair(
            world_position, world_quaternion, map_position, map_quaternion)
        if self.map_to_world is None:
            self.map_to_world = candidate
        else:
            delta = math.hypot(candidate.tx - self.map_to_world.tx,
                               candidate.ty - self.map_to_world.ty)
            self.alignment_max_translation_delta_m = max(
                self.alignment_max_translation_delta_m, delta)
            if delta > 0.25:
                self.error = 'world/map odometry alignment is unstable'
                self.save()
                rospy.logerr(self.error)
                rospy.signal_shutdown(self.error)
                return True
        self.alignment_pairs += 1
        self.pending_map_odom = None
        self.save()
        return True

    def world_odom_callback(self, message):
        with self.lock:
            self.world_odom_buffer.append(message)
            if self.pending_map_odom is not None:
                self._try_pair(self.pending_map_odom)

    def map_odom_callback(self, message):
        with self.lock:
            if not self._try_pair(message):
                self.pending_map_odom = message

    def map_callback(self, message):
        with self.lock:
            if self.error is not None:
                return
            if self.reference_frame == 'world' and self.map_to_world is None:
                return
            stamp = message.header.stamp.to_sec() or rospy.Time.now().to_sec()
            try:
                info = message.info
                was_complete = self.metric.complete
                self.metric.update(info.origin.position.x,
                                   info.origin.position.y, info.resolution,
                                   info.width, info.height, message.data, stamp,
                                   map_to_world=self.map_to_world)
                if self.first_map_sim_time_s is None:
                    self.first_map_sim_time_s = stamp
                self.map_count += 1
                self.last_map = {
                    'sim_time_s': stamp,
                    'origin_x': info.origin.position.x,
                    'origin_y': info.origin.position.y,
                    'resolution': info.resolution,
                    'width': info.width,
                    'height': info.height,
                    'data': list(message.data),
                    'map_to_world': asdict(self.map_to_world)
                                    if self.map_to_world is not None else None,
                }
                if self.metric.complete and not was_complete:
                    self.first_complete_path_length_m = self.path_length_m
                with open(self.trace_path, 'a', newline='', encoding='utf-8') as stream:
                    csv.writer(stream).writerow(
                        (stamp, self.metric.coverage, len(self.metric.known),
                         self.metric.reference.cell_count, self.path_length_m))
            except (ValueError, OverflowError) as error:
                self.error = repr(error)
                self.save()
                rospy.logerr('full coverage invalid map: %s', error)
                rospy.signal_shutdown('invalid full coverage map')
                return
            self.save()


    def on_shutdown(self):
        with self.lock:
            self.save()
            if self.last_map is not None:
                save_json(os.path.join(self.output_dir,
                                       'full_coverage_last_map.json'),
                          self.last_map)
                save_json(os.path.join(self.output_dir,
                                       'full_coverage_known_indices.json'),
                          {'reference_sha256': self.mask_sha256,
                           'known_reference_indices':
                               sorted(self.metric.known)})


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mask', required=True)
    parser.add_argument('--output-dir', required=True)
    parser.add_argument('--threshold', type=float, default=0.95)
    parser.add_argument('--scene-id', required=True)
    parser.add_argument('--spawn-x', type=float, required=True)
    parser.add_argument('--spawn-y', type=float, required=True)
    args = parser.parse_args()
    rospy.init_node('terrain_graph_full_exploration_monitor')
    CoverageMonitor(args.mask, args.output_dir, args.threshold,
                    args.scene_id, args.spawn_x, args.spawn_y)
    rospy.spin()


if __name__ == '__main__':
    main()
