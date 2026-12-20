#!/usr/bin/env python3
"""仅评估端使用 Gazebo world 真值判定目标到达，不发布导航子目标。"""

import csv
import json
import os
import threading

import rospy
from nav_msgs.msg import OccupancyGrid, Odometry
from std_msgs.msg import String

from terrain_graph.known_goal_core import GoalArrivalTracker
from terrain_graph.core import TerrainGrid
from terrain_graph.trajectory_risk import TrajectoryRiskAccumulator


def atomic_json(path, payload):
    temporary = path + '.tmp'
    with open(temporary, 'w', encoding='utf-8') as stream:
        json.dump(payload, stream, ensure_ascii=False, sort_keys=True, indent=2,
                  allow_nan=False)
        stream.write('\n')
    os.replace(temporary, path)


class KnownGoalMonitor:
    def __init__(self):
        goal_x = float(rospy.get_param('~goal_world_x'))
        goal_y = float(rospy.get_param('~goal_world_y'))
        radius = float(rospy.get_param('~goal_radius_m', 1.5))
        dwell = float(rospy.get_param('~goal_dwell_sim_s', 2.0))
        output_dir = rospy.get_param('~output_dir')
        os.makedirs(output_dir, exist_ok=True)
        self.tracker = GoalArrivalTracker(goal_x, goal_y, radius, dwell)
        self.output_dir = output_dir
        self.trajectory_risk = TrajectoryRiskAccumulator()
        self.lock = threading.RLock()
        self.pose_count = 0
        self.first_pose_sim_time_s = None
        self.path_length_m = None
        self.last_logged_second = None
        self.error = None
        self.result_pub = rospy.Publisher(
            '/terrain_graph/known_goal_result', String,
            queue_size=1, latch=True)
        self.trace_path = os.path.join(output_dir, 'known_goal_trace.csv')
        with open(self.trace_path, 'w', newline='', encoding='utf-8') as stream:
            csv.writer(stream).writerow(
                ('sim_time_s', 'world_x', 'world_y', 'goal_error_m',
                 'inside_goal_radius', 'confirmed_arrival'))
        self.save()
        rospy.Subscriber('/base_pose_ground_truth', Odometry,
                         self.pose_callback, queue_size=20)
        rospy.Subscriber('/plane_OccMap', OccupancyGrid,
                         self.risk_map_callback, queue_size=2)
        rospy.Subscriber('/laser_odom_init', Odometry,
                         self.risk_odom_callback, queue_size=20)
        rospy.Subscriber('/terrain_graph/execution_state', String,
                         self.execution_callback, queue_size=10)
        rospy.on_shutdown(self.save)

    def snapshot(self):
        tracker = self.tracker
        return {
            'status': 'ERROR' if self.error else
                      ('REACHED' if tracker.first_arrival_time_s is not None
                       else 'OBSERVING' if self.pose_count else 'WAITING_FOR_POSE'),
            'error': self.error,
            'goal_world_xy': [tracker.goal_x, tracker.goal_y],
            'goal_radius_m': tracker.radius_m,
            'goal_dwell_sim_s': tracker.dwell_sim_s,
            'pose_count': self.pose_count,
            'first_pose_sim_time_s': self.first_pose_sim_time_s,
            'last_pose_sim_time_s': tracker.last_time_s,
            'last_goal_error_m': tracker.last_error_m,
            'first_arrival_sim_time_s': tracker.first_arrival_time_s,
            'first_arrival_from_first_pose_s': (
                tracker.first_arrival_time_s - self.first_pose_sim_time_s
                if tracker.first_arrival_time_s is not None and
                self.first_pose_sim_time_s is not None else None),
            'last_path_length_m': self.path_length_m,
        }

    def save(self):
        with self.lock:
            payload = self.snapshot()
            atomic_json(os.path.join(self.output_dir, 'trajectory_risk_eval.json'),
                        self.trajectory_risk.snapshot())
            atomic_json(os.path.join(self.output_dir, 'known_goal_result.json'),
                        payload)
            self.result_pub.publish(String(json.dumps({
                'reached': payload['status'] == 'REACHED',
                'status': payload['status'],
                'first_arrival_sim_time_s': payload['first_arrival_sim_time_s'],
            })))

    def pose_callback(self, message):
        stamp = message.header.stamp.to_sec() or rospy.Time.now().to_sec()
        point = message.pose.pose.position
        with self.lock:
            try:
                self.tracker.update(point.x, point.y, stamp)
            except ValueError as error:
                self.error = str(error)
                self.save()
                rospy.signal_shutdown(self.error)
                return
            if self.first_pose_sim_time_s is None:
                self.first_pose_sim_time_s = stamp
            self.pose_count += 1
            second = int(stamp)
            if self.last_logged_second != second:
                self.last_logged_second = second
                with open(self.trace_path, 'a', newline='', encoding='utf-8') as stream:
                    csv.writer(stream).writerow((
                        stamp, point.x, point.y, self.tracker.last_error_m,
                        self.tracker.last_error_m <= self.tracker.radius_m,
                        self.tracker.first_arrival_time_s is not None))
            self.save()

    def execution_callback(self, message):
        try:
            value = json.loads(message.data).get('total_travel_distance')
            if value is not None:
                with self.lock:
                    self.path_length_m = float(value)
        except (ValueError, TypeError):
            rospy.logwarn_throttle(10, 'known goal monitor: invalid execution state')

    def risk_map_callback(self, message):
        info = message.info
        try:
            grid = TerrainGrid(info.origin.position.x,
                               info.origin.position.y, info.resolution,
                               info.width, info.height, message.data)
        except ValueError:
            return
        stamp = message.header.stamp.to_sec() or rospy.Time.now().to_sec()
        with self.lock:
            self.trajectory_risk.set_map(grid, stamp, message.header.frame_id)

    def risk_odom_callback(self, message):
        stamp = message.header.stamp.to_sec() or rospy.Time.now().to_sec()
        point = message.pose.pose.position
        with self.lock:
            self.trajectory_risk.add_pose(
                point.x, point.y, stamp, message.header.frame_id)


if __name__ == '__main__':
    rospy.init_node('terrain_graph_known_goal_monitor')
    KnownGoalMonitor()
    rospy.spin()
