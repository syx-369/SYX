#!/usr/bin/python3
"""RViz interaction and kinematic pose playback using actual TRG ROS paths."""
import json
import math
import threading
import time
from pathlib import Path

import numpy as np
import rospy
import tf
from geometry_msgs.msg import Point, PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, Path as NavPath
from std_msgs.msg import String, Float32MultiArray
from std_srvs.srv import SetBool, SetBoolResponse
from visualization_msgs.msg import Marker, MarkerArray


class LiveDemo:
    def __init__(self):
        self.lock = threading.RLock()
        self.pos = None
        self.nodes = None
        self.goal = None
        self.route = None
        self.route_index = 0
        self.yaw = 0.0
        self.autoplay = rospy.get_param('~autoplay', True)
        self.paused = False
        self.speed = float(rospy.get_param('~speed', 0.3))
        self.replan_interval = float(rospy.get_param('~replan_interval', 2.0))
        self.last_goal_sent = 0.0
        self.last_path = 0.0
        self.last_odom = 0.0
        self.initialized = 0.0
        self.last_tick = time.monotonic()
        self.last_viz = 0.0
        self.sequence = 0
        self.plan_count = 0
        self.reached = 0
        self.travel = 0.0
        self.planning_ms = 0.0
        self.message = 'Waiting for TRG graph'
        self.events = []
        self.trajectory = NavPath()
        self.trajectory.header.frame_id = 'map'
        self.odom_pub = rospy.Publisher('/fake_robot_pose', Odometry, queue_size=1)
        self.goal_pub = rospy.Publisher('/fake_goal', PoseStamped, queue_size=1)
        self.marker_pub = rospy.Publisher('/trg/demo/markers', MarkerArray, queue_size=1, latch=True)
        self.trace_pub = rospy.Publisher('/trg/demo/trajectory', NavPath, queue_size=1, latch=True)
        self.path_pub = rospy.Publisher('/trg/demo/current_path', NavPath, queue_size=1, latch=True)
        self.status_pub = rospy.Publisher('/trg/demo/status', String, queue_size=1, latch=True)
        self.tf_pub = tf.TransformBroadcaster()
        rospy.Subscriber('/trg/debug/default_globalTRG', MarkerArray, self.on_graph, queue_size=1)
        rospy.Subscriber('/trg/output/default_path', NavPath, self.on_path, queue_size=1)
        rospy.Subscriber('/trg/debug/default_pathInfo', Float32MultiArray, self.on_metrics, queue_size=1)
        rospy.Subscriber('/initialpose', PoseWithCovarianceStamped, self.on_initial, queue_size=1)
        rospy.Subscriber('/move_base_simple/goal', PoseStamped, self.on_goal, queue_size=1)
        rospy.Service('/trg/demo/autoplay', SetBool, self.set_autoplay)
        rospy.Service('/trg/demo/pause', SetBool, self.set_pause)
        self.timer = rospy.Timer(rospy.Duration(0.05), self.tick)
        rospy.on_shutdown(self.save_summary)

    def event(self, kind, **fields):
        item = dict(event=kind, wall_time=time.time(), **fields)
        self.events.append(item)
        rospy.loginfo(json.dumps(item))

    def on_graph(self, msg):
        if self.nodes is not None:
            return
        with self.lock:
            for marker in msg.markers:
                if marker.type == Marker.SPHERE_LIST and marker.points:
                    points = [[p.x, p.y, p.z-0.15] for p, c in zip(marker.points, marker.colors) if c.g > 0.5]
                    if len(points) < 100:
                        rospy.logwarn_throttle(10, 'Graph has fewer than 100 valid nodes; waiting for a usable graph')
                        return
                    self.nodes = np.asarray(points)
                    self.pos = self.nodes[np.argmin(np.linalg.norm(self.nodes[:, :2], axis=1))].copy()
                    self.initialized = time.monotonic()
                    self.message = 'Ready: use 2D Nav Goal to take control'
                    self.event('ready', graph_nodes=len(self.nodes), position=self.pos.tolist())
                    return

    def on_metrics(self, msg):
        with self.lock:
            if len(msg.data) > 3:
                self.planning_ms = float(msg.data[3])

    def on_path(self, msg):
        with self.lock:
            if self.pos is None or self.goal is None:
                return
            route = np.array([[p.pose.position.x, p.pose.position.y, p.pose.position.z] for p in msg.poses])
            if len(route) < 2 or not np.isfinite(route).all():
                return
            if np.linalg.norm(route[-1, :2]-self.goal[:2]) > 1.0:
                return  # Discard a late path belonging to a previous goal.
            self.route = route
            self.route_index = int(np.argmin(np.linalg.norm(route[:, :2]-self.pos[:2], axis=1)))
            self.last_path = time.monotonic()
            self.plan_count += 1
            self.path_pub.publish(msg)
            self.message = 'Following newly computed TRG path'
            self.event('path', count=self.plan_count, points=len(route), position=self.pos.tolist())

    def snap(self, xy):
        i = int(np.argmin(np.linalg.norm(self.nodes[:, :2]-xy, axis=1)))
        return self.nodes[i].copy(), float(np.linalg.norm(self.nodes[i, :2]-xy))

    def set_goal(self, goal, source):
        self.goal = goal.copy()
        self.route = None
        self.route_index = 0
        self.last_path = 0.0
        self.last_goal_sent = 0.0
        self.message = 'Planning to new goal'
        self.event('goal', source=source, goal=self.goal.tolist(), position=self.pos.tolist())

    def on_goal(self, msg):
        with self.lock:
            if self.nodes is None:
                return
            self.autoplay = False
            p = msg.pose.position
            goal, distance = self.snap(np.array([p.x, p.y]))
            if distance > 1.0:
                self.message = 'Goal outside valid graph: click traversable ground'
                self.event('goal_rejected', snap_distance=distance)
                return
            self.set_goal(goal, 'rviz')

    def on_initial(self, msg):
        with self.lock:
            if self.nodes is None:
                return
            p = msg.pose.pose.position
            pos, distance = self.snap(np.array([p.x, p.y]))
            if distance > 1.0:
                self.message = 'Start outside valid graph: click traversable ground'
                return
            self.autoplay = False
            self.pos, self.goal, self.route = pos, None, None
            self.trajectory.poses.clear()
            self.message = 'Start reset; use 2D Nav Goal'
            self.event('reset_pose', position=self.pos.tolist())

    def set_autoplay(self, req):
        with self.lock:
            self.autoplay = req.data
        return SetBoolResponse(True, 'Autoplay {}'.format(req.data))

    def set_pause(self, req):
        with self.lock:
            self.paused = req.data
        return SetBoolResponse(True, 'Paused {}'.format(req.data))

    def choose_goal(self):
        # Cycle between quadrants; choose a valid, distant graph node.
        angle = self.sequence * math.pi / 2 + math.pi / 4
        direction = np.array([math.cos(angle), math.sin(angle)])
        delta = self.nodes[:, :2]-self.pos[:2]
        score = delta @ direction
        score[np.linalg.norm(delta, axis=1) < 8.0] = -np.inf
        self.sequence += 1
        if np.isfinite(score).any():
            self.set_goal(self.nodes[int(np.argmax(score))], 'autoplay')

    def send_goal(self, now):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = rospy.Time.now()
        msg.pose.orientation.w = 1
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, self.goal)
        self.goal_pub.publish(msg)
        self.last_goal_sent = now

    def tick(self, _):
        with self.lock:
            now = time.monotonic()
            dt = min(0.1, now-self.last_tick)
            self.last_tick = now
            if self.pos is None:
                return
            if not self.paused:
                if self.goal is None and self.autoplay and now-self.initialized > 1.0:
                    self.choose_goal()
                if self.goal is not None:
                    remaining = np.linalg.norm(self.goal[:2]-self.pos[:2])
                    if remaining < 0.6:
                        self.reached += 1
                        self.event('reached', count=self.reached, goal_error_m=float(remaining), position=self.pos.tolist())
                        self.goal, self.route = None, None
                        self.message = 'Goal reached'
                    else:
                        if now-self.last_goal_sent >= self.replan_interval:
                            self.send_goal(now)
                        # Stop if the planner stops producing fresh paths.
                        if self.route is not None and now-self.last_path < 3*self.replan_interval:
                            budget = self.speed*dt
                            while budget > 0 and self.route_index < len(self.route):
                                delta = self.route[self.route_index]-self.pos
                                distance = float(np.linalg.norm(delta))
                                if distance < 1e-6:
                                    self.route_index += 1
                                    continue
                                step = min(budget, distance)
                                self.pos += delta*(step/distance)
                                self.travel += step
                                if np.linalg.norm(delta[:2]) > 1e-5:
                                    self.yaw = math.atan2(delta[1], delta[0])
                                budget -= step
                                if step >= distance:
                                    self.route_index += 1
            odom = Odometry()
            odom.header.stamp = rospy.Time.now()
            odom.header.frame_id = 'map'
            odom.child_frame_id = 'trg_demo_robot'
            odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = map(float, self.pos)
            odom.pose.pose.orientation.z = math.sin(self.yaw/2)
            odom.pose.pose.orientation.w = math.cos(self.yaw/2)
            self.odom_pub.publish(odom)
            self.tf_pub.sendTransform(tuple(self.pos), (0, 0, math.sin(self.yaw/2), math.cos(self.yaw/2)), odom.header.stamp, 'trg_demo_robot', 'map')
            if now-self.last_viz > 0.2:
                self.last_viz = now
                self.visualize(odom)

    def visualize(self, odom):
        pose = PoseStamped(header=odom.header, pose=odom.pose.pose)
        self.trajectory.poses.append(pose)
        self.trajectory.poses = self.trajectory.poses[-3000:]
        self.trajectory.header.stamp = odom.header.stamp
        self.trace_pub.publish(self.trajectory)
        markers = MarkerArray()
        def marker(i, kind, position, scale, color):
            m = Marker()
            m.header = odom.header
            m.ns, m.id, m.type, m.action = 'live_demo', i, kind, Marker.ADD
            m.pose.orientation.w = 1
            m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, position)
            m.scale.x, m.scale.y, m.scale.z = scale
            m.color.r, m.color.g, m.color.b, m.color.a = color
            markers.markers.append(m)
            return m
        # Remove the old point/heading markers; the Lite3 URDF is displayed instead.
        for old_id in (0,1):
            old = marker(old_id, Marker.SPHERE, self.pos, (1,1,1), (0,0,0,0))
            old.action = Marker.DELETE
        target = self.goal if self.goal is not None else self.pos
        marker(2, Marker.SPHERE, target+np.array([0,0,0.3]), (0.6,0.6,0.6), (1,0.25,0.25,1))
        text = marker(3, Marker.TEXT_VIEW_FACING, (0,28,8), (0,0,0.85), (1,1,1,1))
        mode = 'PAUSED' if self.paused else ('AUTO' if self.autoplay else 'INTERACTIVE')
        text.text = 'TRG LIVE | LITE3 | {}\nFixed stance / no gait\n{} paths | {} reached | {:.2f} ms'.format(mode,self.plan_count,self.reached,self.planning_ms)
        self.marker_pub.publish(markers)
        status = dict(mode=mode, position=self.pos.tolist(), goal=None if self.goal is None else self.goal.tolist(),
                      paths_received=self.plan_count, goals_reached=self.reached, distance_traveled_m=self.travel,
                      last_planning_ms=self.planning_ms, message=self.message, monotonic_time=time.monotonic())
        self.status_pub.publish(String(json.dumps(status)))

    def save_summary(self):
        target = rospy.get_param('~summary_path', '')
        if target:
            with self.lock:
                Path(target).write_text(json.dumps(dict(mode='kinematic pose following real TRG output; no robot dynamics', events=self.events, paths_received=self.plan_count, goals_reached=self.reached, distance_traveled_m=self.travel), indent=2)+'\n')


if __name__ == '__main__':
    rospy.init_node('trg_live_demo')
    LiveDemo()
    rospy.spin()
