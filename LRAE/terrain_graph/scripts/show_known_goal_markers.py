#!/usr/bin/env python3
"""在 RViz 显示已知终点和到达半径；只读回合的在线坐标校准结果。"""

import argparse
import json
import math
from pathlib import Path

import rospy
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray


def make_marker(marker_id, marker_type, x, y):
    marker = Marker()
    marker.header.frame_id = 'map'
    marker.header.stamp = rospy.Time.now()
    marker.ns = 'known_final_goal'
    marker.id = marker_id
    marker.type = marker_type
    marker.action = Marker.ADD
    marker.pose.position.x = x
    marker.pose.position.y = y
    marker.pose.orientation.w = 1.0
    marker.color.r = 0.1
    marker.color.g = 1.0
    marker.color.b = 0.2
    marker.color.a = 1.0
    return marker


def goal_markers(x, y, radius, world_x, world_y):
    center = make_marker(0, Marker.SPHERE, x, y)
    center.pose.position.z = 0.55
    center.scale.x = center.scale.y = center.scale.z = 0.9

    ring = make_marker(1, Marker.LINE_STRIP, x, y)
    ring.scale.x = 0.12
    ring.pose.position.x = ring.pose.position.y = 0.0
    ring.points = [Point(x + radius * math.cos(i * 2.0 * math.pi / 72),
                         y + radius * math.sin(i * 2.0 * math.pi / 72),
                         0.28) for i in range(73)]

    label = make_marker(2, Marker.TEXT_VIEW_FACING, x, y)
    label.pose.position.z = 1.8
    label.scale.z = 0.75
    label.color.r = label.color.g = label.color.b = 1.0
    label.text = 'FINAL GOAL ({:.1f}, {:.1f})'.format(world_x, world_y)
    return MarkerArray(markers=[center, ring, label])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--run-dir', type=Path, required=True)
    parser.add_argument('--world-x', type=float, default=12.0)
    parser.add_argument('--world-y', type=float, default=12.0)
    parser.add_argument('--radius', type=float, default=1.5)
    args = parser.parse_args()
    if args.radius <= 0 or not all(math.isfinite(v) for v in
                                   (args.world_x, args.world_y, args.radius)):
        raise ValueError('invalid goal marker arguments')
    rospy.init_node('known_goal_visual_marker', anonymous=False)
    publisher = rospy.Publisher('/terrain_graph/known_goal_markers',
                                MarkerArray, queue_size=1, latch=True)
    calibration = args.run_dir / 'goal_frame_calibration.json'
    while not rospy.is_shutdown() and not calibration.is_file():
        rospy.sleep(0.2)
    if rospy.is_shutdown():
        return
    x, y = json.loads(calibration.read_text())['goal_map_xy']
    if not all(math.isfinite(v) for v in (x, y)):
        raise ValueError('invalid calibrated goal map coordinates')
    rospy.loginfo('RViz final goal marker: map=(%.3f, %.3f), radius=%.2f',
                  x, y, args.radius)
    rate = rospy.Rate(1)
    while not rospy.is_shutdown():
        publisher.publish(goal_markers(x, y, args.radius,
                                       args.world_x, args.world_y))
        rate.sleep()


if __name__ == '__main__':
    main()
