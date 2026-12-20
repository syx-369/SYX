#!/usr/bin/python3
"""Exercise the real ROS planner on its supplied map and save evidence."""
import argparse
import json
import time
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import rosbag
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path as RosPath
from sensor_msgs.msg import PointCloud2
from sensor_msgs import point_cloud2
from std_msgs.msg import Float32MultiArray
from visualization_msgs.msg import Marker, MarkerArray


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--map', choices=['indoor', 'mountain'], default='indoor')
    args = parser.parse_args()
    out = Path(__file__).resolve().parents[1] / 'evidence' / args.map
    out.mkdir(parents=True, exist_ok=True)
    rospy.init_node('trg_reproduction_check', anonymous=True)
    cloud = rospy.wait_for_message('/trg/output/default_preMap', PointCloud2, timeout=120)
    graph = rospy.wait_for_message('/trg/debug/default_globalTRG', MarkerArray, timeout=120)
    nodes_msg = next(m for m in graph.markers if m.type == Marker.SPHERE_LIST and m.points)
    edges_msg = next(m for m in graph.markers if m.type == Marker.LINE_LIST and m.points)
    nodes = np.array([[p.x, p.y, p.z - 0.15] for p, c in zip(nodes_msg.points, nodes_msg.colors) if c.g > 0.5])
    edges = np.array([[p.x, p.y] for p in edges_msg.points]).reshape(-1, 2, 2)
    xyz = np.array(list(point_cloud2.read_points(cloud, field_names=('x', 'y', 'z'), skip_nans=True)))
    start = nodes[np.argmin(np.linalg.norm(nodes[:, :2], axis=1))]
    order = np.argsort(np.linalg.norm(nodes[:, :2] - start[:2], axis=1))
    goals = [nodes[order[min(len(order)-1, int((len(order)-1)*q))]] for q in (0.45, 0.75, 0.98)]
    odom = Odometry()
    odom.header.frame_id = 'map'
    odom.pose.pose.orientation.w = 1.0
    odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = map(float, start)
    pub_odom = rospy.Publisher('/fake_robot_pose', Odometry, queue_size=1, latch=True)
    pub_goal = rospy.Publisher('/fake_goal', PoseStamped, queue_size=1)
    paths, infos = [], []
    rospy.Subscriber('/trg/output/default_path', RosPath, paths.append, queue_size=10)
    rospy.Subscriber('/trg/debug/default_pathInfo', Float32MultiArray, infos.append, queue_size=10)
    def publish_pose(_):
        odom.header.stamp = rospy.Time.now()
        pub_odom.publish(odom)
    timer = rospy.Timer(rospy.Duration(0.1), publish_pose)
    deadline = time.monotonic() + 15
    while pub_goal.get_num_connections() == 0 and time.monotonic() < deadline:
        rospy.sleep(0.1)
    rospy.sleep(1)
    report = {'map': args.map, 'map_points': len(xyz), 'valid_graph_nodes': len(nodes),
              'displayed_edge_segments': len(edges), 'start_xyz': start.tolist(),
              'mode': 'official prebuilt point cloud and simulated odometry; no vehicle dynamics',
              'goal_selection': 'valid graph nodes at distance quantiles 0.45, 0.75, 0.98; not random reachability trials',
              'metric_note': 'Upstream smooth_path_length is not populated. Use measured_path_length_3d_m. Planning time is the upstream graph search timer, excluding refinement and ROS transport.',
              'cases': []}
    all_paths = []
    with rosbag.Bag(str(out / 'planning_evidence.bag'), 'w') as bag:
        bag.write('/trg/output/default_preMap', cloud)
        bag.write('/trg/debug/default_globalTRG', graph)
        for i, goal in enumerate(goals):
            goal_msg = PoseStamped()
            goal_msg.header.frame_id = 'map'
            goal_msg.header.stamp = rospy.Time.now()
            goal_msg.pose.orientation.w = 1.0
            goal_msg.pose.position.x, goal_msg.pose.position.y, goal_msg.pose.position.z = map(float, goal)
            paths.clear()
            infos.clear()
            sent = time.monotonic()
            pub_goal.publish(goal_msg)
            deadline = sent + 20
            while (not paths or not infos) and time.monotonic() < deadline:
                rospy.sleep(0.02)
            if not paths or not infos:
                raise RuntimeError('No path/metrics for goal {}'.format(goal.tolist()))
            msg, info = paths[-1], infos[-1]
            points = np.array([[p.pose.position.x, p.pose.position.y, p.pose.position.z] for p in msg.poses])
            if len(points) < 2 or not np.isfinite(points).all():
                raise RuntimeError('Invalid output path')
            # The planner may snap endpoints to a graph node within its configured tolerance.
            start_error = float(np.linalg.norm(points[0, :2] - start[:2]))
            end_error = float(np.linalg.norm(points[-1, :2] - goal[:2]))
            if max(start_error, end_error) > 0.8:
                raise RuntimeError('Path endpoint outside configured goal tolerance')
            metrics = dict(zip(['direct_distance_m', 'raw_path_length_m', 'smooth_path_length_m', 'planning_time_ms', 'average_risk'], map(float, info.data)))
            case = dict(index=i+1, goal_xyz=goal.tolist(), path_points=len(points),
                        measured_path_length_3d_m=float(np.linalg.norm(np.diff(points, axis=0), axis=1).sum()),
                        start_error_m=start_error, goal_error_m=end_error, metrics=metrics)
            report['cases'].append(case)
            all_paths.append(points)
            bag.write('/fake_robot_pose', odom)
            bag.write('/fake_goal', goal_msg)
            bag.write('/trg/output/default_path', msg)
            bag.write('/trg/debug/default_pathInfo', info)
            print(json.dumps(case), flush=True)
            rospy.sleep(0.4)
    timer.shutdown()
    (out / 'results.json').write_text(json.dumps(report, indent=2) + '\n')
    np.savez_compressed(out / 'planning_data.npz', cloud=xyz, nodes=nodes, edges=edges,
                        **{'path_{}'.format(i+1): p for i, p in enumerate(all_paths)})
    fig, ax = plt.subplots(figsize=(12, 9))
    stride = max(1, len(xyz)//180000)
    sampled = xyz[::stride]
    sc = ax.scatter(sampled[:, 0], sampled[:, 1], c=sampled[:, 2], s=0.5, cmap='terrain', alpha=0.6, rasterized=True)
    from matplotlib.collections import LineCollection
    ax.add_collection(LineCollection(edges, colors='#7a7570', linewidths=0.2, alpha=0.25))
    for i, p in enumerate(all_paths):
        ax.plot(p[:, 0], p[:, 1], lw=2, label='Goal {} ({:.1f} m, {:.2f} ms)'.format(i+1, report['cases'][i]['measured_path_length_3d_m'], report['cases'][i]['metrics']['planning_time_ms']))
        ax.plot(p[-1, 0], p[-1, 1], 'o')
    ax.plot(start[0], start[1], 'k*', ms=13, label='Simulated start')
    ax.set_title('TRG-planner: official {} map / ROS Noetic\n{} map points; {} valid graph nodes'.format(args.map, len(xyz), len(nodes)))
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.set_aspect('equal')
    ax.legend()
    fig.colorbar(sc, ax=ax, label='Map height (m)')
    fig.tight_layout()
    fig.savefig(out / 'planning_result.png', dpi=160)
    print('PASS: saved {}'.format(out), flush=True)


if __name__ == '__main__':
    main()
