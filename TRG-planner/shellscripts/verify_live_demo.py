#!/usr/bin/python3
"""Integration checks for live replanning, movement, manual goals, pause, arrival."""
import json
import time
from pathlib import Path

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import SetBool
from visualization_msgs.msg import Marker, MarkerArray


def main():
    out = Path(__file__).resolve().parents[1] / 'evidence'
    rospy.init_node('verify_trg_live_demo', anonymous=True)
    speed = max(0.01, float(rospy.get_param('/trg_live_demo/speed', 0.3)))
    latest, statuses, positions, checks = {}, [], [], []
    def status_cb(msg):
        latest.clear()
        latest.update(json.loads(msg.data))
        statuses.append(dict(latest))
    def odom_cb(msg):
        p = msg.pose.pose.position
        positions.append([time.monotonic(), p.x, p.y, p.z])
    rospy.Subscriber('/trg/demo/status', String, status_cb, queue_size=10)
    rospy.Subscriber('/fake_robot_pose', Odometry, odom_cb, queue_size=100)
    def wait_for(condition, timeout, label):
        deadline = time.monotonic()+timeout
        while not condition():
            if time.monotonic() > deadline:
                raise AssertionError('Timeout: '+label)
            rospy.sleep(0.05)
        checks.append(label)
        print('PASS: '+label, flush=True)
    started = time.monotonic()
    try:
        wait_for(lambda: latest.get('paths_received', 0) >= 2, 25, 'Repeated real TRG path outputs')
        first = np.array(latest['position'])
        base_paths = latest['paths_received']
        wait_for(lambda: latest.get('paths_received', 0) >= base_paths+2 and np.linalg.norm(np.array(latest['position'])-first) > 3, max(15, 8/speed), 'Robot pose moves while new paths arrive')
        wait_for(lambda: latest.get('goals_reached', 0) >= 1, max(60, 100/speed), 'Automatic route reaches its goal')
        graph = rospy.wait_for_message('/trg/debug/default_globalTRG', MarkerArray, timeout=5)
        node_marker = next(m for m in graph.markers if m.type == Marker.SPHERE_LIST and m.points)
        nodes = np.array([[p.x, p.y, p.z-0.15] for p, c in zip(node_marker.points,node_marker.colors) if c.g>0.5])
        pos = np.array(latest['position'])
        # Choose a nearby valid target so the manual route can finish promptly.
        distance = np.linalg.norm(nodes[:, :2]-pos[:2],axis=1)
        goal = nodes[np.argmin(np.abs(distance-10.0))]
        pub = rospy.Publisher('/move_base_simple/goal', PoseStamped, queue_size=1)
        rospy.sleep(0.3)
        baseline = latest['paths_received']
        reached = latest['goals_reached']
        m = PoseStamped()
        m.header.frame_id='map'
        m.header.stamp=rospy.Time.now()
        m.pose.orientation.w=1
        m.pose.position.x,m.pose.position.y,m.pose.position.z=map(float,goal)
        pub.publish(m)
        wait_for(lambda: latest.get('mode')=='INTERACTIVE' and latest['paths_received']>baseline, 10, 'RViz goal takes over and triggers a new plan')
        pause = rospy.ServiceProxy('/trg/demo/pause', SetBool)
        pause(True)
        wait_for(lambda: latest.get('mode')=='PAUSED', 5, 'Pause service stops motion')
        p0 = np.array(latest['position'])
        rospy.sleep(1)
        assert np.linalg.norm(np.array(latest['position'])-p0)<0.001, 'Pose moved while paused'
        checks.append('Paused position remains fixed')
        pause(False)
        wait_for(lambda: latest.get('goals_reached',0)>reached, max(35, 50/speed), 'Manual target reached after resume')
        pts = np.array(positions)
        max_step = float(np.linalg.norm(np.diff(pts[:,1:],axis=0),axis=1).max())
        assert np.isfinite(pts).all() and max_step<0.25, 'Nonfinite or discontinuous pose'
        checks.append('Finite continuous poses, maximum update step below 0.25 m')
        success = True
    except Exception as exc:
        success = False
        print('FAIL: '+str(exc),flush=True)
        checks.append('FAIL: '+str(exc))
    finally:
        try:
            rospy.ServiceProxy('/trg/demo/pause', SetBool)(False)
            rospy.ServiceProxy('/trg/demo/autoplay', SetBool)(True)
        except rospy.ServiceException:
            pass
        report = dict(success=success, checks=checks, elapsed_s=time.monotonic()-started,
                      final_status=dict(latest), status_samples=len(statuses), odometry_samples=len(positions),
                      max_pose_step_m=float(np.linalg.norm(np.diff(np.array(positions)[:,1:],axis=0),axis=1).max()) if len(positions)>1 else None,
                      scope='kinematic tracking and live replanning on static official map; no dynamics or dynamic-obstacle validation')
        (out/'live_demo_test.json').write_text(json.dumps(report,indent=2)+'\n')
        (out/'live_status_samples.json').write_text(json.dumps(statuses)+'\n')
        np.save(out/'live_odometry.npy',np.array(positions))
        print(json.dumps(report,indent=2),flush=True)
    if not success:
        raise SystemExit(1)


if __name__=='__main__':
    main()
