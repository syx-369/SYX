#!/usr/bin/env python3
"""只读记录实际 ROS 输出、频率、TF 和 Gazebo 状态。"""
import argparse
import collections
import json
import time
from pathlib import Path
import numpy as np
import rospy
import tf
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs import point_cloud2
from gazebo_msgs.srv import GetModelState

p = argparse.ArgumentParser()
p.add_argument('--output', required=True)
p.add_argument('--seconds', type=float, default=15)
a = p.parse_args()
out = Path(a.output)
out.mkdir(parents=True, exist_ok=False)
rospy.init_node('terrain_qualification_observer', anonymous=True)
listener = tf.TransformListener()
latest, times = {}, collections.defaultdict(list)
def cb(msg, topic):
    latest[topic] = msg
    times[topic].append((time.monotonic(), rospy.Time.now().to_sec()))
topics = {'/velodyne_points': PointCloud2, '/registered_point_cloud': PointCloud2,
          '/plane_OccMap': OccupancyGrid, '/local_traversibility_ponit_cloud': PointCloud2,
          '/base_pose_ground_truth': Odometry, '/laser_odom_init': Odometry}
subs = [rospy.Subscriber(t, cls, cb, callback_args=t, queue_size=2) for t, cls in topics.items()]
time.sleep(a.seconds)
result = {'topics': {}, 'tf': {}, 'wall_sample_seconds': a.seconds}
for topic, cls in topics.items():
    msg = latest.get(topic)
    ts = times[topic]
    d = {'message_type': cls._type, 'received': len(ts)}
    if len(ts)>1:
        d['wall_hz'] = (len(ts)-1)/(ts[-1][0]-ts[0][0])
        d['sim_hz'] = (len(ts)-1)/(ts[-1][1]-ts[0][1])
    if msg is not None:
        d['frame_id'] = msg.header.frame_id
        d['stamp'] = msg.header.stamp.to_sec()
        if isinstance(msg, PointCloud2):
            d['points'] = msg.width*msg.height
            d['fields'] = [f.name for f in msg.fields]
            fields = ['x','y','z'] + (['intensity'] if 'intensity' in d['fields'] else [])
            cloud = np.array(list(point_cloud2.read_points(msg, field_names=fields, skip_nans=True)))
            np.savez_compressed(out/(topic[1:]+'.npz'), points=cloud)
            if 'intensity' in fields:
                d['intensity_counts'] = dict(zip(*[x.tolist() for x in np.unique(cloud[:,3], return_counts=True)]))
        elif isinstance(msg, OccupancyGrid):
            d.update(width=msg.info.width,height=msg.info.height,resolution=msg.info.resolution,
                origin=[msg.info.origin.position.x,msg.info.origin.position.y,msg.info.origin.position.z],
                origin_quaternion=[msg.info.origin.orientation.x,msg.info.origin.orientation.y,msg.info.origin.orientation.z,msg.info.origin.orientation.w])
            grid = np.array(msg.data).reshape(msg.info.height,msg.info.width)
            d['value_counts'] = {str(k):int(v) for k,v in zip(*np.unique(grid,return_counts=True))}
            np.savez_compressed(out/'grid.npz', data=grid, origin=d['origin'], resolution=d['resolution'])
        else:
            q=msg.pose.pose
            d['position']=[q.position.x,q.position.y,q.position.z]
            d['quaternion']=[q.orientation.x,q.orientation.y,q.orientation.z,q.orientation.w]
            d['child_frame_id']=msg.child_frame_id
    result['topics'][topic]=d
for parent,child in [('world','map'),('map','sensor'),('sensor','base_link'),('base_link','velodyne'),('map','odom')]:
    try:
        pos,rot=listener.lookupTransform(parent,child,rospy.Time(0))
        result['tf'][parent+' -> '+child]={'translation':pos,'rotation':rot}
    except tf.Exception as exc:
        result['tf'][parent+' -> '+child]={'error':str(exc)}
try:
    state=rospy.ServiceProxy('/gazebo/get_model_state',GetModelState)('scout/','world')
    result['scout_world']={'success':state.success,'position':[state.pose.position.x,state.pose.position.y,state.pose.position.z]}
except Exception as exc:
    result['scout_world']={'error':str(exc)}
(out/'observations.json').write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n')
print(json.dumps(result,indent=2,ensure_ascii=False))
