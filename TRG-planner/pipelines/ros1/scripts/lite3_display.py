#!/usr/bin/python3
"""Display a frozen Lite3 stance at the simulated path-following pose."""
import json
import math
import threading
import xml.etree.ElementTree as ET

import numpy as np
import rospy
import tf
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState, PointCloud2
from std_msgs.msg import String
from tf.transformations import euler_matrix, quaternion_from_matrix, euler_from_quaternion, rotation_matrix


def standing_geometry(description, joints, clearance):
    robot = ET.fromstring(description)
    links = {x.get('name'): x for x in robot.findall('link')}
    children = {j.find('child').get('link') for j in robot.findall('joint')}
    root = next(name for name in links if name not in children)
    transforms = {root: np.eye(4)}
    pending = list(robot.findall('joint'))
    expected = {j.get('name') for j in pending if j.get('type') in ('revolute', 'continuous')}
    if set(joints) != expected:
        raise ValueError('Standing joint names must match all actuated model joints')
    while pending:
        progressed = False
        for j in pending[:]:
            parent, child = j.find('parent').get('link'), j.find('child').get('link')
            if parent not in transforms:
                continue
            origin = j.find('origin')
            xyz = list(map(float, origin.get('xyz', '0 0 0').split())) if origin is not None else [0,0,0]
            rpy = list(map(float, origin.get('rpy', '0 0 0').split())) if origin is not None else [0,0,0]
            transform = euler_matrix(*rpy)
            transform[:3,3] = xyz
            if j.get('name') in joints:
                value = joints[j.get('name')]
                limit = j.find('limit')
                if limit is not None and not float(limit.get('lower', '-inf')) <= value <= float(limit.get('upper', 'inf')):
                    raise ValueError('Standing angle outside joint limits: '+j.get('name'))
                axis = list(map(float, j.find('axis').get('xyz').split()))
                transform = transform @ rotation_matrix(value, axis)
            transforms[child] = transforms[parent] @ transform
            pending.remove(j)
            progressed = True
        if not progressed:
            raise ValueError('Invalid URDF joint tree')
    feet = {}
    bottoms = []
    for name, link in links.items():
        if name.endswith('_FOOT'):
            center = transforms[name][:3,3]
            radius = float(link.find('collision/geometry/sphere').get('radius'))
            feet[name] = center.tolist()
            bottoms.append(float(center[2]-radius))
    if len(feet) != 4 or max(bottoms)-min(bottoms) > 0.01:
        raise ValueError('Expected four approximately coplanar feet')
    return root, -min(bottoms)+clearance, feet


class Lite3Display:
    def __init__(self):
        self.lock = threading.Lock()
        self.joints = rospy.get_param('~standing_joints')
        self.root, self.height, feet = standing_geometry(rospy.get_param('/robot_description'), self.joints, rospy.get_param('~ground_clearance', 0.01))
        self.radius = rospy.get_param('~terrain_radius', 0.4)
        self.align = rospy.get_param('~align_to_terrain', True)
        self.cells = None
        self.normal = None
        self.tf_pub = tf.TransformBroadcaster()
        self.joint_pub = rospy.Publisher('/joint_states', JointState, queue_size=1)
        self.info_pub = rospy.Publisher('/trg/demo/model_info', String, queue_size=1, latch=True)
        self.info_pub.publish(String(json.dumps(dict(model='DeepRobotics Lite3', root_link=self.root, body_height_m=self.height,
            fixed_joints=self.joints, feet_in_body=feet, scale=1.0, mode='fixed standing pose; no gait or contact dynamics'))))
        self.map_sub = rospy.Subscriber('/trg/output/default_preMap', PointCloud2, self.on_map, queue_size=1, buff_size=16000000)
        self.odom_sub = rospy.Subscriber('/fake_robot_pose', Odometry, self.on_odom, queue_size=1)
        rospy.loginfo('Lite3 model: %d fixed joints, body height %.4f m, root %s',len(self.joints),self.height,self.root)

    def on_map(self, msg):
        if self.cells is not None:
            return
        fields = {f.name: f.offset for f in msg.fields}
        dtype = np.dtype(dict(names=['x','y','z'], formats=['>f4' if msg.is_bigendian else '<f4']*3,
                             offsets=[fields[k] for k in ('x','y','z')], itemsize=msg.point_step))
        raw = np.frombuffer(msg.data,dtype=dtype,count=msg.width*msg.height)
        points = np.column_stack([raw[k] for k in ('x','y','z')])
        points = points[np.isfinite(points).all(axis=1)]
        indices = np.floor(points[:,:2]/0.5).astype(np.int32)
        order = np.lexsort((indices[:,1],indices[:,0]))
        indices, points = indices[order], points[order]
        starts = np.r_[0,np.flatnonzero(np.any(np.diff(indices,axis=0),axis=1))+1,len(points)]
        cells = {tuple(indices[a]):points[a:b] for a,b in zip(starts[:-1],starts[1:])}
        with self.lock:
            self.cells = cells
        rospy.loginfo('Lite3 display terrain ready: %d points',len(points))
        self.map_sub.unregister()

    def ground(self, pos):
        normal = np.array([0.0,0.0,1.0])
        z = pos[2]
        if not self.align or self.cells is None:
            return z,normal
        cell = np.floor(pos[:2]/0.5).astype(int)
        chunks = [self.cells[(cell[0]+i,cell[1]+j)] for i in (-1,0,1) for j in (-1,0,1) if (cell[0]+i,cell[1]+j) in self.cells]
        if not chunks:
            return z,normal
        points = np.concatenate(chunks)
        points = points[np.linalg.norm(points[:,:2]-pos[:2],axis=1)<self.radius]
        if len(points)<8:
            return z,normal
        points = points[np.abs(points[:,2]-np.median(points[:,2]))<0.2]
        if len(points)<8:
            return z,normal
        A = np.column_stack((points[:,:2]-pos[:2],np.ones(len(points))))
        coefficients = np.linalg.lstsq(A,points[:,2],rcond=None)[0]
        normal = np.array([-coefficients[0],-coefficients[1],1.0])
        normal /= np.linalg.norm(normal)
        return float(coefficients[2]),normal

    def on_odom(self, msg):
        with self.lock:
            p,q = msg.pose.pose.position,msg.pose.pose.orientation
            pos = np.array([p.x,p.y,p.z])
            yaw = euler_from_quaternion((q.x,q.y,q.z,q.w))[2]
            z,normal = self.ground(pos)
            self.normal = normal if self.normal is None else 0.8*self.normal+0.2*normal
            normal = self.normal/np.linalg.norm(self.normal)
            forward = np.array([math.cos(yaw),math.sin(yaw),0.0])
            forward -= np.dot(forward,normal)*normal
            forward /= np.linalg.norm(forward)
            rotation = np.eye(4)
            rotation[:3,:3] = np.column_stack((forward,np.cross(normal,forward),normal))
            body = np.array([pos[0],pos[1],z])+self.height*normal
            self.tf_pub.sendTransform(tuple(body),tuple(quaternion_from_matrix(rotation)),msg.header.stamp,self.root,'map')
            joints = JointState()
            joints.header.stamp = msg.header.stamp
            joints.name = list(self.joints)
            joints.position = [self.joints[k] for k in joints.name]
            self.joint_pub.publish(joints)


if __name__=='__main__':
    rospy.init_node('lite3_display')
    Lite3Display()
    rospy.spin()
