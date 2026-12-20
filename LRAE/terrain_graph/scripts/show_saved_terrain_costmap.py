#!/usr/bin/env python3
"""在 RViz 中显示已保存的全场代价快照，不向导航节点提供地图。"""

import argparse
import time
import numpy as np
import rospy
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import PointCloud2
from capture_terrain_costmap_figure import colored_cloud


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--snapshot', required=True)
    parser.add_argument('--topic', default='/paper/full_scene_terrain_costmap')
    args = parser.parse_args()
    snapshot = np.load(args.snapshot, allow_pickle=False)
    raw = snapshot['raw']
    message = OccupancyGrid()
    message.header.frame_id = str(snapshot['frame_id'])
    message.info.height, message.info.width = raw.shape
    message.info.resolution = float(snapshot['resolution'])
    message.info.origin.position.x, message.info.origin.position.y = \
        map(float, snapshot['origin_xy'])
    message.info.origin.orientation.w = 1.
    message.data = raw.flatten().tolist()
    rospy.init_node('paper_full_scene_terrain_costmap')
    publisher = rospy.Publisher(args.topic, PointCloud2, queue_size=1, latch=True)
    cloud = colored_cloud(message)
    time.sleep(.5)
    publisher.publish(cloud)
    print('全场渐变代价图已发布：{}，{}×{} 格'.format(
        args.topic, message.info.width, message.info.height), flush=True)
    rospy.spin()


if __name__ == '__main__':
    main()
