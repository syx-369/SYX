#!/usr/bin/env python3
"""在统一地图成熟条件下记录地图分布与三个固定 map-frame 位置。"""

import argparse
import json
import math
import time
from pathlib import Path

import numpy as np
import rospy
from nav_msgs.msg import OccupancyGrid


REGIONS = {
    'A_flat': (-0.6708109677, -1.5720250309),
    'B_slope': (2.3291891515, 2.0279751122),
    'C_obstacle': (0.8291890919, 6.5279752910),
}


def query(message, x, y):
    col = math.floor((x - message.info.origin.position.x) / message.info.resolution)
    row = math.floor((y - message.info.origin.position.y) / message.info.resolution)
    if col < 0 or row < 0 or col >= message.info.width or row >= message.info.height:
        return None
    return int(message.data[col + message.info.width * row])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True)
    parser.add_argument('--min-known', type=int, default=350)
    parser.add_argument('--timeout', type=float, default=90.0)
    args = parser.parse_args()

    rospy.init_node('fixed_region_probe', anonymous=True)
    deadline = time.monotonic() + args.timeout
    selected = None
    attempts = 0
    while time.monotonic() < deadline and not rospy.is_shutdown():
        try:
            message = rospy.wait_for_message('/plane_OccMap', OccupancyGrid, timeout=5.0)
        except rospy.ROSException:
            continue
        attempts += 1
        data = np.asarray(message.data, dtype=np.int16)
        values = {name: query(message, *xy) for name, xy in REGIONS.items()}
        if int(np.count_nonzero(data >= 0)) >= args.min_known and all(
                value is not None and value >= 0 for value in values.values()):
            selected = (message, data, values)
            break
    if selected is None:
        raise RuntimeError('超时：没有收到满足 known 数量且三个固定位置均已知的地图')

    message, data, values = selected
    continuous = data[(data >= 0) & (data <= 98)]
    unique, counts = np.unique(data, return_counts=True)
    result = {
        'selection': {
            'min_known': args.min_known,
            'attempts': attempts,
            'wall_elapsed_s': args.timeout - max(0.0, deadline - time.monotonic()),
        },
        'map': {
            'sequence': int(message.header.seq),
            'stamp': message.header.stamp.to_sec(),
            'frame_id': message.header.frame_id,
            'width': message.info.width,
            'height': message.info.height,
            'resolution': message.info.resolution,
            'origin': [message.info.origin.position.x, message.info.origin.position.y],
            'value_counts': {str(int(k)): int(v) for k, v in zip(unique, counts)},
            'known_cells': int(np.count_nonzero(data >= 0)),
            'continuous_cells_0_98': int(continuous.size),
            'cells_99': int(np.count_nonzero(data == 99)),
            'cells_100': int(np.count_nonzero(data == 100)),
            'continuous_mean': float(np.mean(continuous)) if continuous.size else None,
            'continuous_max': int(np.max(continuous)) if continuous.size else None,
        },
        'regions': {
            name: {'x': xy[0], 'y': xy[1], 'cost': values[name]}
            for name, xy in REGIONS.items()
        },
    }
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
