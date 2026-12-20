#!/usr/bin/env python3
"""对一帧真实 /plane_OccMap 做 A/B/C/D 坐标查询并保存结果。"""

import json
import os

import rospy
from nav_msgs.msg import OccupancyGrid

from terrain_graph.core import TerrainGrid


def cell_center(message, linear_index):
    row, col = divmod(linear_index, message.info.width)
    return (
        message.info.origin.position.x + (col + 0.5) * message.info.resolution,
        message.info.origin.position.y + (row + 0.5) * message.info.resolution,
    )


def select_index(values, predicate, key):
    candidates = [index for index, value in enumerate(values) if predicate(value)]
    return min(candidates, key=lambda index: key(values[index])) if candidates else None


def main():
    rospy.init_node('terrain_query_test', anonymous=True)
    topic = rospy.get_param('~topic', '/plane_OccMap')
    output_path = rospy.get_param('~output', '')
    message = rospy.wait_for_message(topic, OccupancyGrid, timeout=20.0)
    grid = TerrainGrid(
        message.info.origin.position.x, message.info.origin.position.y,
        message.info.resolution, message.info.width, message.info.height, message.data)
    values = list(message.data)
    selections = {
        'A_flat': select_index(values, lambda value: 0 <= value <= 10, lambda value: value),
        'B_slope': select_index(values, lambda value: 11 <= value <= 98, lambda value: abs(value - 30)),
        'C_blocked': select_index(values, lambda value: value >= 99, lambda value: -value),
        'D_unknown': select_index(values, lambda value: value < 0, lambda value: 0),
    }
    results = {
        'map': {
            'seq': message.header.seq, 'frame_id': message.header.frame_id,
            'origin': [grid.origin_x, grid.origin_y], 'resolution': grid.resolution,
            'width': grid.width, 'height': grid.height,
        },
        'queries': {},
    }
    for name, index in selections.items():
        if index is None:
            results['queries'][name] = None
            continue
        x, y = cell_center(message, index)
        query = grid.query(x, y)
        results['queries'][name] = {
            'x': x, 'y': y, 'source_index': index,
            'source_raw_cost': values[index], 'raw_cost': query.raw_cost,
            'normalized_risk': query.normalized_risk,
            'known': query.known, 'blocked': query.blocked,
            'exact_match': values[index] == query.raw_cost,
        }
    rendered = json.dumps(results, ensure_ascii=False, indent=2)
    print(rendered)
    if output_path:
        os.makedirs(os.path.dirname(output_path), exist_ok=True)
        with open(output_path, 'w') as stream:
            stream.write(rendered + '\n')


if __name__ == '__main__':
    main()
