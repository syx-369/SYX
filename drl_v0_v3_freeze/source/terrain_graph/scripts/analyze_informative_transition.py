#!/usr/bin/env python3
"""比较移动前后 Frontier、Graph 和 visited 的变化。"""

import argparse
import json
import math
from pathlib import Path


def distance(left, right):
    return math.hypot(left['x'] - right['x'], left['y'] - right['y'])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--before', required=True)
    parser.add_argument('--after', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--match-radius', type=float, default=0.2)
    args = parser.parse_args()

    before = json.loads(Path(args.before).read_text())
    after = json.loads(Path(args.after).read_text())
    before_cells = before['frontier_cells']
    after_cells = after['frontier_cells']
    before_matches = [
        min((distance(cell, candidate) for candidate in after_cells), default=float('inf'))
        for cell in before_cells
    ]
    after_matches = [
        min((distance(cell, candidate) for candidate in before_cells), default=float('inf'))
        for cell in after_cells
    ]
    persisted = [value for value in before_matches if value <= args.match_radius]
    robot_before = before['robot_position']
    robot_after = after['robot_position']
    nearby_before_indices = [
        index for index, cell in enumerate(before_cells)
        if math.hypot(cell['x'] - robot_before[0], cell['y'] - robot_before[1]) <= 6.0
    ]
    nearby_disappeared = sum(
        1 for index in nearby_before_indices if before_matches[index] > args.match_radius)
    before_visited = before['cases']['D_visited']
    after_visited = after['cases']['D_visited']
    result = {
        'match_radius_m': args.match_radius,
        'robot_motion_m': math.hypot(
            robot_after[0] - robot_before[0], robot_after[1] - robot_before[1]),
        'before': before['counts'],
        'after': after['counts'],
        'frontier_transition': {
            'old_cells': len(before_cells),
            'old_cells_persisted_near_same_position': len(persisted),
            'old_cells_disappeared_or_moved': len(before_cells) - len(persisted),
            'new_cells_without_old_match': sum(
                1 for value in after_matches if value > args.match_radius),
            'mean_position_change_of_persisted_m': (
                sum(persisted) / len(persisted) if persisted else None),
            'old_cells_within_6m_of_start': len(nearby_before_indices),
            'nearby_old_cells_disappeared_or_moved': nearby_disappeared,
        },
        'visited_persistence': {
            'before_node_id': before_visited['id'] if before_visited else None,
            'after_node_id': after_visited['id'] if after_visited else None,
            'same_stable_id_remains_visited': (
                before_visited is not None and after_visited is not None and
                before_visited['id'] == after_visited['id'] and
                before_visited['visited'] and after_visited['visited']),
        },
        'utility_before': before['utility'],
        'utility_after': after['utility'],
    }
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
