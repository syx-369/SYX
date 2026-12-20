#!/usr/bin/env python3
"""收集临时 TERRAIN_DEBUG 日志并保存结构化样本。"""

import argparse
import json
import re
import time
from pathlib import Path

import rospy
from rosgraph_msgs.msg import Log


parser = argparse.ArgumentParser()
parser.add_argument('--output', required=True)
parser.add_argument('--seconds', type=float, default=40.0)
args = parser.parse_args()

pattern = re.compile(
    r'TERRAIN_DEBUG_SAMPLE tag=(\S+) x=(\S+) y=(\S+) cx=(\S+) cy=(\S+) cz=(\S+) '
    r'angle=(\S+) flatness=(\S+) traversability=(\S+) pre_cost=(-?\d+) published_cost=(-?\d+)')
samples = {}


def callback(message):
    match = pattern.search(message.msg)
    if not match:
        return
    values = match.groups()
    samples[values[0]] = {
        'x': float(values[1]), 'y': float(values[2]),
        'center': [float(values[3]), float(values[4]), float(values[5])],
        'angle_deg': float(values[6]), 'flatness_m2': float(values[7]),
        'traversability': float(values[8]), 'pre_cost': int(values[9]),
        'published_cost': int(values[10]),
    }


rospy.init_node('fitplane_debug_recorder', anonymous=True)
subscriber = rospy.Subscriber('/rosout_agg', Log, callback, queue_size=100)
deadline = time.monotonic() + args.seconds
while time.monotonic() < deadline and not (
        all(f'map_{index}' in samples for index in range(10)) and
        all(name in samples for name in ('A_flat', 'B_slope', 'C_obstacle'))):
    time.sleep(0.1)

for sample in samples.values():
    angle = sample['angle_deg']
    flatness = sample['flatness_m2']
    expected = 1.0 if angle >= 40.0 or flatness >= 0.01 else 0.8 * angle / 40.0 + 0.2 * flatness / 0.01
    sample['expected_traversability'] = expected
    sample['formula_abs_error'] = abs(expected - sample['traversability'])
    expected_cost = 100 if sample['traversability'] == 1.0 else int(100.0 * sample['traversability'])
    sample['expected_pre_cost'] = expected_cost
    sample['pre_cost_exact'] = expected_cost == sample['pre_cost']

result = {'sample_count': len(samples), 'samples': samples}
output = Path(args.output)
output.parent.mkdir(parents=True, exist_ok=True)
output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
print(json.dumps(result, ensure_ascii=False, indent=2))
