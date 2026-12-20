#!/usr/bin/env python3
"""已知目标 PPO-v3 在线节点；v1/v2 policy 脚本与 checkpoint 均不覆盖。"""

import os
import torch  # ROS 的系统 numpy 路径必须在 PyTorch 加载后再追加。
import sys

if '/usr/lib/python3/dist-packages' not in sys.path:
    sys.path.append('/usr/lib/python3/dist-packages')
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

import rospy

from known_goal_ppo_policy_node import KnownGoalPPOPolicyNode
from terrain_graph.goal_ppo_training_v3 import make_goal_ppo_v3_trainer
from terrain_graph.map_v3 import with_map_patch


class KnownGoalPPOV3PolicyNode(KnownGoalPPOPolicyNode):
    policy_version = 'Terrain-Graph-Goal-PPO-v3'

    def __init__(self):
        self.latest_terrain_grid = None
        super().__init__()

    def make_trainer(self):
        fusion = rospy.get_param('~map_fusion', 'cross')
        return make_goal_ppo_v3_trainer(
            seed=self.seed, training=self.training,
            device='cpu', map_fusion=fusion)

    def current_observation(self, exclude_pending=False):
        graph = super().current_observation(
            exclude_pending=exclude_pending)
        if self.latest_terrain_grid is None:
            raise ValueError('v3 waits for the live /plane_OccMap')
        return with_map_patch(
            graph, self.latest_terrain_grid, self.robot_map)


if __name__ == '__main__':
    rospy.init_node('terrain_graph_known_goal_policy')
    KnownGoalPPOV3PolicyNode()
    rospy.spin()
