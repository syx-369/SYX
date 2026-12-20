#!/usr/bin/env python3
"""PPO-v2.1：v2 actor + 一次性 success bonus + 更强 terrain reward。"""

import os
import sys

import torch

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from ppo_policy_node_v2 import PPOV2PolicyNode, rospy
from terrain_graph.ppo_environment_v21 import PPOV21Environment
from terrain_graph.ppo_training_v21 import PPOV21Trainer


class PPOV21PolicyNode(PPOV2PolicyNode):
    environment_class = PPOV21Environment
    trainer_class = PPOV21Trainer


if __name__ == '__main__':
    torch.set_num_threads(1)
    rospy.init_node('terrain_graph_drl_policy')
    PPOV21PolicyNode()
    rospy.spin()
