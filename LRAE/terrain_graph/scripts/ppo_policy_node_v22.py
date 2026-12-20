#!/usr/bin/env python3
"""PPO-v2.2：v2.1 工程链 + 显式整条路径代价 logits。"""

import os
import sys

import torch

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from ppo_policy_node_v21 import PPOV21PolicyNode, rospy
from terrain_graph.drl_model_v22 import PathCostAwareGraphPointerActorCritic
from terrain_graph.ppo_training_v22 import PPOV22Trainer


class PPOV22PolicyNode(PPOV21PolicyNode):
    trainer_class = PPOV22Trainer

    def make_model(self, node_dim, embedding_dim, num_heads, num_layers,
                   feedforward_dim):
        return PathCostAwareGraphPointerActorCritic(
            node_dim=node_dim, embedding_dim=embedding_dim,
            num_heads=num_heads, num_layers=num_layers,
            feedforward_dim=feedforward_dim,
            path_hidden_dim=rospy.get_param('~network/path_hidden_dim', 32),
            path_cost_strength=rospy.get_param(
                '~network/path_cost_strength', 0.25),
            path_cost_weights=rospy.get_param(
                '~network/path_cost_weights', [0.25, 2.0, 1.0, 0.5]))


if __name__ == '__main__':
    torch.set_num_threads(1)
    rospy.init_node('terrain_graph_drl_policy')
    PPOV22PolicyNode()
    rospy.spin()
