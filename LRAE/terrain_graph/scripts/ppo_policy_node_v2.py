#!/usr/bin/env python3
"""PPO-v2 ROS 策略节点：复用 v1 rollout/执行链，actor 加入候选路径特征。"""

import os
import sys
from dataclasses import fields

import torch

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from ppo_policy_node import PPOPolicyNode, rospy
from terrain_graph.drl_model_v2 import PathAwareGraphPointerActorCritic
from terrain_graph.ppo_training_v2 import PPOV2Config, PPOV2Trainer


class PPOV2PolicyNode(PPOPolicyNode):
    trainer_class = PPOV2Trainer

    def make_model(self, node_dim, embedding_dim, num_heads, num_layers,
                   feedforward_dim):
        return PathAwareGraphPointerActorCritic(
            node_dim=node_dim, embedding_dim=embedding_dim,
            num_heads=num_heads, num_layers=num_layers,
            feedforward_dim=feedforward_dim,
            path_hidden_dim=rospy.get_param('~network/path_hidden_dim', 32))

    def make_trainer(self, model, config, device):
        values = {
            field.name: rospy.get_param('~ppo/' + field.name, field.default)
            for field in fields(PPOV2Config)
        }
        values['seed'] = self.seed
        trainer = self.trainer_class(
            model, PPOV2Config(**values), device, self.training)
        backbone = rospy.get_param('~v2/v1_backbone_checkpoint', '')
        if backbone and not os.path.isabs(backbone):
            backbone = os.path.join(os.path.dirname(os.path.dirname(os.path.realpath(__file__))), backbone)
        # v2 checkpoint 优先；只在全新训练时允许显式导入 v1 backbone。
        if (backbone and not os.path.exists(self.checkpoint_path)
                and os.path.exists(backbone)):
            state = torch.load(backbone, map_location=device)
            if state.get('version') != 'Terrain-Graph-PPO-v1':
                raise ValueError('v1_backbone_checkpoint is not PPO-v1')
            report = model.load_v1_backbone(state['model_state'])
            rospy.loginfo('PPO-v2 已导入 v1 backbone：%d tensors',
                          len(report['loaded']))
        return trainer


if __name__ == '__main__':
    torch.set_num_threads(1)
    rospy.init_node('terrain_graph_drl_policy')
    PPOV2PolicyNode()
    rospy.spin()
