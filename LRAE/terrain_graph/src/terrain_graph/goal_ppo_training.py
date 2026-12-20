"""目标条件、地形风险 PPO 的独立 checkpoint 和共享构造。"""

import torch

from terrain_graph.drl_model_v22 import PathCostAwareGraphPointerActorCritic
from terrain_graph.ppo_training_v2 import PPOV2Config
from terrain_graph.ppo_training_v22 import PPOV22Trainer


class GoalPPOTrainer(PPOV22Trainer):
    checkpoint_version = 'Terrain-Graph-Goal-PPO-v1'


def make_goal_ppo_trainer(seed=4777, training=True, device='cpu'):
    torch.set_num_threads(1)
    torch.manual_seed(seed)
    model = PathCostAwareGraphPointerActorCritic(
        node_dim=7, embedding_dim=64, num_heads=4, num_layers=3,
        feedforward_dim=128, path_hidden_dim=32,
        path_cost_strength=0.25,
        path_cost_weights=(0.25, 2.0, 1.0, 0.5))
    config = PPOV2Config(
        seed=seed, rollout_size=32, minimum_decisions=16,
        minibatch_size=8, ppo_epochs=4,
        path_distance_scale=40., path_integrated_risk_scale=40.)
    return GoalPPOTrainer(model, config, device=device, training=training)
