"""已知目标 PPO-v3：地图交叉注意力与独立 checkpoint 构造。"""

import torch

from terrain_graph.drl_model_v3 import MapPathCrossAttentionActorCriticV3
from terrain_graph.ppo_training_v2 import PPOV2Config
from terrain_graph.ppo_training_v3 import PPOV3Trainer


def make_goal_ppo_v3_trainer(seed=4777, training=True, device='cpu',
                             map_fusion='cross'):
    torch.set_num_threads(1)
    torch.manual_seed(seed)
    model = MapPathCrossAttentionActorCriticV3(
        node_dim=7, embedding_dim=64, num_heads=4, num_layers=3,
        feedforward_dim=128, path_hidden_dim=32,
        path_cost_strength=0.25,
        path_cost_weights=(0.25, 2.0, 1.0, 0.5),
        map_fusion=map_fusion)
    config = PPOV2Config(
        seed=seed, rollout_size=32, minimum_decisions=16,
        minibatch_size=8, ppo_epochs=4,
        path_distance_scale=40., path_integrated_risk_scale=40.)
    return PPOV3Trainer(model, config, device=device, training=training)


def load_goal_v1_backbone(model, checkpoint_path):
    """仅导入形状兼容的旧 goal actor/critic；v3 地图分支保持独立。"""
    state = torch.load(checkpoint_path, map_location='cpu')
    if state.get('version') != 'Terrain-Graph-Goal-PPO-v1':
        raise ValueError('not a Goal-PPO-v1 checkpoint')
    old = state['model_state']
    own = model.state_dict()
    compatible = {
        name: value for name, value in old.items()
        if name in own and own[name].shape == value.shape
    }
    if set(compatible) != set(old):
        raise ValueError('old goal checkpoint has incompatible parameters')
    missing, unexpected = model.load_state_dict(compatible, strict=False)
    if unexpected or any(
            not name.startswith(('map_encoder.', 'map_attention.',
                                 'map_norm.', 'map_gain'))
            for name in missing):
        raise ValueError('unexpected goal backbone mismatch')
    return {'loaded': len(compatible), 'new_map_parameters': len(missing)}
