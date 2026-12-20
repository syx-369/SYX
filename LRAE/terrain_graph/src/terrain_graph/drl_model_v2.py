"""Terrain-Graph-PPO-v2：在候选节点表示中显式融合整条路径特征。"""

import math

import torch
from torch import nn

from terrain_graph.drl_model import GraphPointerActorCritic


class PathAwareGraphPointerActorCritic(GraphPointerActorCritic):
    """保留 v1 图编码器和 critic，只扩展 actor 的候选 key。

    路径分支末层从零初始化，因此模型可从 v1 actor 行为平滑起步；训练后该
    residual 才会改变候选表示。candidate_features 顺序固定为：路径距离、
    平均风险、最大风险、积分风险。
    """

    candidate_feature_names = (
        'path_distance', 'path_mean_risk', 'path_max_risk',
        'path_integrated_risk')

    def __init__(self, node_dim: int, embedding_dim: int = 64,
                 num_heads: int = 4, num_layers: int = 3,
                 feedforward_dim: int = 128,
                 path_hidden_dim: int = 32):
        super().__init__(node_dim, embedding_dim, num_heads, num_layers,
                         feedforward_dim)
        self.path_feature_dim = 4
        self.path_encoder = nn.Sequential(
            nn.Linear(self.path_feature_dim, path_hidden_dim), nn.ReLU(),
            nn.Linear(path_hidden_dim, embedding_dim))
        # 让 v2 初始 actor 与对应 v1 权重严格一致，随后由 PPO 学习路径 residual。
        nn.init.zeros_(self.path_encoder[-1].weight)
        nn.init.zeros_(self.path_encoder[-1].bias)

    def forward(self, node_features, adjacency, current_index,
                candidate_indices, candidate_features):
        if node_features.dim() == 2:
            node_features = node_features.unsqueeze(0)
        if adjacency.dim() == 2:
            adjacency = adjacency.unsqueeze(0)
        if candidate_features.dim() == 2:
            candidate_features = candidate_features.unsqueeze(0)
        if node_features.size(0) != 1:
            raise ValueError('v2 online trainer currently expects batch size 1')
        if candidate_indices.numel() == 0:
            raise ValueError('candidate_indices cannot be empty')
        if candidate_features.shape[-2:] != (
                candidate_indices.numel(), self.path_feature_dim):
            raise ValueError('candidate path feature shape does not match candidates')

        hidden = self.encode_graph(node_features, adjacency)
        current = hidden[:, int(current_index), :]
        global_context = hidden.mean(dim=1)
        state = self.state_decoder(torch.cat((current, global_context), dim=-1))
        candidate_nodes = hidden[:, candidate_indices.long(), :]
        # 节点图表示 + 路径 MLP residual，二者共同决定 pointer key。
        fused_candidates = candidate_nodes + self.path_encoder(candidate_features)
        query = self.pointer_query(state).unsqueeze(1)
        keys = self.pointer_key(fused_candidates)
        logits = torch.sum(query * keys, dim=-1) / math.sqrt(self.embedding_dim)
        value = self.value_head(
            torch.cat((current, global_context), dim=-1)).squeeze(-1)
        return logits.squeeze(0), value.squeeze(0)

    def load_v1_backbone(self, state_dict):
        """只导入名称和形状兼容的 v1 参数，绝不伪装成 v2 checkpoint。"""
        own = self.state_dict()
        compatible = {
            name: value for name, value in state_dict.items()
            if name in own and own[name].shape == value.shape
        }
        missing, unexpected = self.load_state_dict(compatible, strict=False)
        return {'loaded': tuple(sorted(compatible)),
                'missing': tuple(sorted(missing)),
                'unexpected': tuple(sorted(unexpected))}
