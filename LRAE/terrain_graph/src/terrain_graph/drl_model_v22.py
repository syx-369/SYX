"""PPO-v2.2：在 v2 actor logits 中加入显式、可审计的整条路径代价。"""

import math

import torch

from terrain_graph.drl_model_v2 import PathAwareGraphPointerActorCritic


class PathCostAwareGraphPointerActorCritic(
        PathAwareGraphPointerActorCritic):
    """保留 v2.1 actor，仅加入固定下限强度的路径代价先验。

    PPO 仍然学习图编码器、pointer 和路径 MLP。显式代价项防止路径 residual
    再次被节点图表示完全淹没。四维输入已经由 trainer 归一化。
    """

    def __init__(self, *args, path_cost_strength=0.25,
                 path_cost_weights=(0.25, 2.0, 1.0, 0.5), **kwargs):
        super().__init__(*args, **kwargs)
        if path_cost_strength < 0.0:
            raise ValueError('path_cost_strength must be non-negative')
        if len(path_cost_weights) != self.path_feature_dim:
            raise ValueError('path_cost_weights must contain four values')
        if any(value < 0.0 for value in path_cost_weights):
            raise ValueError('path_cost_weights must be non-negative')
        self.register_buffer(
            'path_cost_strength', torch.tensor(float(path_cost_strength)))
        self.register_buffer(
            'path_cost_weights', torch.tensor(
                tuple(float(value) for value in path_cost_weights)))

    def forward(self, node_features, adjacency, current_index,
                candidate_indices, candidate_features):
        if node_features.dim() == 2:
            node_features = node_features.unsqueeze(0)
        if adjacency.dim() == 2:
            adjacency = adjacency.unsqueeze(0)
        if candidate_features.dim() == 2:
            candidate_features = candidate_features.unsqueeze(0)
        if node_features.size(0) != 1:
            raise ValueError('v2.2 online trainer expects batch size 1')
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
        fused_candidates = candidate_nodes + self.path_encoder(candidate_features)
        query = self.pointer_query(state).unsqueeze(1)
        keys = self.pointer_key(fused_candidates)
        pointer_logits = torch.sum(query * keys, dim=-1) / math.sqrt(
            self.embedding_dim)

        path_cost = torch.sum(
            candidate_features * self.path_cost_weights, dim=-1)
        # 中心化不改变 softmax，只让数值更稳定且便于审计。
        path_cost = path_cost - path_cost.mean(dim=-1, keepdim=True)
        logits = pointer_logits - self.path_cost_strength * path_cost
        value = self.value_head(
            torch.cat((current, global_context), dim=-1)).squeeze(-1)
        return logits.squeeze(0), value.squeeze(0)

    def load_v21_model(self, state_dict):
        own = self.state_dict()
        compatible = {
            name: value for name, value in state_dict.items()
            if name in own and own[name].shape == value.shape
        }
        missing, unexpected = self.load_state_dict(compatible, strict=False)
        return {'loaded': tuple(sorted(compatible)),
                'missing': tuple(sorted(missing)),
                'unexpected': tuple(sorted(unexpected))}
