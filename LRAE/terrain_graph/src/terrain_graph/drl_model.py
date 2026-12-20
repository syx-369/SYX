"""ARiADNE 风格的最小图注意力 actor-critic。

保留 graph encoder、current-state decoder、masked pointer 三个核心思想；不移植
ARiADNE 的地图、NodeManager、Ray 或完整 SAC 实现。
"""

import math

import torch
from torch import nn


class GraphAttentionLayer(nn.Module):
    def __init__(self, embedding_dim: int, num_heads: int, feedforward_dim: int):
        super().__init__()
        self.num_heads = num_heads
        self.norm1 = nn.LayerNorm(embedding_dim)
        self.attention = nn.MultiheadAttention(
            embedding_dim, num_heads, batch_first=True)
        self.norm2 = nn.LayerNorm(embedding_dim)
        self.feedforward = nn.Sequential(
            nn.Linear(embedding_dim, feedforward_dim), nn.ReLU(),
            nn.Linear(feedforward_dim, embedding_dim))

    def forward(self, node_embeddings, adjacency):
        normalized = self.norm1(node_embeddings)
        # PyTorch 中 True 表示该 query-key 对不可见；self-loop 由适配器保证。
        attention_mask = ~adjacency.bool()
        if attention_mask.dim() == 3:
            if attention_mask.size(0) == 1:
                attention_mask = attention_mask.squeeze(0)
            else:
                attention_mask = attention_mask.repeat_interleave(
                    self.num_heads, dim=0)
        attended, _ = self.attention(
            normalized, normalized, normalized, attn_mask=attention_mask,
            need_weights=False)
        hidden = node_embeddings + attended
        return hidden + self.feedforward(self.norm2(hidden))


class GraphPointerActorCritic(nn.Module):
    def __init__(self, node_dim: int, embedding_dim: int = 64,
                 num_heads: int = 4, num_layers: int = 3,
                 feedforward_dim: int = 128):
        super().__init__()
        if embedding_dim % num_heads != 0:
            raise ValueError('embedding_dim must be divisible by num_heads')
        self.node_dim = int(node_dim)
        self.embedding_dim = int(embedding_dim)
        self.node_embedding = nn.Linear(node_dim, embedding_dim)
        self.encoder = nn.ModuleList([
            GraphAttentionLayer(embedding_dim, num_heads, feedforward_dim)
            for _ in range(num_layers)
        ])
        self.state_decoder = nn.Sequential(
            nn.Linear(embedding_dim * 2, embedding_dim), nn.ReLU(),
            nn.Linear(embedding_dim, embedding_dim))
        self.pointer_query = nn.Linear(embedding_dim, embedding_dim, bias=False)
        self.pointer_key = nn.Linear(embedding_dim, embedding_dim, bias=False)
        self.value_head = nn.Sequential(
            nn.Linear(embedding_dim * 2, embedding_dim), nn.ReLU(),
            nn.Linear(embedding_dim, 1))

    def encode_graph(self, node_features, adjacency):
        hidden = self.node_embedding(node_features)
        for layer in self.encoder:
            hidden = layer(hidden, adjacency)
        return hidden

    def forward(self, node_features, adjacency, current_index,
                candidate_indices):
        """返回合法候选的 logits 和当前状态 value；不为非法节点产生动作。"""
        if node_features.dim() == 2:
            node_features = node_features.unsqueeze(0)
        if adjacency.dim() == 2:
            adjacency = adjacency.unsqueeze(0)
        if node_features.size(0) != 1:
            raise ValueError('v0 online trainer currently expects batch size 1')
        if candidate_indices.numel() == 0:
            raise ValueError('candidate_indices cannot be empty')
        hidden = self.encode_graph(node_features, adjacency)
        current = hidden[:, int(current_index), :]
        global_context = hidden.mean(dim=1)
        state = self.state_decoder(torch.cat((current, global_context), dim=-1))
        candidates = hidden[:, candidate_indices.long(), :]
        query = self.pointer_query(state).unsqueeze(1)
        keys = self.pointer_key(candidates)
        logits = torch.sum(query * keys, dim=-1) / math.sqrt(self.embedding_dim)
        value = self.value_head(torch.cat((current, global_context), dim=-1)).squeeze(-1)
        return logits.squeeze(0), value.squeeze(0)
