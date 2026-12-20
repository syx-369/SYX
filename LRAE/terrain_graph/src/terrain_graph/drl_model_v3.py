"""Terrain-Graph-PPO-v3：地图 token 与图/路径候选交叉注意力。"""

import math

import torch
from torch import nn
from torch.nn import functional as F

from terrain_graph.drl_model_v22 import PathCostAwareGraphPointerActorCritic


class TerrainMapEncoderV3(nn.Module):
    """32x32 三通道在线地图 -> 8x8 patch token。"""

    def __init__(self, embedding_dim=64, heads=4, layers=2, patch_size=4):
        super().__init__()
        if embedding_dim % heads or 32 % patch_size:
            raise ValueError('incompatible map encoder dimensions')
        self.patch_size = patch_size
        self.patch_grid = 32 // patch_size
        self.patch_embed = nn.Conv2d(3, embedding_dim, patch_size,
                                     stride=patch_size)
        self.position = nn.Parameter(torch.zeros(
            1, self.patch_grid ** 2, embedding_dim))
        self.mask_token = nn.Parameter(torch.zeros(1, 1, embedding_dim))
        self.encoder = nn.ModuleList([
            nn.TransformerEncoderLayer(
                d_model=embedding_dim, nhead=heads,
                dim_feedforward=embedding_dim * 2, dropout=0.,
                batch_first=True, norm_first=True)
            for _ in range(layers)])
        self.norm = nn.LayerNorm(embedding_dim)
        nn.init.normal_(self.position, std=0.02)
        nn.init.normal_(self.mask_token, std=0.02)

    def forward(self, image, masked_patches=None):
        if image.dim() == 3:
            image = image.unsqueeze(0)
        if tuple(image.shape[1:]) != (3, 32, 32):
            raise ValueError('v3 map encoder expects [B,3,32,32]')
        tokens = self.patch_embed(image).flatten(2).transpose(1, 2)
        if masked_patches is not None:
            if tuple(masked_patches.shape) != tuple(tokens.shape[:2]):
                raise ValueError('map patch mask shape mismatch')
            tokens = torch.where(masked_patches.unsqueeze(-1),
                                 self.mask_token.expand_as(tokens), tokens)
        tokens = tokens + self.position
        for block in self.encoder:
            tokens = block(tokens)
        return self.norm(tokens)


class TerrainMapPretrainerV3(nn.Module):
    """只遮挡并重建当前已观测格，未知/未来地图不作为监督目标。"""

    def __init__(self, encoder=None):
        super().__init__()
        self.map_encoder = encoder or TerrainMapEncoderV3()
        dim = self.map_encoder.position.shape[-1]
        self.decoder = nn.Linear(
            dim, 2 * self.map_encoder.patch_size ** 2)

    def loss(self, image, masked_patches=None, mask_ratio=0.4,
             generator=None):
        if image.dim() == 3:
            image = image.unsqueeze(0)
        patch = self.map_encoder.patch_size
        known_fraction = F.avg_pool2d(
            image[:, :1], patch, patch).flatten(1)
        valid = known_fraction >= 0.25
        if masked_patches is None:
            if not 0 < mask_ratio <= 1:
                raise ValueError('mask_ratio must be in (0,1]')
            random = torch.rand(
                valid.shape, device=image.device, generator=generator)
            masked_patches = valid & (random < mask_ratio)
            for row in range(image.shape[0]):
                if not bool(masked_patches[row].any()) and bool(valid[row].any()):
                    first = int(torch.nonzero(valid[row])[0, 0])
                    masked_patches[row, first] = True
        if tuple(masked_patches.shape) != tuple(valid.shape):
            raise ValueError('map patch mask shape mismatch')
        if bool((masked_patches & ~valid).any()):
            raise ValueError('cannot reconstruct mostly unknown patch')
        if not bool(masked_patches.any()):
            raise ValueError('no observed map patch available for pretraining')
        tokens = self.map_encoder(image, masked_patches)
        output = self.decoder(tokens).transpose(1, 2)
        predicted = F.fold(output, output_size=(32, 32),
                           kernel_size=patch, stride=patch)
        selected = F.interpolate(
            masked_patches.reshape(image.shape[0], 1,
                                   self.map_encoder.patch_grid,
                                   self.map_encoder.patch_grid).float(),
            size=(32, 32), mode='nearest')
        weight = selected * image[:, :1]
        denom = weight.sum() * 2
        if float(denom) <= 0:
            raise ValueError('masked patches contain no observed cells')
        reconstruction = (predicted - image[:, 1:3]).square()
        return (reconstruction * weight).sum() / denom


class MapPathCrossAttentionActorCriticV3(
        PathCostAwareGraphPointerActorCritic):
    """保留 v2.2 path prior；新增可消融的地图-候选融合。"""

    def __init__(self, node_dim=7, embedding_dim=64, num_heads=4,
                 num_layers=3, feedforward_dim=128, path_hidden_dim=32,
                 map_fusion='cross', **kwargs):
        super().__init__(
            node_dim=node_dim, embedding_dim=embedding_dim,
            num_heads=num_heads, num_layers=num_layers,
            feedforward_dim=feedforward_dim,
            path_hidden_dim=path_hidden_dim, **kwargs)
        if map_fusion not in ('cross', 'mean', 'none'):
            raise ValueError('map_fusion must be cross, mean, or none')
        self.map_fusion = map_fusion
        self.map_encoder = TerrainMapEncoderV3(
            embedding_dim=embedding_dim, heads=num_heads)
        self.map_attention = nn.MultiheadAttention(
            embedding_dim, num_heads, batch_first=True)
        self.map_norm = nn.LayerNorm(embedding_dim)
        self.map_gain = nn.Parameter(torch.tensor(0.1))

    def forward(self, node_features, adjacency, current_index,
                candidate_indices, candidate_features, map_patch):
        if node_features.dim() == 2:
            node_features = node_features.unsqueeze(0)
        if adjacency.dim() == 2:
            adjacency = adjacency.unsqueeze(0)
        if candidate_features.dim() == 2:
            candidate_features = candidate_features.unsqueeze(0)
        if node_features.size(0) != 1 or candidate_indices.numel() == 0:
            raise ValueError('v3 expects one graph and >=1 legal candidate')
        if candidate_features.shape[-2:] != (
                candidate_indices.numel(), self.path_feature_dim):
            raise ValueError('candidate/path feature alignment mismatch')
        if not bool(((candidate_indices >= 0) &
                     (candidate_indices < node_features.shape[1])).all()):
            raise ValueError('candidate index outside graph')

        hidden = self.encode_graph(node_features, adjacency)
        current = hidden[:, int(current_index), :]
        global_context = hidden.mean(dim=1)
        state = self.state_decoder(torch.cat(
            (current, global_context), dim=-1))
        candidates = (hidden[:, candidate_indices.long(), :] +
                      self.path_encoder(candidate_features))

        map_tokens = self.map_encoder(map_patch)
        map_summary = map_tokens.mean(dim=1)
        if self.map_fusion == 'cross':
            map_context, _ = self.map_attention(
                candidates, map_tokens, map_tokens,
                need_weights=False)
        elif self.map_fusion == 'mean':
            map_context = map_summary.unsqueeze(1).expand_as(candidates)
        else:
            map_context = torch.zeros_like(candidates)
        gain = self.map_gain if self.map_fusion != 'none' else 0.
        candidates = candidates + gain * self.map_norm(map_context)
        if self.map_fusion != 'none':
            state = state + gain * map_summary
        query = self.pointer_query(state).unsqueeze(1)
        keys = self.pointer_key(candidates)
        pointer_logits = (query * keys).sum(dim=-1) / math.sqrt(
            self.embedding_dim)
        path_cost = (candidate_features *
                     self.path_cost_weights).sum(dim=-1)
        path_cost = path_cost - path_cost.mean(dim=-1, keepdim=True)
        logits = pointer_logits - self.path_cost_strength * path_cost
        value = self.value_head(torch.cat(
            (current + gain * map_summary,
             global_context + gain * map_summary), dim=-1)).squeeze(-1)
        return logits.squeeze(0), value.squeeze(0)

    def load_pretrained_map(self, checkpoint):
        if checkpoint.get('version') != 'Terrain-Map-SSL-v3':
            raise ValueError('not a Terrain-Map-SSL-v3 checkpoint')
        self.map_encoder.load_state_dict(checkpoint['map_encoder_state'])
