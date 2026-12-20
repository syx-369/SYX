"""独立的地图条件 PPO-v3 训练器，严格隔离旧 checkpoint。"""

import numpy as np
import torch

from terrain_graph.drl_training import PendingPolicyAction
from terrain_graph.ppo_buffer import gae
from terrain_graph.ppo_training import clipped_policy_loss
from terrain_graph.ppo_training_v2 import (
    PPOV2Config, PPOV2Trainer, observation_tensors_v2)
from terrain_graph.map_v3 import map_patch_tensor


def observation_tensors_v3(observation, device, config):
    node, adjacency, candidates, paths = observation_tensors_v2(
        observation, device, config)
    patch = map_patch_tensor(observation, device)
    return node, adjacency, candidates, paths, patch


class PPOV3Trainer(PPOV2Trainer):
    checkpoint_version = 'Terrain-Graph-Goal-PPO-v3'

    def save(self, path, metadata=None):
        metadata = dict(metadata or {})
        if metadata.get('map_fusion', self.model.map_fusion) != self.model.map_fusion:
            raise ValueError('checkpoint map_fusion metadata mismatch')
        metadata['map_fusion'] = self.model.map_fusion
        super().save(path, metadata)

    def load(self, path, load_optimizer=True):
        state = torch.load(path, map_location=self.device)
        if state.get('version') != self.checkpoint_version:
            raise ValueError('not a Goal-PPO-v3 checkpoint')
        metadata = state.get('metadata', {})
        if metadata.get('map_fusion') != self.model.map_fusion:
            raise ValueError('v3 map_fusion differs from checkpoint')
        return super().load(path, load_optimizer=load_optimizer)

    def select_action(self, observation, deterministic=False):
        node, adjacency, candidates, paths, patch = observation_tensors_v3(
            observation, self.device, self.config)
        with torch.no_grad():
            logits, value = self.model(
                node, adjacency, observation.current_index,
                candidates, paths, patch)
            distribution = torch.distributions.Categorical(logits=logits)
            position = (int(torch.argmax(logits))
                        if deterministic else
                        int(distribution.sample()))
            action = torch.tensor(position, device=self.device)
            probability = float(distribution.probs[position].cpu())
            candidate = observation.candidates[position]
            return PendingPolicyAction(
                node_id=candidate.node_id, action_position=position,
                log_probability=distribution.log_prob(action),
                entropy=distribution.entropy(), value=value,
                probability=probability, observation=observation,
                probabilities=tuple(distribution.probs.cpu().tolist()))

    def state_value(self, observation):
        if observation is None or observation.current_index < 0:
            return 0.0
        node, adjacency, _, _, patch = observation_tensors_v3(
            observation, self.device, self.config)
        with torch.no_grad():
            hidden = self.model.encode_graph(
                node.unsqueeze(0), adjacency.unsqueeze(0))
            current = hidden[:, observation.current_index, :]
            global_context = hidden.mean(dim=1)
            map_summary = self.model.map_encoder(patch).mean(dim=1)
            gain = (self.model.map_gain
                    if self.model.map_fusion != 'none' else 0.)
            context = torch.cat((
                current + gain * map_summary,
                global_context + gain * map_summary), dim=-1)
            return float(self.model.value_head(context).squeeze().cpu())

    def update_rollout(self, buffer):
        if not self.training:
            raise RuntimeError('evaluation cannot update')
        if not buffer.ready(self.config.rollout_size,
                            self.config.minimum_decisions):
            raise ValueError('rollout does not meet configured PPO-v3 gate')
        samples = buffer.transitions
        digest = self.audit_state()['model_parameter_sha256']
        for transition in samples:
            transition.validate()
            if transition.policy_hash != digest:
                raise ValueError('stale on-policy data')
            observation_tensors_v3(
                transition.observation, self.device, self.config)
        advantages, returns = gae(
            samples, self.config.gamma, self.config.gae_lambda)
        raw_mean, raw_std = float(advantages.mean()), float(advantages.std())
        normalized = (advantages - raw_mean) / (raw_std + 1e-8)
        logs = []
        self.last_epoch_orders = []
        for _ in range(self.config.ppo_epochs):
            order = self.rng.permutation(len(samples))
            self.last_epoch_orders.append(order.tolist())
            for start in range(0, len(samples), self.config.minibatch_size):
                indices = order[start:start + self.config.minibatch_size]
                self.optimizer.zero_grad()
                values = []
                for index in indices:
                    transition = samples[index]
                    node, adjacency, candidates, paths, patch = \
                        observation_tensors_v3(
                            transition.observation, self.device, self.config)
                    logits, value = self.model(
                        node, adjacency,
                        transition.observation.current_index,
                        candidates, paths, patch)
                    distribution = torch.distributions.Categorical(logits=logits)
                    new_log = distribution.log_prob(torch.tensor(
                        transition.action_position, device=self.device))
                    old_log = torch.tensor(
                        transition.old_log_probability, device=self.device)
                    policy_loss, ratio = clipped_policy_loss(
                        new_log, old_log,
                        torch.tensor(normalized[index], device=self.device),
                        self.config.clip_coef)
                    value_loss = 0.5 * (value - float(returns[index])).pow(2)
                    entropy = distribution.entropy()
                    loss = (policy_loss + self.config.value_coef * value_loss
                            - self.config.entropy_coef * entropy)
                    if not torch.isfinite(loss):
                        raise ValueError('nonfinite PPO-v3 loss')
                    (loss / len(indices)).backward()
                    logratio = new_log - old_log
                    values.append([float(item.detach().cpu()) for item in (
                        policy_loss, value_loss, entropy,
                        (ratio - 1) - logratio,
                        ((ratio - 1).abs() > self.config.clip_coef).float(),
                        loss)])
                norm = torch.nn.utils.clip_grad_norm_(
                    self.model.parameters(), self.config.max_grad_norm)
                if not torch.isfinite(norm):
                    raise ValueError('nonfinite PPO-v3 gradient')
                self.optimizer.step()
                self.update_count += 1
                logs.append(list(np.mean(values, axis=0)) + [float(norm)])
        mean = np.mean(logs, axis=0)
        old_values = np.asarray([transition.value for transition in samples])
        variance = float(np.var(returns))
        explained = (None if variance <= 1e-12 else
                     float(1 - np.var(returns - old_values) / variance))
        self.rollout_update_count += 1
        result = dict(zip((
            'policy_loss', 'value_loss', 'entropy', 'approx_kl',
            'clip_fraction', 'total_loss', 'grad_norm'), map(float, mean)))
        result.update(
            explained_variance=explained,
            learning_rate=self.config.learning_rate,
            rollout_return_mean=float(returns.mean()),
            advantage_mean=raw_mean,
            advantage_std=raw_std,
            transitions=len(samples),
            decision_transitions=buffer.decision_count,
            optimizer_updates=self.update_count,
            rollout_updates=self.rollout_update_count)
        buffer.transitions.clear()
        return result
