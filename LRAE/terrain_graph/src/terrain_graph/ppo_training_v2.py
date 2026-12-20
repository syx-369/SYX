"""显式路径特征的 Terrain-Graph-PPO-v2 trainer 与版本隔离 checkpoint。"""

from dataclasses import dataclass
import os

import numpy as np
import torch

from terrain_graph.drl_training import PendingPolicyAction
from terrain_graph.ppo_buffer import gae
from terrain_graph.ppo_training import PPOConfig, PPOTrainer, clipped_policy_loss


@dataclass(frozen=True)
class PPOV2Config(PPOConfig):
    path_distance_scale: float = 40.0
    path_integrated_risk_scale: float = 40.0
    use_terrain_features: bool = True


def observation_tensors_v2(observation, device, config):
    features = torch.tensor(
        observation.node_features, dtype=torch.float32, device=device)
    adjacency = torch.tensor(
        observation.adjacency, dtype=torch.bool, device=device)
    candidates = torch.tensor(
        observation.candidate_indices, dtype=torch.long, device=device)
    rows = []
    if len(observation.candidates) != len(observation.candidate_indices):
        raise ValueError('candidate metadata/index count mismatch')
    for candidate, index in zip(
            observation.candidates, observation.candidate_indices):
        if candidate.node_index != index:
            raise ValueError('candidate path features are not aligned with node index')
        rows.append((
            min(1.0, max(0.0, candidate.path_distance /
                         config.path_distance_scale)),
            min(1.0, max(0.0, candidate.path_mean_risk)),
            min(1.0, max(0.0, candidate.path_max_risk)),
            min(1.0, max(0.0, candidate.path_integrated_risk /
                         config.path_integrated_risk_scale)),
        ))
    path_features = torch.tensor(rows, dtype=torch.float32, device=device)
    if not config.use_terrain_features:
        if features.shape[1] >= 5:
            features = features.clone()
            features[:, 4] = 0.0
        if path_features.numel():
            path_features = path_features.clone()
            path_features[:, 1:] = 0.0
    return features, adjacency, candidates, path_features


class PPOV2Trainer(PPOTrainer):
    checkpoint_version = 'Terrain-Graph-PPO-v2'

    def __init__(self, model, config=PPOV2Config(), device='cpu', training=True):
        super().__init__(model, config, device, training)

    def select_action(self, observation, deterministic=False):
        features, adjacency, candidates, paths = observation_tensors_v2(
            observation, self.device, self.config)
        with torch.no_grad():
            logits, value = self.model(
                features, adjacency, observation.current_index, candidates,
                paths)
            distribution = torch.distributions.Categorical(logits=logits)
            if deterministic:
                action_position = int(torch.argmax(logits).item())
                action_tensor = torch.tensor(action_position, device=self.device)
            else:
                action_tensor = distribution.sample()
                action_position = int(action_tensor.item())
            log_probability = distribution.log_prob(action_tensor)
            probability = float(
                distribution.probs[action_position].detach().cpu())
        candidate = observation.candidates[action_position]
        return PendingPolicyAction(
            node_id=candidate.node_id, action_position=action_position,
            log_probability=log_probability,
            entropy=distribution.entropy(), value=value,
            probability=probability, observation=observation,
            probabilities=tuple(distribution.probs.detach().cpu().tolist()))

    def state_value(self, observation):
        if observation is None or observation.current_index < 0:
            return 0.0
        features, adjacency, _, _ = observation_tensors_v2(
            observation, self.device, self.config)
        with torch.no_grad():
            hidden = self.model.encode_graph(
                features.unsqueeze(0), adjacency.unsqueeze(0))
            context = torch.cat((
                hidden[:, observation.current_index], hidden.mean(1)), -1)
            return float(self.model.value_head(context).squeeze().cpu())

    def update_rollout(self, buffer):
        if not self.training:
            raise RuntimeError('evaluation cannot update')
        if not buffer.ready(self.config.rollout_size,
                            self.config.minimum_decisions):
            raise ValueError('rollout does not meet configured PPO-v2 gate')
        samples = buffer.transitions
        path_before = torch.cat([
            parameter.detach().flatten().cpu()
            for parameter in self.model.path_encoder.parameters()])
        digest = self.audit_state()['model_parameter_sha256']
        for transition in samples:
            transition.validate()
            if transition.policy_hash != digest:
                raise ValueError('stale on-policy data')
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
                    features, adjacency, candidates, paths = \
                        observation_tensors_v2(
                            transition.observation, self.device, self.config)
                    logits, value = self.model(
                        features, adjacency,
                        transition.observation.current_index, candidates,
                        paths)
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
                        raise ValueError('nonfinite PPO-v2 loss')
                    (loss / len(indices)).backward()
                    logratio = new_log - old_log
                    values.append([float(item.detach().cpu()) for item in (
                        policy_loss, value_loss, entropy, (ratio - 1) - logratio,
                        ((ratio - 1).abs() > self.config.clip_coef).float(),
                        loss)])
                norm = torch.nn.utils.clip_grad_norm_(
                    self.model.parameters(), self.config.max_grad_norm)
                if not torch.isfinite(norm):
                    raise ValueError('nonfinite PPO-v2 gradient')
                self.optimizer.step()
                self.update_count += 1
                logs.append(list(np.mean(values, axis=0)) + [float(norm)])
        mean = np.mean(logs, axis=0)
        path_after = torch.cat([
            parameter.detach().flatten().cpu()
            for parameter in self.model.path_encoder.parameters()])
        path_delta = float(torch.linalg.vector_norm(
            path_after - path_before))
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
            advantage_mean=raw_mean, advantage_std=raw_std,
            transitions=len(samples), decision_transitions=buffer.decision_count,
            optimizer_updates=self.update_count,
            rollout_updates=self.rollout_update_count,
            path_encoder_parameter_delta_l2=path_delta)
        buffer.transitions.clear()
        return result

    def save(self, path, metadata=None):
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        torch.save(dict(
            version=self.checkpoint_version,
            model_state=self.model.state_dict(),
            optimizer_state=self.optimizer.state_dict(),
            update_count=self.update_count,
            rollout_update_count=self.rollout_update_count,
            config=self.config.__dict__, rng=self.rng.get_state(),
            torch_rng=torch.get_rng_state(), metadata=metadata or {}),
            path + '.tmp')
        os.replace(path + '.tmp', path)

    def load(self, path, load_optimizer=True):
        state = torch.load(path, map_location=self.device)
        if state.get('version') != self.checkpoint_version:
            label = self.checkpoint_version.replace('Terrain-Graph-', '')
            raise ValueError('not a {} checkpoint'.format(label))
        self.model.load_state_dict(state['model_state'])
        self.update_count = state['update_count']
        self.rollout_update_count = state['rollout_update_count']
        if load_optimizer:
            self.optimizer.load_state_dict(state['optimizer_state'])
            self.rng.set_state(state['rng'])
            torch.set_rng_state(state['torch_rng'].cpu())
        return state['metadata']
