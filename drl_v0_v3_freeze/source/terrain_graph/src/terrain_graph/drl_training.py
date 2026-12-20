"""Terrain-Graph-DRL-v0 的单步 advantage actor-critic 与 checkpoint。"""

from dataclasses import dataclass
import os
import hashlib
import random
from typing import Optional

import numpy as np
import torch

from terrain_graph.drl_model import GraphPointerActorCritic
from terrain_graph.drl_observation import GraphObservation


@dataclass(frozen=True)
class TrainerConfig:
    learning_rate: float = 3e-4
    gamma: float = 0.99
    value_coef: float = 0.5
    entropy_coef: float = 0.01
    max_grad_norm: float = 1.0
    updates_per_transition: int = 8
    seed: int = 4777


@dataclass
class PendingPolicyAction:
    node_id: int
    action_position: int
    log_probability: torch.Tensor
    entropy: torch.Tensor
    value: torch.Tensor
    probability: float
    observation: GraphObservation
    probabilities: tuple


def observation_tensors(observation: GraphObservation, device):
    features = torch.tensor(
        observation.node_features, dtype=torch.float32, device=device)
    adjacency = torch.tensor(
        observation.adjacency, dtype=torch.bool, device=device)
    candidates = torch.tensor(
        observation.candidate_indices, dtype=torch.long, device=device)
    return features, adjacency, candidates


class A2CTrainer:
    def __init__(self, model: GraphPointerActorCritic,
                 config: TrainerConfig, device='cpu', training=True):
        self.model = model
        self.config = config
        self.device = torch.device(device)
        self.training = bool(training)
        random.seed(config.seed)
        np.random.seed(config.seed)
        torch.manual_seed(config.seed)
        if torch.cuda.is_available():
            torch.cuda.manual_seed_all(config.seed)
        self.model.to(self.device)
        self.optimizer = torch.optim.Adam(
            self.model.parameters(), lr=config.learning_rate)
        self.update_count = 0

    def select_action(self, observation: GraphObservation,
                      deterministic: bool = False) -> PendingPolicyAction:
        features, adjacency, candidates = observation_tensors(
            observation, self.device)
        context = torch.enable_grad() if self.training else torch.no_grad()
        with context:
            logits, value = self.model(
                features, adjacency, observation.current_index, candidates)
            distribution = torch.distributions.Categorical(logits=logits)
            if deterministic:
                action_position = int(torch.argmax(logits).item())
                action_tensor = torch.tensor(action_position, device=self.device)
            else:
                action_tensor = distribution.sample()
                action_position = int(action_tensor.item())
            log_probability = distribution.log_prob(action_tensor)
            entropy = distribution.entropy()
            probability = float(distribution.probs[action_position].detach().cpu())
        candidate = observation.candidates[action_position]
        return PendingPolicyAction(
            node_id=candidate.node_id, action_position=action_position,
            log_probability=log_probability, entropy=entropy, value=value,
            probability=probability, observation=observation,
            probabilities=tuple(distribution.probs.detach().cpu().tolist()))

    def state_value(self, observation: Optional[GraphObservation]) -> float:
        if observation is None or not observation.candidates:
            return 0.0
        features, adjacency, candidates = observation_tensors(
            observation, self.device)
        with torch.no_grad():
            _, value = self.model(
                features, adjacency, observation.current_index, candidates)
        return float(value.cpu())

    def update(self, pending: PendingPolicyAction, reward: float,
               next_observation: Optional[GraphObservation], done: bool):
        if not self.training:
            return {'policy_loss': 0.0, 'value_loss': 0.0,
                    'entropy': float(pending.entropy.detach().cpu()),
                    'advantage': 0.0, 'grad_norm': 0.0,
                    'critic_value': float(pending.value.detach().cpu()),
                    'total_loss': 0.0, 'update_epochs': 0}
        next_value = 0.0 if done else self.state_value(next_observation)
        target = torch.tensor(reward + self.config.gamma * next_value,
                              dtype=torch.float32, device=self.device)
        metrics = []
        update_epochs = max(1, int(self.config.updates_per_transition))
        features, adjacency, candidates = observation_tensors(
            pending.observation, self.device)
        for _ in range(update_epochs):
            logits, value = self.model(
                features, adjacency, pending.observation.current_index,
                candidates)
            distribution = torch.distributions.Categorical(logits=logits)
            action_tensor = torch.tensor(
                pending.action_position, dtype=torch.long, device=self.device)
            log_probability = distribution.log_prob(action_tensor)
            entropy = distribution.entropy()
            advantage = target - value
            policy_loss = -log_probability * advantage.detach()
            value_loss = advantage.pow(2)
            loss = (policy_loss + self.config.value_coef * value_loss -
                    self.config.entropy_coef * entropy)
            self.optimizer.zero_grad()
            loss.backward()
            grad_norm = torch.nn.utils.clip_grad_norm_(
                self.model.parameters(), self.config.max_grad_norm)
            self.optimizer.step()
            self.update_count += 1
            metrics.append((policy_loss, value_loss, entropy,
                            advantage, grad_norm))
        policy_loss, value_loss, entropy, advantage, grad_norm = metrics[-1]
        return {
            'policy_loss': float(policy_loss.detach().cpu()),
            'value_loss': float(value_loss.detach().cpu()),
            'entropy': float(pending.entropy.detach().cpu()),
            'advantage': float(advantage.detach().cpu()),
            'grad_norm': float(grad_norm.detach().cpu()),
            'update_epochs': update_epochs,
            'critic_value': float(value.detach().cpu()),
            'total_loss': float(loss.detach().cpu()),
        }

    def audit_state(self):
        digest = hashlib.sha256()
        for name, value in sorted(self.model.state_dict().items()):
            digest.update(name.encode())
            digest.update(value.detach().cpu().contiguous().numpy().tobytes())
        steps = [int(s['step']) for s in self.optimizer.state.values()
                 if 'step' in s]
        return {'model_parameter_sha256': digest.hexdigest(),
                'checkpoint_update_count': self.update_count,
                'optimizer_update_count': max(steps, default=0)}

    def save(self, path: str, metadata=None):
        if not path:
            return
        directory = os.path.dirname(path)
        if directory:
            os.makedirs(directory, exist_ok=True)
        temporary = path + '.tmp'
        torch.save({
            'model_state': self.model.state_dict(),
            'optimizer_state': self.optimizer.state_dict(),
            'update_count': self.update_count,
            'trainer_config': self.config.__dict__,
            'node_dim': self.model.node_dim,
            'embedding_dim': self.model.embedding_dim,
            'metadata': metadata or {},
        }, temporary)
        os.replace(temporary, path)

    def load(self, path: str, load_optimizer=True):
        checkpoint = torch.load(path, map_location=self.device)
        if int(checkpoint.get('node_dim', self.model.node_dim)) != self.model.node_dim:
            raise ValueError('checkpoint node_dim does not match policy mode')
        self.model.load_state_dict(checkpoint['model_state'])
        if load_optimizer and 'optimizer_state' in checkpoint:
            self.optimizer.load_state_dict(checkpoint['optimizer_state'])
        self.update_count = int(checkpoint.get('update_count', 0))
        return checkpoint.get('metadata', {})
