"""复用原 Graph Actor 的标准 PPO；数学参考 CleanRL PPO，不复制其环境/网络。

https://github.com/vwxyzjn/cleanrl/blob/master/cleanrl/ppo.py
变长图逐条前向，mini-batch 的平均损失只执行一次 optimizer.step。
"""
from dataclasses import dataclass
import os
import numpy as np
import torch
from terrain_graph.drl_training import A2CTrainer, observation_tensors
from terrain_graph.ppo_buffer import gae


@dataclass(frozen=True)
class PPOConfig:
    learning_rate: float = 3e-4
    gamma: float = 0.99
    gae_lambda: float = 0.95
    clip_coef: float = 0.2
    entropy_coef: float = 0.01
    value_coef: float = 0.5
    max_grad_norm: float = 1.0
    ppo_epochs: int = 4
    minibatch_size: int = 8
    rollout_size: int = 64
    minimum_decisions: int = 32
    seed: int = 4777


def clipped_policy_loss(new_log, old_log, advantage, clip_coef):
    ratio = (new_log - old_log).exp()
    loss = torch.maximum(-advantage * ratio,
                         -advantage * ratio.clamp(1-clip_coef, 1+clip_coef)).mean()
    return loss, ratio


class PPOTrainer(A2CTrainer):
    """只复用采样、参数审计和张量适配；明确禁用 A2C 单样本更新。"""
    def __init__(self, model, config=PPOConfig(), device='cpu', training=True):
        super().__init__(model, config, device, training)
        self.rng = np.random.RandomState(config.seed)
        self.rollout_update_count = 0
        self.last_epoch_orders = []

    def select_action(self, observation, deterministic=False):
        with torch.no_grad():
            # 原 A2C select 会根据 training 开启梯度，采集阶段强制关闭。
            was_training = self.training
            self.training = False
            try:
                return super().select_action(observation, deterministic)
            finally:
                self.training = was_training

    def state_value(self, observation):
        if observation is None or observation.current_index < 0:
            return 0.0
        # critic 不依赖候选数量；K=0 时只计算 encode/context/value，网络不变。
        features, adjacency, _ = observation_tensors(observation, self.device)
        with torch.no_grad():
            hidden = self.model.encode_graph(features.unsqueeze(0), adjacency.unsqueeze(0))
            context = torch.cat((hidden[:, observation.current_index], hidden.mean(1)), -1)
            return float(self.model.value_head(context).squeeze().cpu())

    def update(self, *args, **kwargs):
        raise RuntimeError('PPO must update a complete rollout, never one transition')

    def update_rollout(self, buffer):
        if not self.training:
            raise RuntimeError('evaluation cannot update')
        if not buffer.ready(self.config.rollout_size, self.config.minimum_decisions):
            raise ValueError('rollout needs >=64 transitions and >=32 decisions under default protocol')
        samples = buffer.transitions
        digest = self.audit_state()['model_parameter_sha256']
        for t in samples:
            t.validate()
            if t.policy_hash != digest:
                raise ValueError('stale on-policy data')
        advantages, returns = gae(samples, self.config.gamma, self.config.gae_lambda)
        raw_mean, raw_std = float(advantages.mean()), float(advantages.std())
        normalized = (advantages - raw_mean) / (raw_std + 1e-8)
        logs = []
        self.last_epoch_orders = []
        for _ in range(self.config.ppo_epochs):
            order = self.rng.permutation(len(samples))
            self.last_epoch_orders.append(order.tolist())
            for start in range(0, len(samples), self.config.minibatch_size):
                indices = order[start:start+self.config.minibatch_size]
                self.optimizer.zero_grad()
                values = []
                for i in indices:
                    t = samples[i]
                    features, adjacency, candidates = observation_tensors(t.observation, self.device)
                    logits, value = self.model(features, adjacency, t.observation.current_index, candidates)
                    dist = torch.distributions.Categorical(logits=logits)
                    new_log = dist.log_prob(torch.tensor(t.action_position, device=self.device))
                    old_log = torch.tensor(t.old_log_probability, device=self.device)
                    pg, ratio = clipped_policy_loss(new_log, old_log,
                        torch.tensor(normalized[i], device=self.device), self.config.clip_coef)
                    value_loss = 0.5 * (value - float(returns[i])).pow(2)
                    entropy = dist.entropy()
                    loss = pg + self.config.value_coef * value_loss - self.config.entropy_coef * entropy
                    if not torch.isfinite(loss):
                        raise ValueError('nonfinite PPO loss')
                    (loss / len(indices)).backward()
                    logratio = new_log - old_log
                    values.append([float(x.detach().cpu()) for x in
                        (pg, value_loss, entropy, (ratio-1)-logratio,
                         ((ratio-1).abs() > self.config.clip_coef).float(), loss)])
                norm = torch.nn.utils.clip_grad_norm_(self.model.parameters(), self.config.max_grad_norm)
                if not torch.isfinite(norm):
                    raise ValueError('nonfinite PPO gradient')
                self.optimizer.step()
                self.update_count += 1
                logs.append(list(np.mean(values, axis=0)) + [float(norm)])
        mean = np.mean(logs, axis=0)
        old_values = np.asarray([t.value for t in samples])
        variance = float(np.var(returns))
        explained = None if variance <= 1e-12 else float(1-np.var(returns-old_values)/variance)
        self.rollout_update_count += 1
        result = dict(zip(('policy_loss','value_loss','entropy','approx_kl',
                           'clip_fraction','total_loss','grad_norm'), map(float, mean)))
        result.update(explained_variance=explained, learning_rate=self.config.learning_rate,
            rollout_return_mean=float(returns.mean()), advantage_mean=raw_mean,
            advantage_std=raw_std, transitions=len(samples), decision_transitions=buffer.decision_count,
            optimizer_updates=self.update_count, rollout_updates=self.rollout_update_count)
        buffer.transitions.clear()
        return result

    def save(self, path, metadata=None):
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        torch.save(dict(version='Terrain-Graph-PPO-v1', model_state=self.model.state_dict(),
            optimizer_state=self.optimizer.state_dict(), update_count=self.update_count,
            rollout_update_count=self.rollout_update_count, config=self.config.__dict__,
            rng=self.rng.get_state(), torch_rng=torch.get_rng_state(), metadata=metadata or {}), path+'.tmp')
        os.replace(path+'.tmp', path)

    def load(self, path, load_optimizer=True):
        state = torch.load(path, map_location=self.device)
        if state.get('version') != 'Terrain-Graph-PPO-v1':
            raise ValueError('not a PPO-v1 checkpoint')
        self.model.load_state_dict(state['model_state'])
        self.update_count = state['update_count']
        self.rollout_update_count = state['rollout_update_count']
        if load_optimizer:
            self.optimizer.load_state_dict(state['optimizer_state'])
            self.rng.set_state(state['rng'])
            torch.set_rng_state(state['torch_rng'].cpu())
        return state['metadata']
