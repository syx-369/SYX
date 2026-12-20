"""变长图的冻结 rollout；局部索引永远属于它自己的观测。"""
from dataclasses import asdict, dataclass
from copy import deepcopy
from typing import Optional
import numpy as np
from terrain_graph.drl_observation import GraphObservation, ActionCandidate


def observation_from_dict(data):
    if data is None:
        return None
    d = dict(data)
    d.pop('action_mask', None)
    d['candidates'] = tuple(ActionCandidate(**dict(c, path_node_ids=tuple(c['path_node_ids'])))
                            for c in d['candidates'])
    for key in ('node_ids', 'candidate_indices', 'feature_names'):
        d[key] = tuple(d[key])
    for key in ('node_features', 'adjacency'):
        d[key] = tuple(tuple(row) for row in d[key])
    if d.get('map_patch') is not None:
        d['map_patch'] = tuple(tuple(tuple(row) for row in channel)
                               for channel in d['map_patch'])
    return GraphObservation(**d)


@dataclass(frozen=True)
class RolloutTransition:
    observation: GraphObservation
    node_id: int
    local_index: int
    action_position: int
    old_log_probability: float
    value: float
    reward: float
    done: bool
    terminated: bool
    next_observation: Optional[GraphObservation]
    next_value: float
    outcome: str
    path_risk: float
    known_area_gain: float
    policy_hash: str
    episode_id: str

    def validate(self):
        o = self.observation
        if not 0 <= self.action_position < len(o.candidate_indices):
            raise ValueError('action position outside frozen candidates')
        if not (0 <= self.local_index < len(o.node_ids)):
            raise ValueError('action index outside frozen graph')
        if o.node_ids[self.local_index] != self.node_id:
            raise ValueError('stable node ID/local index mismatch')
        if (self.local_index not in o.candidate_indices or
                o.candidate_indices[self.action_position] != self.local_index or
                o.candidates[self.action_position].node_id != self.node_id):
            raise ValueError('illegal frozen action')
        if self.terminated and not self.done:
            raise ValueError('termination must end episode')
        if not np.isfinite([self.old_log_probability, self.value, self.reward,
                            self.next_value, self.path_risk, self.known_area_gain]).all():
            raise ValueError('nonfinite rollout')

    def to_dict(self):
        d = asdict(self)
        d['observation']['action_mask'] = self.observation.action_mask
        if self.observation.map_patch is None:
            d['observation'].pop('map_patch', None)
        if self.next_observation is not None:
            d['next_observation']['action_mask'] = self.next_observation.action_mask
            if self.next_observation.map_patch is None:
                d['next_observation'].pop('map_patch', None)
        return d

    @classmethod
    def from_dict(cls, data):
        d = deepcopy(data)
        for key in ('observation', 'next_observation'):
            d[key] = observation_from_dict(d[key])
        t = cls(**d)
        t.validate()
        return t


def gae(transitions, gamma=0.99, gae_lambda=0.95):
    """截断可 bootstrap，但 GAE 不跨 episode；真实终止不 bootstrap。"""
    advantages = np.zeros(len(transitions), dtype=np.float32)
    tail = 0.0
    for i in reversed(range(len(transitions))):
        t = transitions[i]
        next_value = 0.0 if t.terminated else t.next_value
        delta = t.reward + gamma * next_value - t.value
        continuation = (not t.done and i + 1 < len(transitions) and
                        transitions[i+1].episode_id == t.episode_id)
        tail = delta + gamma * gae_lambda * tail * continuation
        advantages[i] = tail
    return advantages, advantages + np.asarray([t.value for t in transitions], dtype=np.float32)


class RolloutBuffer:
    def __init__(self):
        self.transitions = []

    def add(self, transition):
        transition.validate()
        if self.transitions and transition.policy_hash != self.transitions[0].policy_hash:
            raise ValueError('mixed policy versions in on-policy rollout')
        self.transitions.append(deepcopy(transition))

    @property
    def decision_count(self):
        return sum(len(t.observation.candidates) >= 2 for t in self.transitions)

    def ready(self, rollout_size=64, minimum_decisions=32):
        return len(self.transitions) >= rollout_size and self.decision_count >= minimum_decisions
