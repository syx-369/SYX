#!/usr/bin/env python3
"""PPO-v2 路径特征、mask、变长图和 checkpoint 版本门禁。"""

import dataclasses
import tempfile
import unittest

try:
    import torch
    from terrain_graph.drl_model import GraphPointerActorCritic
    from terrain_graph.drl_model_v2 import PathAwareGraphPointerActorCritic
    from terrain_graph.drl_observation import (
        ObservationConfig, PolicyEdge, PolicyNode, build_observation)
    from terrain_graph.ppo_training import PPOConfig, PPOTrainer
    from terrain_graph.ppo_training_v2 import (
        PPOV2Config, PPOV2Trainer, observation_tensors_v2)
except ImportError:
    torch = None


def graph(k=2):
    nodes = [PolicyNode(0, 0, 0, 0, .1, True)]
    nodes += [PolicyNode(i, float(i), 0, .8, .2, False)
              for i in range(1, k + 1)]
    edges = [PolicyEdge(0, i, float(i), .1 * i, .1 * i, True)
             for i in range(1, k + 1)]
    return build_observation(nodes, edges, (0, 0), ObservationConfig())


@unittest.skipIf(torch is None, 'requires PTV3 Torch')
class PPOV2Tests(unittest.TestCase):
    def setUp(self):
        torch.set_num_threads(1)
        torch.manual_seed(4777)
        self.config = PPOV2Config()
        self.trainer = PPOV2Trainer(
            PathAwareGraphPointerActorCritic(5), self.config)

    def test_alignment_k1_k2_and_variable_graph(self):
        for k in (1, 2, 5):
            observation = graph(k)
            _, _, indices, paths = observation_tensors_v2(
                observation, 'cpu', self.config)
            self.assertEqual(paths.shape, (k, 4))
            self.assertEqual(indices.tolist(),
                             [candidate.node_index
                              for candidate in observation.candidates])
            action = self.trainer.select_action(observation)
            self.assertIn(action.node_id, range(1, k + 1))
        broken = dataclasses.replace(
            graph(2), candidates=(dataclasses.replace(
                graph(2).candidates[0], node_index=999),) +
                graph(2).candidates[1:])
        with self.assertRaises(ValueError):
            observation_tensors_v2(broken, 'cpu', self.config)

    def test_mask_never_exposes_illegal_node(self):
        observation = graph(5)
        for _ in range(1000):
            action = self.trainer.select_action(observation)
            self.assertIn(action.node_id,
                          [candidate.node_id
                           for candidate in observation.candidates])
            self.assertEqual(len(action.probabilities), 5)

    def test_v1_checkpoint_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            path = directory + '/v1.pt'
            PPOTrainer(GraphPointerActorCritic(5), PPOConfig()).save(path)
            with self.assertRaisesRegex(ValueError, 'not a PPO-v2 checkpoint'):
                self.trainer.load(path)

    def test_no_terrain_zeroes_node_and_path_risk_only(self):
        observation = graph(2)
        hidden = PPOV2Config(use_terrain_features=False)
        features, _, _, paths = observation_tensors_v2(
            observation, 'cpu', hidden)
        self.assertTrue(torch.all(features[:, 4] == 0))
        self.assertTrue(torch.all(paths[:, 1:] == 0))
        self.assertTrue(torch.all(paths[:, 0] > 0))


if __name__ == '__main__':
    unittest.main()
