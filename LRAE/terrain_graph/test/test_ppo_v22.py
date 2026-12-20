#!/usr/bin/env python3
"""PPO-v2.2 显式路径代价、版本隔离和兼容导入门禁。"""

import dataclasses
import tempfile
import unittest

try:
    import torch
    from terrain_graph.drl_model_v2 import PathAwareGraphPointerActorCritic
    from terrain_graph.drl_model_v22 import (
        PathCostAwareGraphPointerActorCritic)
    from terrain_graph.drl_observation import (
        ObservationConfig, PolicyEdge, PolicyNode, build_observation)
    from terrain_graph.ppo_training_v2 import (
        PPOV2Config, observation_tensors_v2)
    from terrain_graph.ppo_training_v21 import PPOV21Trainer
    from terrain_graph.ppo_training_v22 import PPOV22Trainer
except ImportError:
    torch = None


def risk_pair():
    nodes = (
        PolicyNode(0, 0, 0, 0, .1, True),
        PolicyNode(1, 1, 0, .8, .2, False),
        PolicyNode(2, 0, 1, .8, .2, False))
    edges = (
        PolicyEdge(0, 1, 1., .1, .1, True),
        PolicyEdge(0, 2, 1., .8, .8, True))
    return build_observation(nodes, edges, (0, 0), ObservationConfig())


def swap_risk(observation):
    donors = tuple(reversed(observation.candidates))
    return dataclasses.replace(observation, candidates=tuple(
        dataclasses.replace(
            target, path_mean_risk=donor.path_mean_risk,
            path_max_risk=donor.path_max_risk,
            path_integrated_risk=donor.path_integrated_risk)
        for target, donor in zip(observation.candidates, donors)))


@unittest.skipIf(torch is None, 'requires PTV3 Torch')
class PPOV22Tests(unittest.TestCase):
    def setUp(self):
        torch.set_num_threads(1)
        torch.manual_seed(4777)

    def model(self, strength=.25):
        model = PathCostAwareGraphPointerActorCritic(
            5, path_cost_strength=strength)
        for parameter in model.parameters():
            parameter.data.zero_()
        return model

    def logits(self, model, observation):
        features, adjacency, candidates, paths = observation_tensors_v2(
            observation, 'cpu', PPOV2Config())
        return model(features, adjacency, observation.current_index,
                     candidates, paths)[0]

    def test_path_risk_swap_changes_ranking(self):
        observation = risk_pair()
        model = self.model(.25)
        original = self.logits(model, observation)
        swapped = self.logits(model, swap_risk(observation))
        self.assertEqual(int(original.argmax()), 0)
        self.assertEqual(int(swapped.argmax()), 1)
        self.assertGreater(float((original - swapped).abs().max()), .1)

    def test_zero_strength_preserves_equal_pointer_logits(self):
        logits = self.logits(self.model(0.), risk_pair())
        self.assertTrue(torch.allclose(logits, torch.zeros_like(logits)))

    def test_v21_import_and_checkpoint_isolation(self):
        with tempfile.TemporaryDirectory() as directory:
            v21_model = PathAwareGraphPointerActorCritic(5)
            v22_model = PathCostAwareGraphPointerActorCritic(5)
            report = v22_model.load_v21_model(v21_model.state_dict())
            self.assertEqual(
                set(report['missing']),
                {'path_cost_strength', 'path_cost_weights'})
            v21 = PPOV21Trainer(v21_model, PPOV2Config())
            v22 = PPOV22Trainer(v22_model, PPOV2Config())
            v21_path, v22_path = directory + '/v21.pt', directory + '/v22.pt'
            v21.save(v21_path)
            v22.save(v22_path)
            with self.assertRaisesRegex(ValueError, 'not a PPO-v2.2'):
                v22.load(v21_path)
            with self.assertRaisesRegex(ValueError, 'not a PPO-v2.1'):
                v21.load(v22_path)


if __name__ == '__main__':
    unittest.main()
