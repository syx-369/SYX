#!/usr/bin/env python3
"""PPO-v2.1 一次性 bonus、terrain 权重和版本隔离门禁。"""

import tempfile
import unittest

try:
    import torch
    from terrain_graph.drl_environment import EpisodeConfig, RewardConfig
    from terrain_graph.drl_model_v2 import PathAwareGraphPointerActorCritic
    from terrain_graph.drl_observation import (
        ObservationConfig, PolicyEdge, PolicyNode)
    from terrain_graph.ppo_environment_v21 import PPOV21Environment
    from terrain_graph.ppo_training_v2 import PPOV2Config, PPOV2Trainer
    from terrain_graph.ppo_training_v21 import PPOV21Trainer
except ImportError:
    torch = None


def state():
    nodes = (
        PolicyNode(0, 0, 0, 0, .1, True),
        PolicyNode(1, 2, 0, .8, .25, False),
        PolicyNode(2, 4, 0, .8, .4, False))
    edges = (
        PolicyEdge(0, 1, 2., .25, .25, True),
        PolicyEdge(1, 2, 2., .4, .4, True))
    return nodes, edges


@unittest.skipIf(torch is None, 'requires PTV3 Torch')
class PPOV21Tests(unittest.TestCase):
    def environment(self):
        environment = PPOV21Environment(
            ObservationConfig(),
            RewardConfig(w_terrain=1., finish_bonus=5.),
            EpisodeConfig(16, 300., 20.))
        nodes, edges = state()
        environment.update_state(nodes, edges, (0, 0), 50., 0., 0.)
        environment.reset()
        return environment, nodes, edges

    def test_success_bonus_is_awarded_once_but_horizon_continues(self):
        environment, nodes, edges = self.environment()
        environment.begin_step(1)
        environment.update_state(nodes, edges, (2, 0), 75., 2., 10.)
        first = environment.complete_step('REACHED')
        self.assertEqual(first.info['reward_terms']['finish_term'], 5.)
        self.assertFalse(first.done)
        environment.begin_step(2)
        environment.update_state(nodes, edges, (4, 0), 80., 4., 20.)
        second = environment.complete_step('REACHED')
        self.assertEqual(second.info['reward_terms']['finish_term'], 0.)
        self.assertTrue(second.info['terminal']['success'])

    def test_terrain_weight_is_applied_at_one(self):
        environment, nodes, edges = self.environment()
        environment.begin_step(1)
        environment.update_state(nodes, edges, (2, 0), 50., 2., 10.)
        result = environment.complete_step('REACHED')
        # path risk .25 * travel 2 = .5，w_terrain=1，因此 terrain term=-.5。
        self.assertAlmostEqual(
            result.info['reward_terms']['terrain_term'], -.5)

    def test_v2_and_v21_checkpoints_are_mutually_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            v2 = PPOV2Trainer(
                PathAwareGraphPointerActorCritic(5), PPOV2Config())
            v21 = PPOV21Trainer(
                PathAwareGraphPointerActorCritic(5), PPOV2Config())
            v2_path, v21_path = directory + '/v2.pt', directory + '/v21.pt'
            v2.save(v2_path)
            v21.save(v21_path)
            with self.assertRaisesRegex(ValueError, 'not a PPO-v2.1'):
                v21.load(v2_path)
            with self.assertRaisesRegex(ValueError, 'not a PPO-v2 checkpoint'):
                v2.load(v21_path)


if __name__ == '__main__':
    unittest.main()
