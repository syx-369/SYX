"""PPO-v3 在线地图、掩码自监督、融合与版本隔离离线门禁。"""

import dataclasses
import tempfile
import unittest

import torch

from terrain_graph.core import TerrainGrid
from terrain_graph.drl_observation import PolicyEdge, PolicyNode
from terrain_graph.drl_model_v3 import (
    MapPathCrossAttentionActorCriticV3, TerrainMapPretrainerV3)
from terrain_graph.goal_ppo import goal_observation
from terrain_graph.goal_ppo_training import make_goal_ppo_trainer
from terrain_graph.goal_ppo_training_v3 import make_goal_ppo_v3_trainer
from terrain_graph.map_v3 import crop_terrain_patch, with_map_patch
from terrain_graph.ppo_buffer import RolloutTransition
from terrain_graph.ppo_training_v3 import observation_tensors_v3


def sample_grid():
    data = [10] * (32 * 32)
    data[4 + 32 * 4] = -1
    data[5 + 32 * 5] = 100
    return TerrainGrid(-8., -8., .5, 32, 32, data)


def sample_observation():
    nodes = (
        PolicyNode(0, 0., 0., 0., .1, True),
        PolicyNode(1, 2., 0., .8, .1, False),
        PolicyNode(2, 0., 2., .8, .2, False),
        PolicyNode(3, 4., 0., 0., .1, False))
    edges = (
        PolicyEdge(0, 1, 2., .1, .1, True),
        PolicyEdge(0, 2, 2., .2, .2, True),
        PolicyEdge(1, 3, 2., .1, .1, True))
    graph = goal_observation(nodes, edges, (0., 0.), (10., 10.))
    return with_map_patch(graph, sample_grid(), (0., 0.))


class PPOV3Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        torch.set_num_threads(1)

    def test_online_map_channels_do_not_reveal_unknown(self):
        patch = crop_terrain_patch(sample_grid(), (0., 0.))
        self.assertEqual(len(patch), 3)
        self.assertEqual(len(patch[0]), 32)
        self.assertEqual(patch[0][4][4], 0.)
        self.assertEqual(patch[1][4][4], 0.)
        self.assertEqual(patch[2][4][4], 0.)
        self.assertEqual(patch[0][5][5], 1.)
        self.assertEqual(patch[1][5][5], 0.)
        self.assertEqual(patch[2][5][5], 1.)

    def test_model_mask_and_map_effect(self):
        observation = sample_observation()
        trainer = make_goal_ppo_v3_trainer(training=False)
        self.assertEqual(len(observation.candidate_indices), 2)
        self.assertEqual(len(observation.node_ids), 4)
        action = trainer.select_action(observation, deterministic=True)
        self.assertIn(action.node_id, (1, 2))
        self.assertAlmostEqual(sum(action.probabilities), 1., places=5)
        node, adj, candidates, paths, patch = observation_tensors_v3(
            observation, 'cpu', trainer.config)
        with torch.no_grad():
            original = trainer.model(
                node, adj, observation.current_index, candidates,
                paths, patch)[0]
            altered = patch.clone()
            altered[2, altered[0] == 1] = 0.95
            changed = trainer.model(
                node, adj, observation.current_index, candidates,
                paths, altered)[0]
        self.assertTrue(torch.isfinite(original).all())
        self.assertGreater(float((original - changed).abs().max()), 1e-8)

    def test_pretraining_only_uses_observed_targets(self):
        patch = torch.tensor(sample_observation().map_patch).unsqueeze(0)
        pretrainer = TerrainMapPretrainerV3()
        mask = torch.zeros((1, 64), dtype=torch.bool)
        mask[0, 27] = True
        loss = pretrainer.loss(patch, masked_patches=mask)
        self.assertTrue(torch.isfinite(loss))
        loss.backward()
        self.assertIsNotNone(pretrainer.map_encoder.patch_embed.weight.grad)
        missing = torch.zeros_like(patch)
        with self.assertRaisesRegex(ValueError, 'no observed'):
            pretrainer.loss(missing)

    def test_rollout_roundtrip_and_checkpoint_isolation(self):
        observation = sample_observation()
        trainer = make_goal_ppo_v3_trainer(training=False)
        action = trainer.select_action(observation, deterministic=True)
        candidate = observation.candidate_for_node(action.node_id)
        transition = RolloutTransition(
            observation=observation, node_id=action.node_id,
            local_index=candidate.node_index,
            action_position=action.action_position,
            old_log_probability=float(action.log_probability),
            value=float(action.value), reward=1., done=True,
            terminated=True, next_observation=None, next_value=0.,
            outcome='REACHED', path_risk=candidate.path_mean_risk,
            known_area_gain=0., policy_hash=trainer.audit_state()[
                'model_parameter_sha256'], episode_id='offline')
        restored = RolloutTransition.from_dict(transition.to_dict())
        self.assertEqual(restored.observation.map_patch,
                         observation.map_patch)
        with tempfile.TemporaryDirectory() as directory:
            old_path = directory + '/goal_v1.pt'
            new_path = directory + '/goal_v3.pt'
            make_goal_ppo_trainer().save(old_path)
            trainer.save(new_path)
            with self.assertRaisesRegex(ValueError, 'not a Goal-PPO-v3'):
                trainer.load(old_path)
            with self.assertRaisesRegex(ValueError, 'not a Goal-PPO-v1'):
                make_goal_ppo_trainer().load(new_path)


if __name__ == '__main__':
    unittest.main()
