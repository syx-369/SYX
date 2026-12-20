#!/usr/bin/env python3

import tempfile
import unittest

try:
    import torch
except ImportError:  # 系统 ROS Python 没有 torch；独立 PTV3 测试会执行本文件。
    torch = None

if torch is not None:
    from terrain_graph.drl_model import GraphPointerActorCritic
    from terrain_graph.drl_observation import GraphObservation, ActionCandidate
    from terrain_graph.drl_training import A2CTrainer, TrainerConfig


@unittest.skipIf(torch is None, 'PyTorch is tested in the PTV3 training environment')
class ModelTest(unittest.TestCase):
    def observation(self):
        candidate1 = ActionCandidate(20, 1, 2, 0, 0.8, 0.1,
                                     2, 0.1, 0.1, 0.2, (10, 20))
        candidate2 = ActionCandidate(30, 2, 0, 2, 0.7, 0.2,
                                     2, 0.2, 0.2, 0.4, (10, 30))
        return GraphObservation(
            node_ids=(10, 20, 30),
            node_features=((0, 0, 0, 1, 0),
                           (0.1, 0, 0.8, 0, 0.1),
                           (0, 0.1, 0.7, 0, 0.2)),
            adjacency=((True, True, True),
                       (True, True, False),
                       (True, False, True)),
            current_index=0, candidate_indices=(1, 2),
            candidates=(candidate1, candidate2),
            feature_names=('relative_x', 'relative_y', 'frontier_utility',
                           'visited', 'terrain_risk'))

    def test_forward_and_checkpoint(self):
        torch.manual_seed(7)
        model = GraphPointerActorCritic(5, embedding_dim=32,
                                        num_heads=4, num_layers=2)
        trainer = A2CTrainer(
            model, TrainerConfig(seed=7, updates_per_transition=3),
            training=True)
        observation = self.observation()
        pending = trainer.select_action(observation)
        metrics = trainer.update(pending, 1.0, observation, False)
        self.assertIn(pending.node_id, (20, 30))
        self.assertGreaterEqual(pending.probability, 0.0)
        self.assertEqual(trainer.update_count, 3)
        self.assertTrue(all(torch.isfinite(parameter).all()
                            for parameter in model.parameters()))
        self.assertIn('policy_loss', metrics)
        with tempfile.TemporaryDirectory() as directory:
            path = directory + '/checkpoint.pt'
            trainer.save(path, {'case': 'unit'})
            restored = A2CTrainer(
                GraphPointerActorCritic(5, embedding_dim=32,
                                         num_heads=4, num_layers=2),
                TrainerConfig(seed=7, updates_per_transition=3), training=False)
            metadata = restored.load(path, load_optimizer=False)
            self.assertEqual(metadata['case'], 'unit')
            self.assertEqual(restored.update_count, 3)

    def test_masked_nodes_never_receive_action_logits(self):
        observation = self.observation()
        trainer = A2CTrainer(
            GraphPointerActorCritic(5, embedding_dim=32,
                                     num_heads=4, num_layers=2),
            TrainerConfig(seed=11, updates_per_transition=1), training=False)
        for _ in range(20):
            pending = trainer.select_action(observation, deterministic=False)
            self.assertIn(pending.node_id, (20, 30))
            self.assertNotEqual(pending.node_id, 10)

    def test_evaluation_does_not_update_parameters_or_optimizer(self):
        trainer = A2CTrainer(
            GraphPointerActorCritic(5, embedding_dim=32, num_heads=4,
                                     num_layers=2),
            TrainerConfig(seed=11), training=False)
        before = trainer.audit_state()
        pending = trainer.select_action(self.observation(), deterministic=True)
        self.assertFalse(pending.value.requires_grad)
        self.assertEqual(pending.probability, max(pending.probabilities))
        metrics = trainer.update(pending, 100, self.observation(), False)
        self.assertEqual(metrics['update_epochs'], 0)
        self.assertEqual(before, trainer.audit_state())


if __name__ == '__main__':
    unittest.main()
