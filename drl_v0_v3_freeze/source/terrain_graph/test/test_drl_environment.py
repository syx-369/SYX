#!/usr/bin/env python3

import unittest

from terrain_graph.drl_environment import (
    EpisodeConfig, RewardConfig, TerrainGraphRLEnvironment,
)
from terrain_graph.drl_observation import (
    ObservationConfig, PolicyEdge, PolicyNode, build_observation,
)


def node(node_id, x, y, utility, risk=0.1, visited=False):
    return PolicyNode(node_id, x, y, utility, risk, visited)


def edge(left, right, safe=True, risk=0.1):
    return PolicyEdge(left, right, 2.0, risk, risk, safe)


class ObservationTest(unittest.TestCase):
    def setUp(self):
        self.nodes = (
            node(30, 2.0, 0.0, 0.8),
            node(10, 0.0, 0.0, 0.0, visited=True),
            node(20, 0.0, 2.0, 0.7, risk=0.3),
            node(40, 4.0, 0.0, 0.9),
            node(50, 0.0, 4.0, 0.9, risk=0.95),
        )
        self.edges = (
            edge(10, 20), edge(10, 30), edge(30, 40, safe=False),
            edge(20, 50),
        )

    def test_stable_sort_normalization_and_mask(self):
        observation = build_observation(
            self.nodes, self.edges, (0.1, 0.0),
            ObservationConfig(coordinate_scale=10.0))
        self.assertEqual(observation.node_ids, (10, 20, 30, 40, 50))
        self.assertEqual(observation.current_index, 0)
        self.assertEqual(observation.feature_names, (
            'relative_x', 'relative_y', 'frontier_utility', 'visited',
            'terrain_risk'))
        # 20、30 可达且合法；40 的唯一边不安全，50 风险超过阈值。
        self.assertEqual([item.node_id for item in observation.candidates],
                         [20, 30])
        self.assertEqual(observation.action_mask,
                         (False, True, True, False, False))
        self.assertAlmostEqual(observation.node_features[2][0], 0.19)
        self.assertTrue(observation.adjacency[0][1])
        self.assertFalse(observation.adjacency[2][3])

    def test_graph_drl_ablation_removes_only_terrain_feature(self):
        observation = build_observation(
            self.nodes, self.edges, (0.0, 0.0),
            ObservationConfig(use_terrain_feature=False))
        self.assertEqual(len(observation.node_features[0]), 4)
        self.assertNotIn('terrain_risk', observation.feature_names)
        # 风险仍属于动作安全约束，消融仅隐藏输入特征。
        self.assertNotIn(50, [item.node_id for item in observation.candidates])

    def test_excluded_id_prevents_repeat(self):
        observation = build_observation(
            self.nodes, self.edges, (0.0, 0.0), ObservationConfig(),
            frozenset((20,)))
        self.assertEqual([item.node_id for item in observation.candidates], [30])


class EnvironmentTest(unittest.TestCase):
    def make_env(self):
        env = TerrainGraphRLEnvironment(
            ObservationConfig(),
            RewardConfig(exploration_gain_scale_m2=10.0,
                         w_exploration=1.0, w_travel=0.1,
                         w_terrain=0.5, failure_penalty=2.0,
                         finish_bonus=3.0),
            EpisodeConfig(max_steps=3, max_sim_time_s=100.0,
                          success_known_area_gain_m2=20.0))
        nodes = (node(1, 0, 0, 0, visited=True),
                 node(2, 2, 0, 0.8, risk=0.25),
                 node(3, 4, 0, 0.7, risk=0.4))
        edges = (edge(1, 2, risk=0.25), edge(2, 3, risk=0.4))
        env.update_state(nodes, edges, (0, 0), 50.0, 0.0, 10.0)
        env.reset()
        return env, nodes, edges

    def test_reward_uses_measured_area_and_distance(self):
        env, nodes, edges = self.make_env()
        env.begin_step(2)
        env.update_state(nodes, edges, (2, 0), 65.0, 3.0, 20.0)
        result = env.complete_step('REACHED')
        terms = result.info['reward_terms']
        # 15/10 - 0.1*3 - 0.5*(0.25*3) = 0.825
        self.assertAlmostEqual(result.reward, 0.825)
        self.assertAlmostEqual(terms['exploration_gain_positive_m2'], 15.0)
        self.assertFalse(result.done)

    def test_success_adds_bonus_and_terminates(self):
        env, nodes, edges = self.make_env()
        env.begin_step(2)
        env.update_state(nodes, edges, (2, 0), 75.0, 2.0, 20.0)
        result = env.complete_step('REACHED')
        self.assertTrue(result.done)
        self.assertTrue(result.info['terminal']['success'])
        self.assertGreaterEqual(result.reward, 3.0)

    def test_failure_penalty_and_no_repeat(self):
        env, nodes, edges = self.make_env()
        env.begin_step(2)
        env.update_state(nodes, edges, (0, 0), 50.0, 0.0, 15.0)
        result = env.complete_step('FAILED', 'local planner has no path')
        self.assertAlmostEqual(result.reward, -2.0)
        self.assertEqual(result.info['failure_count'], 1)
        self.assertNotIn(2, [item.node_id for item in result.observation.candidates])

    def test_visited_cancellation_is_not_execution_failure(self):
        env, nodes, edges = self.make_env()
        env.begin_step(2)
        env.update_state(nodes, edges, (1, 0), 55.0, 1.0, 15.0)
        result = env.complete_step('CANCELLED', 'target became visited')
        self.assertFalse(result.info['execution_failure'])
        self.assertEqual(result.info['failure_count'], 0)
        self.assertEqual(result.info['reward_terms']['failure_term'], 0.0)

    def test_transient_no_candidate_is_not_immediate_terminal(self):
        env, nodes, edges = self.make_env()
        env.begin_step(2)
        # 删除其余候选，模拟动作结束后图前端尚未补出新 frontier 的瞬时帧。
        env.update_state(nodes[:2], edges[:1], (0, 0), 50.0, 0.0, 15.0)
        result = env.complete_step('CANCELLED')
        self.assertFalse(result.done)
        self.assertTrue(result.info['terminal']['no_candidate'])

    def test_transient_missing_current_node_is_not_immediate_terminal(self):
        env, nodes, edges = self.make_env()
        env.begin_step(2)
        env.update_state(nodes, edges, (100, 100), 50.0, 0.0, 15.0)
        result = env.complete_step('CANCELLED')
        self.assertFalse(result.done)
        self.assertIsNone(result.observation)
        self.assertIn('observation_error', result.info['terminal'])


if __name__ == '__main__':
    unittest.main()
