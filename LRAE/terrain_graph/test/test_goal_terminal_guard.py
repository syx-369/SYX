"""终点优先守护的离线门禁。"""

from dataclasses import replace
import unittest

from terrain_graph.drl_observation import (
    ActionCandidate, GraphObservation)
from terrain_graph.goal_terminal_guard import (
    choose_terminal_guard_candidate)


def candidate(node_id, x, y, mean=.1, maximum=.2, path=(1, 2)):
    return ActionCandidate(
        node_id=node_id, node_index=node_id, x=x, y=y,
        frontier_utility=.5, terrain_risk=mean, path_distance=5.,
        path_mean_risk=mean, path_max_risk=maximum,
        path_integrated_risk=mean * 5., path_node_ids=path)


def observation(*candidates):
    return GraphObservation(
        node_ids=tuple(item.node_id for item in candidates),
        node_features=(), adjacency=(), current_index=0,
        candidate_indices=tuple(item.node_index for item in candidates),
        candidates=candidates, feature_names=())


class TerminalGuardTest(unittest.TestCase):
    def test_does_not_choose_far_endpoint_just_because_path_passes_goal(self):
        ppo = candidate(1, 7., 0.)
        far_endpoint = candidate(2, 9., 0., path=(2, 3, 4))
        near_endpoint = candidate(3, 1., 0., maximum=.6)
        selected, detail = choose_terminal_guard_candidate(
            observation(ppo, far_endpoint, near_endpoint), 1,
            (6., 0.), (0., 0.))
        self.assertEqual(selected.node_id, 3)
        self.assertEqual(detail['eligible_count'], 1)
        self.assertEqual(detail['reason'], 'TERMINAL_OVERRIDE')

    def test_absolute_risk_cap_not_relative_to_wrong_ppo_action(self):
        ppo = candidate(1, 7., 0., mean=.05, maximum=.1)
        near = candidate(2, 1., 0., mean=.3, maximum=.6)
        selected, _ = choose_terminal_guard_candidate(
            observation(ppo, near), 1, (6., 0.), (0., 0.))
        self.assertEqual(selected.node_id, 2)
        unsafe = replace(near, path_max_risk=.7)
        selected, detail = choose_terminal_guard_candidate(
            observation(ppo, unsafe), 1, (6., 0.), (0., 0.))
        self.assertEqual(selected.node_id, 1)
        self.assertEqual(detail['reason'], 'NO_SAFE_NEAR_GOAL_ENDPOINT')

    def test_only_near_trigger_and_action_mask(self):
        ppo = candidate(1, 7., 0.)
        near = candidate(2, 1., 0.)
        selected, detail = choose_terminal_guard_candidate(
            observation(ppo, near), 1, (9., 0.), (0., 0.))
        self.assertEqual((selected.node_id, detail['reason']),
                         (1, 'OUTSIDE_TRIGGER'))
        selected, _ = choose_terminal_guard_candidate(
            observation(ppo), 1, (6., 0.), (0., 0.))
        self.assertEqual(selected.node_id, 1)


if __name__ == '__main__':
    unittest.main()
