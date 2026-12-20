#!/usr/bin/env python3
import os
import unittest

from terrain_graph.execution_manager import (
    CANCELLED, EXECUTING, FAILED, REACHED, SAFE_STOP, SENDING_TARGET,
    ExecutionConfig, ExecutionEdge, ExecutionManagerCore, ExecutionNode,
    TargetInput, safe_shortest_path,
)


def node(node_id, x, y, risk=0.1, visited=False):
    return ExecutionNode(node_id, x, y, risk, visited)


def edge(left, right, distance=2.0, safe=True, risk=0.1):
    return ExecutionEdge(left, right, distance, risk, risk, safe)


def target(node_id=2, x=4.0, y=0.0, valid=True, risk=0.1,
           received=0.0, score=1.0):
    return TargetInput(node_id, x, y, score, 1.0, risk, 4.0, 0.1,
                       valid, received, '')


class ExecutionManagerTest(unittest.TestCase):
    def make_core(self, enable=True, **kwargs):
        config = ExecutionConfig(enable_execution=enable, **kwargs)
        core = ExecutionManagerCore(config)
        core.start()
        core.update_graph(
            [node(0, 0.0, 0.0, visited=True), node(1, 2.0, 0.0),
             node(2, 4.0, 0.0), node(3, 0.0, 4.0)],
            [edge(0, 1), edge(1, 2), edge(0, 3, 4.0)], 0.0)
        core.update_pose(0.0, 0.0, 0.0)
        core.update_map(0.0)
        core.update_target(target(), 0.0)
        return core

    def begin_execution(self, core):
        actions = core.tick(0.0)
        self.assertEqual(actions[0].kind, 'SEND_GOAL')
        self.assertEqual(core.state, SENDING_TARGET)
        actions = core.tick(0.1)
        self.assertEqual(core.state, EXECUTING)
        return actions

    def test_valid_target_is_sent_as_safe_graph_lookahead(self):
        core = self.make_core()
        action = core.tick(0.0)[0]
        self.assertEqual(action.kind, 'SEND_GOAL')
        self.assertEqual(action.target_id, 2)
        # 3 m lookahead 位于 2 m 与 4 m 节点之间，因此选择首次越过 3 m 的节点。
        self.assertEqual((action.waypoint_x, action.waypoint_y), (4.0, 0.0))

    def test_invalid_target_is_not_sent(self):
        core = self.make_core()
        core.update_target(target(valid=False), 0.0)
        actions = core.tick(0.0)
        self.assertEqual([item.kind for item in actions], ['STOP'])

    def test_active_target_lock_ignores_higher_scoring_target(self):
        core = self.make_core()
        self.begin_execution(core)
        core.update_target(target(3, 0.0, 4.0, score=99.0), 1.0)
        core.update_pose(0.1, 0.0, 1.0)
        core.update_map(1.0)
        core.update_graph(core.nodes, core.edges, 1.0)
        self.assertEqual(core.tick(1.0), [])
        self.assertEqual(core.active_target.target_id, 2)

    def test_active_target_lock_ignores_new_invalid_selector_output(self):
        core = self.make_core()
        self.begin_execution(core)
        core.update_target(target(valid=False, received=1.0), 1.0)
        core.update_pose(0.1, 0.0, 1.0)
        core.update_map(1.0)
        core.update_graph(core.nodes, core.edges, 1.0)
        actions = core.tick(1.0)
        self.assertEqual(core.state, EXECUTING)
        self.assertEqual(actions, [])
        self.assertEqual(core.active_target.target_id, 2)

    def test_reached_then_accepts_next_target(self):
        core = self.make_core(terminal_hold_time=0.1)
        self.begin_execution(core)
        core.update_pose(3.0, 0.0, 1.0)
        core.update_map(1.0)
        core.update_graph(core.nodes, core.edges, 1.0)
        actions = core.tick(1.0)
        self.assertEqual(core.state, REACHED)
        self.assertEqual(actions[1].cycle['result'], 'REACHED')
        core.tick(1.2)
        core.update_target(target(3, 0.0, 4.0, received=1.2), 1.2)
        self.assertEqual(core.tick(1.2)[0].kind, 'SEND_GOAL')

    def test_reached_target_is_not_accepted_again_before_visited_update(self):
        core = self.make_core(terminal_hold_time=0.1)
        self.begin_execution(core)
        core.update_pose(3.0, 0.0, 1.0)
        core.update_map(1.0)
        core.update_graph(core.nodes, core.edges, 1.0)
        core.tick(1.0)
        core.tick(1.2)
        actions = core.tick(1.2)
        self.assertEqual([action.kind for action in actions], ['STOP'])
        self.assertEqual(core.state_reason, 'target already completed')
        self.assertEqual(core.target_sequence, 1)

    def test_target_disappearance_is_debounced_then_cancels(self):
        core = self.make_core(graph_revalidation_grace_time=2.5,
                              target_reassociation_distance=0.0)
        self.begin_execution(core)
        core.update_graph([node(0, 0.0, 0.0), node(1, 2.0, 0.0)],
                          [edge(0, 1)], 1.0)
        core.update_pose(0.1, 0.0, 1.0)
        core.update_map(1.0)
        actions = core.tick(1.0)
        self.assertEqual(core.state, EXECUTING)
        self.assertEqual(actions, [])
        self.assertIn('waiting for graph recovery', core.state_reason)
        core.update_pose(0.2, 0.0, 3.6)
        core.update_map(3.6)
        core.update_graph(core.nodes, core.edges, 3.6)
        actions = core.tick(3.6)
        self.assertEqual(core.state, CANCELLED)
        self.assertIn('disappeared', actions[0].reason)

    def test_target_disappearance_recovers_before_grace_expires(self):
        core = self.make_core(graph_revalidation_grace_time=2.5,
                              target_reassociation_distance=0.0)
        self.begin_execution(core)
        original_nodes, original_edges = core.nodes, core.edges
        core.update_graph([node(0, 0.0, 0.0), node(1, 2.0, 0.0)],
                          [edge(0, 1)], 1.0)
        core.update_pose(0.1, 0.0, 1.0)
        core.update_map(1.0)
        self.assertEqual(core.tick(1.0), [])
        core.update_graph(original_nodes, original_edges, 2.0)
        core.update_pose(0.2, 0.0, 2.0)
        core.update_map(2.0)
        self.assertEqual(core.tick(2.0), [])
        self.assertEqual(core.state, EXECUTING)
        self.assertIsNone(core.graph_issue_since)

    def test_missing_target_can_be_spatially_reassociated(self):
        core = self.make_core(graph_revalidation_grace_time=2.5,
                              target_reassociation_distance=2.1)
        self.begin_execution(core)
        replacement = node(20, 4.0, 2.0)
        core.update_graph(
            [node(0, 0.0, 0.0, visited=True), node(1, 2.0, 0.0), replacement],
            [edge(0, 1), edge(1, 20, 2.0)], 1.0)
        core.update_pose(0.1, 0.0, 1.0)
        core.update_map(1.0)
        actions = core.tick(1.0)
        self.assertEqual(core.state, EXECUTING)
        # 两个替代节点距原目标同为 2 m，确定性 tie-break 选择较小 ID。
        self.assertEqual(core.active_graph_target_id, 1)
        self.assertEqual(core.target_reassociation_count, 1)
        self.assertAlmostEqual(core.last_reassociation_distance, 2.0)
        self.assertEqual(actions[0].kind, 'SEND_GOAL')

    def test_active_target_can_reassociate_to_visited_navigation_node(self):
        core = self.make_core(graph_revalidation_grace_time=2.5,
                              target_reassociation_distance=2.1)
        self.begin_execution(core)
        core.update_graph(
            [node(0, 0.0, 0.0, visited=True),
             node(1, 2.0, 0.0, visited=True),
             node(20, 4.0, 2.0, visited=True)],
            [edge(0, 1), edge(1, 20, 2.0)], 1.0)
        core.update_pose(0.1, 0.0, 1.0)
        core.update_map(1.0)
        actions = core.tick(1.0)
        self.assertEqual(core.state, EXECUTING)
        self.assertEqual(core.active_graph_target_id, 1)
        self.assertEqual(actions[0].kind, 'SEND_GOAL')

    def test_target_becoming_unsafe_cancels(self):
        core = self.make_core()
        self.begin_execution(core)
        unsafe_nodes = list(core.nodes)
        unsafe_nodes[2] = node(2, 4.0, 0.0, risk=0.9)
        core.update_graph(unsafe_nodes, core.edges, 1.0)
        core.update_pose(0.1, 0.0, 1.0)
        core.update_map(1.0)
        self.assertEqual(core.tick(1.0)[0].reason,
                         'target terrain became unsafe')
        self.assertEqual(core.state, CANCELLED)

    def test_target_becoming_visited_does_not_cancel_navigation(self):
        core = self.make_core()
        self.begin_execution(core)
        visited_nodes = list(core.nodes)
        visited_nodes[2] = node(2, 4.0, 0.0, visited=True)
        core.update_graph(visited_nodes, core.edges, 1.0)
        core.update_pose(0.1, 0.0, 1.0)
        core.update_map(1.0)
        self.assertEqual(core.tick(1.0), [])
        self.assertEqual(core.state, EXECUTING)

    def test_safe_path_disappearance_is_debounced_then_cancels(self):
        core = self.make_core(graph_revalidation_grace_time=1.0,
                              target_reassociation_distance=0.0)
        self.begin_execution(core)
        core.update_graph(core.nodes,
                          [edge(0, 1), edge(1, 2, safe=False)], 1.0)
        core.update_pose(0.1, 0.0, 1.0)
        core.update_map(1.0)
        self.assertEqual(core.tick(1.0), [])
        core.update_graph(core.nodes, core.edges, 2.1)
        core.update_pose(0.2, 0.0, 2.1)
        core.update_map(2.1)
        core.tick(2.1)
        self.assertEqual(core.state, CANCELLED)
        self.assertIn('safe path', core.state_reason)

    def test_timeout_fails_and_records_failure(self):
        core = self.make_core(base_timeout=1.0, timeout_per_meter=0.01,
                              max_target_failures=2, blacklist_duration=30.0)
        self.begin_execution(core)
        core.update_pose(0.1, 0.0, 2.0)
        core.update_map(2.0)
        core.update_graph(core.nodes, core.edges, 2.0)
        actions = core.tick(2.0)
        self.assertEqual(core.state, FAILED)
        self.assertEqual(actions[1].cycle['result'], 'TIMEOUT')
        self.assertEqual(core.failure_counts[2], 1)

    def test_progress_watchdog_stops_goal_distance_oscillation_early(self):
        core = self.make_core(
            base_timeout=100.0, timeout_per_meter=10.0,
            stale_timeout=100.0,
            progress_timeout=5.0, progress_min_distance=0.5,
            progress_grace_time=1.0)
        self.begin_execution(core)
        # 机器人有累计运动，但始终没有比初始 4 m 距离改善至少 0.5 m。
        for now, x in ((1.0, 0.2), (3.0, -0.2), (5.1, 0.2)):
            core.update_pose(x, 0.0, now)
            core.update_planner_path(2, now)
            core.update_map(now)
            core.update_graph(core.nodes, core.edges, now)
            core.update_target(target(received=now), now)
            actions = core.tick(now)
        self.assertEqual(core.state, FAILED)
        self.assertEqual(actions[1].cycle['result'], 'FAILED')
        self.assertEqual(actions[1].cycle['cancel_reason'],
                         'execution stalled: no goal progress')

    def test_progress_watchdog_resets_after_real_goal_progress(self):
        core = self.make_core(
            base_timeout=100.0, timeout_per_meter=10.0,
            stale_timeout=100.0,
            progress_timeout=5.0, progress_min_distance=0.5,
            progress_grace_time=1.0)
        self.begin_execution(core)
        for now, x in ((4.0, 0.6), (8.0, 1.2)):
            core.update_pose(x, 0.0, now)
            core.update_planner_path(2, now)
            core.update_map(now)
            core.update_graph(core.nodes, core.edges, now)
            core.update_target(target(received=now), now)
            self.assertEqual(core.tick(now), [])
            self.assertEqual(core.state, EXECUTING)
        self.assertAlmostEqual(core.last_progress_time, 8.0)

    def test_repeated_failure_temporarily_blacklists_target(self):
        core = self.make_core(
            base_timeout=1.0, timeout_per_meter=0.01,
            terminal_hold_time=0.0, max_target_failures=2,
            blacklist_duration=30.0)
        self.begin_execution(core)
        core.update_pose(0.1, 0.0, 2.0)
        core.update_map(2.0)
        core.update_graph(core.nodes, core.edges, 2.0)
        core.update_target(target(received=2.0), 2.0)
        core.tick(2.0)
        core.tick(2.0)
        self.assertEqual(core.tick(2.0)[0].kind, 'SEND_GOAL')
        core.tick(2.1)
        core.update_pose(0.2, 0.0, 4.0)
        core.update_map(4.0)
        core.update_graph(core.nodes, core.edges, 4.0)
        core.update_target(target(received=4.0), 4.0)
        core.tick(4.0)
        self.assertEqual(core.failure_counts[2], 2)
        self.assertAlmostEqual(core.blacklist_until[2], 34.0)

    def test_stale_odom_enters_safe_stop(self):
        core = self.make_core(stale_timeout=1.0)
        self.begin_execution(core)
        core.update_map(2.0)
        core.update_graph(core.nodes, core.edges, 2.0)
        core.update_target(target(received=2.0), 2.0)
        core.tick(2.0)
        self.assertEqual(core.state, SAFE_STOP)
        self.assertEqual(core.state_reason, 'odom stale')

    def test_stale_graph_enters_safe_stop(self):
        core = self.make_core(stale_timeout=1.0)
        self.begin_execution(core)
        core.update_pose(0.1, 0.0, 2.0)
        core.update_map(2.0)
        core.update_target(target(received=2.0), 2.0)
        core.tick(2.0)
        self.assertEqual(core.state, SAFE_STOP)
        self.assertEqual(core.state_reason, 'informative graph stale')

    def test_planner_failure_exits_execution(self):
        core = self.make_core(
            planner_grace_time=0.5, planner_failure_timeout=1.0)
        self.begin_execution(core)
        core.update_planner_path(1, 0.2)
        core.update_pose(0.1, 0.0, 2.0)
        core.update_map(2.0)
        core.update_graph(core.nodes, core.edges, 2.0)
        core.update_target(target(received=2.0), 2.0)
        core.tick(2.0)
        self.assertEqual(core.state, FAILED)
        self.assertEqual(core.state_reason, 'local planner has no path')

    def test_empty_path_before_target_does_not_poison_new_execution(self):
        core = self.make_core(
            planner_grace_time=0.5, planner_failure_timeout=1.0)
        core.update_planner_path(0, -10.0)
        self.assertIsNone(core.planner_failure_since)
        self.begin_execution(core)
        self.assertIsNone(core.planner_failure_since)
        core.update_pose(0.1, 0.0, 0.2)
        core.update_map(0.2)
        core.update_graph(core.nodes, core.edges, 0.2)
        core.update_target(target(received=0.2), 0.2)
        core.tick(0.2)
        self.assertEqual(core.state, EXECUTING)

    def test_planner_failure_starts_after_grace_and_continuous_timeout(self):
        core = self.make_core(
            planner_grace_time=5.0, planner_failure_timeout=1.0)
        self.begin_execution(core)
        core.update_planner_path(0, 0.2)
        for now in (1.0, 4.9, 5.9):
            core.update_planner_path(0, now)
            core.update_pose(0.1, 0.0, now)
            core.update_map(now)
            core.update_graph(core.nodes, core.edges, now)
            core.update_target(target(received=now), now)
            core.tick(now)
            self.assertEqual(core.state, EXECUTING)
        core.update_pose(0.1, 0.0, 6.1)
        core.update_planner_path(0, 6.1)
        core.update_map(6.1)
        core.update_graph(core.nodes, core.edges, 6.1)
        core.update_target(target(received=6.1), 6.1)
        core.tick(6.1)
        self.assertEqual(core.state, FAILED)

    def test_distance_jump_is_rejected(self):
        core = self.make_core(max_odom_jump=1.0)
        core.update_pose(0.5, 0.0, 1.0)
        core.update_pose(10.0, 0.0, 2.0)
        self.assertAlmostEqual(core.total_travel_distance, 0.5)

    def test_dry_run_never_releases_stop(self):
        core = self.make_core(enable=False)
        self.assertEqual(core.tick(0.0)[0].kind, 'SEND_GOAL')
        self.assertEqual(core.tick(0.1)[0].kind, 'STOP')
        self.assertEqual(core.tick(1.0)[0].kind, 'STOP')

    def test_safe_shortest_path_rejects_unsafe_edge(self):
        result = safe_shortest_path(
            [node(0, 0.0, 0.0), node(1, 2.0, 0.0)],
            [edge(0, 1, safe=False)], (0.0, 0.0), 1, 3.0, 3.0)
        self.assertIsNone(result)

    def test_execution_terrain_astar_matches_safer_route(self):
        nodes = [node(0, 0, 0), node(1, 1, 0), node(2, 0, 1),
                 node(3, 1, 1), node(4, 2, 0)]
        edges = [edge(0, 1, 1., risk=.9), edge(1, 4, 1., risk=.9),
                 edge(0, 2, 1., risk=.1), edge(2, 3, 1., risk=.1),
                 edge(3, 4, 1., risk=.1)]
        dijkstra = safe_shortest_path(
            nodes, edges, (0, 0), 4, 3., 3.)
        astar = safe_shortest_path(
            nodes, edges, (0, 0), 4, 3., 3.,
            path_planner='terrain_astar')
        self.assertEqual(dijkstra.node_ids, (0, 1, 4))
        self.assertEqual(astar.node_ids, (0, 2, 3, 4))
        self.assertLess(astar.mean_risk, dijkstra.mean_risk)

    def test_execution_manager_does_not_publish_cmd_vel(self):
        package_dir = os.path.dirname(os.path.dirname(__file__))
        script = os.path.join(
            package_dir, 'scripts', 'greedy_execution_manager_node.py')
        with open(script, 'r') as stream:
            source = stream.read()
        self.assertNotIn("Publisher('/cmd_vel'", source)
        self.assertNotIn('Publisher("/cmd_vel"', source)
        self.assertNotIn("Publisher('/cmd_vel2'", source)


if __name__ == '__main__':
    unittest.main()
