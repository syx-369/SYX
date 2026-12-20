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

    def test_active_target_cancels_when_greedy_becomes_invalid(self):
        core = self.make_core()
        self.begin_execution(core)
        core.update_target(target(valid=False, received=1.0), 1.0)
        core.update_pose(0.1, 0.0, 1.0)
        core.update_map(1.0)
        core.update_graph(core.nodes, core.edges, 1.0)
        actions = core.tick(1.0)
        self.assertEqual(core.state, CANCELLED)
        self.assertEqual(actions[1].cycle['result'], 'CANCELLED')
        self.assertIn('invalid', core.state_reason)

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

    def test_target_disappearance_cancels(self):
        core = self.make_core()
        self.begin_execution(core)
        core.update_graph([node(0, 0.0, 0.0), node(1, 2.0, 0.0)],
                          [edge(0, 1)], 1.0)
        core.update_pose(0.1, 0.0, 1.0)
        core.update_map(1.0)
        actions = core.tick(1.0)
        self.assertEqual(core.state, CANCELLED)
        self.assertIn('disappeared', actions[0].reason)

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

    def test_safe_path_disappearance_cancels(self):
        core = self.make_core()
        self.begin_execution(core)
        core.update_graph(core.nodes,
                          [edge(0, 1), edge(1, 2, safe=False)], 1.0)
        core.update_pose(0.1, 0.0, 1.0)
        core.update_map(1.0)
        core.tick(1.0)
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
        core = self.make_core(planner_failure_timeout=1.0)
        self.begin_execution(core)
        core.update_planner_path(1, 0.2)
        core.update_pose(0.1, 0.0, 2.0)
        core.update_map(2.0)
        core.update_graph(core.nodes, core.edges, 2.0)
        core.update_target(target(received=2.0), 2.0)
        core.tick(2.0)
        self.assertEqual(core.state, FAILED)
        self.assertEqual(core.state_reason, 'local planner has no path')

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
