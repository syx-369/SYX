#!/usr/bin/env python3
"""地形敏感性审计辅助函数测试。"""

import importlib.util
import pathlib

from terrain_graph.drl_observation import ActionCandidate, GraphObservation


SCRIPT = pathlib.Path(__file__).resolve().parents[1] / 'scripts/audit_terrain_feature_sensitivity.py'
SPEC = importlib.util.spec_from_file_location('terrain_sensitivity', str(SCRIPT))
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


def observation():
    candidates = (
        ActionCandidate(2, 1, 1, 0, .5, .2, 1, .2, .3, .2, (1, 2)),
        ActionCandidate(3, 2, 0, 1, .6, .8, 2, .7, .9, 1.4, (1, 3)),
    )
    return GraphObservation(
        node_ids=(1, 2, 3),
        node_features=((0, 0, 0, 1, .1), (1, 0, .5, 0, .2),
                       (0, 1, .6, 0, .8)),
        adjacency=((True, True, True), (True, True, False),
                   (True, False, True)),
        current_index=0, candidate_indices=(1, 2), candidates=candidates,
        feature_names=('relative_x', 'relative_y', 'frontier_utility',
                       'visited', 'terrain_risk'))


def test_replace_terrain_changes_only_selected_channel():
    original = observation()
    altered = MODULE.replace_terrain(original, (0.4, 0.4, 0.4))
    assert [row[-1] for row in altered.node_features] == [0.4, 0.4, 0.4]
    assert [row[:-1] for row in altered.node_features] == [
        row[:-1] for row in original.node_features]
    assert altered.adjacency == original.adjacency
    assert altered.candidates == original.candidates
    assert altered.candidate_indices == original.candidate_indices


def test_distribution_distance_identity_and_change():
    identity = MODULE.distribution_distance((0.25, 0.75), (0.25, 0.75))
    assert identity['total_variation'] == 0
    assert identity['kl_original_to_altered'] == 0
    changed = MODULE.distribution_distance((0.25, 0.75), (0.75, 0.25))
    assert abs(changed['total_variation'] - 0.5) < 1e-12
    assert changed['kl_original_to_altered'] > 0
