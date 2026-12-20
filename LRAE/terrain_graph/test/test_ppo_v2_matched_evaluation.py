#!/usr/bin/env python3
"""PPO-v2匹配评估启动有效性门禁测试。"""

import csv
import importlib.util
import json
from pathlib import Path


SCRIPT = (Path(__file__).resolve().parents[1] /
          'scripts/run_ppo_v2_matched_evaluation.py')
SPEC = importlib.util.spec_from_file_location('ppo_v2_matched_eval', SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


def write_json(path, value):
    path.write_text(json.dumps(value))


def make_evidence(directory, *, nodes=2, steps=0, transitions=0,
                  decisions=0, finish='NO_CANDIDATE_TIMEOUT', k0=1):
    directory.mkdir()
    write_json(directory / 'episode_summary.json', {
        'finish_reason': finish,
        'episode_steps': steps,
    })
    write_json(directory / 'ppo_episode_audit.json', {
        'transitions': transitions,
        'decision_transition_count': decisions,
        'candidate_distribution': {'K=0': k0},
    })
    with (directory / 'terrain_graph_runtime.csv').open('w') as stream:
        writer = csv.DictWriter(stream, fieldnames=['nodes'])
        writer.writeheader()
        writer.writerow({'nodes': nodes})


def test_predecision_unexpanded_graph_is_invalid_startup(tmp_path):
    directory = tmp_path / 'invalid'
    make_evidence(directory)
    assert MODULE.predecision_startup_failure(directory)
    assert MODULE.maximum_graph_nodes(directory) == 2


def test_k0_after_graph_expansion_is_real_evaluation_outcome(tmp_path):
    directory = tmp_path / 'real_k0'
    make_evidence(directory, nodes=3)
    assert not MODULE.predecision_startup_failure(directory)


def test_k0_after_policy_decision_is_never_retried(tmp_path):
    directory = tmp_path / 'postdecision'
    make_evidence(directory, nodes=2, steps=1, transitions=1, decisions=1)
    assert not MODULE.predecision_startup_failure(directory)


def test_retry_directories_preserve_original_evidence(tmp_path):
    original = tmp_path / 'block01_ppo_v22'
    assert MODULE.attempt_directory(original, 0) == original
    assert MODULE.attempt_directory(original, 1).name == (
        'block01_ppo_v22_startup_retry01')
