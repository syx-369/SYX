#!/usr/bin/env python3
"""公平评估分层统计的纯离线测试。"""

import importlib.util
import pathlib


SCRIPT = pathlib.Path(__file__).resolve().parents[1] / 'scripts/run_ppo_matched_evaluation.py'
SPEC = importlib.util.spec_from_file_location('matched_eval', str(SCRIPT))
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


def row(block, policy, ready, reward, success=False, prepolicy_k0=False):
    value = {
        'block': block, 'policy': policy, 'entered_k_ge_2': ready,
        'prepolicy_k0': prepolicy_k0, 'reward': reward,
        'known_area_gain_m2': reward * 2, 'path_length_m': reward / 2,
        'terrain_cost_risk_m': reward / 10, 'success': success,
        'transitions': 1 if ready else 0,
        'decision_transitions': 1 if ready else 0,
    }
    value.update({key: 0 for key in MODULE.BUCKETS})
    value['K=0'] = int(prepolicy_k0)
    return value


def test_k0_does_not_enter_conditional_policy_comparison():
    rows = [
        row(1, 'ppo', True, 10, True),
        row(1, 'random', False, 0, False, True),
        row(2, 'random', True, 4),
        row(2, 'ppo', True, 8, True),
    ]
    result = MODULE.aggregate(rows)
    assert result['ppo']['unconditional']['episodes'] == 2
    assert result['random']['unconditional']['episodes'] == 2
    assert result['random']['prepolicy_k0_count'] == 1
    assert result['random']['conditional_entered_k_ge_2']['episodes'] == 1
    assert result['random']['conditional_entered_k_ge_2']['mean_reward'] == 4
    assert result['both_policies_entered_k_ge_2_blocks']['count'] == 1
    assert (result['both_policies_entered_k_ge_2_blocks']
            ['mean_deltas_ppo_minus_random']['reward']) == 4


def test_empty_conditional_stratum_is_explicit():
    result = MODULE.aggregate([
        row(1, 'ppo', False, 0, prepolicy_k0=True),
        row(1, 'random', False, 0, prepolicy_k0=True),
    ])
    assert result['ppo']['conditional_entered_k_ge_2']['episodes'] == 0
    assert result['ppo']['conditional_entered_k_ge_2']['mean_reward'] is None
    assert result['both_policies_entered_k_ge_2_blocks']['count'] == 0
