#!/usr/bin/env python3
"""独立复算已保存 PPO-v3 rollout 的奖励、边界、GAE 与价值目标。"""

import argparse
import json
import math
from pathlib import Path
import statistics
import sys

import numpy as np

from terrain_graph.ppo_buffer import RolloutTransition, gae


GAMMA = 0.99
LAMBDA = 0.95


def independent_targets(rows):
    """不调用项目 GAE 实现的逐回合标量递推。"""
    advantages = [0.0] * len(rows)
    returns_mc = [0.0] * len(rows)
    advantage_tail = 0.0
    mc_tail = 0.0
    for index in reversed(range(len(rows))):
        item = rows[index]
        if item['done']:
            advantage_tail = 0.0
            mc_tail = 0.0 if item['terminated'] else float(item['next_value'])
        next_value = 0.0 if item['terminated'] else float(item['next_value'])
        delta = float(item['reward']) + GAMMA * next_value - float(item['value'])
        advantage_tail = delta + GAMMA * LAMBDA * advantage_tail
        advantages[index] = advantage_tail
        mc_tail = float(item['reward']) + GAMMA * mc_tail
        returns_mc[index] = mc_tail
    return advantages, [a + float(t['value']) for a, t in zip(advantages, rows)], returns_mc


def audit_episode(directory):
    meta = json.loads((directory / 'run_metadata.json').read_text())
    audit = json.loads((directory / 'ppo_goal_audit.json').read_text())
    rows = [json.loads(line) for line in (directory / 'rollout.jsonl').read_text().splitlines()
            if line.strip()]
    issues = []
    if meta.get('status') != 'VALID':
        issues.append('run_metadata 非 VALID')
    if not rows:
        issues.append('空 rollout')
        return {'episode': str(directory), 'issues': issues}
    summary = meta.get('episode_summary') or {}
    if len(rows) != audit.get('ppo_transitions') or len(rows) != len(audit.get('reward_terms', [])):
        issues.append('transition 数与审计奖励项不一致')
    if len(rows) != summary.get('episode_steps'):
        issues.append('transition 数与 episode_steps 不一致')
    if not rows[-1]['done']:
        issues.append('最后一条未标记 done')
    if summary.get('success') and not rows[-1]['terminated']:
        issues.append('成功回合最后一条未标记 terminated')
    if any(item['done'] for item in rows[:-1]):
        issues.append('中途存在 done 但 rollout 仍继续')
    if any(item['terminated'] and not item['done'] for item in rows):
        issues.append('terminated 未同时 done')
    for index, (item, terms) in enumerate(zip(rows, audit.get('reward_terms', []))):
        if not math.isclose(item['reward'], sum(terms.values()), abs_tol=1e-5):
            issues.append('第 {} 条奖励项之和不匹配'.format(index))
    if not math.isclose(sum(item['reward'] for item in rows),
                        audit.get('ppo_reward', float('nan')), abs_tol=1e-4):
        issues.append('episode 奖励合计不匹配')
    independent_adv, independent_gae, independent_mc = independent_targets(rows)
    parsed = [RolloutTransition.from_dict(row) for row in rows]
    code_adv, code_returns = gae(parsed, GAMMA, LAMBDA)
    max_adv_error = max(abs(a - float(b)) for a, b in zip(independent_adv, code_adv))
    max_return_error = max(abs(a - float(b)) for a, b in zip(independent_gae, code_returns))
    if max(max_adv_error, max_return_error) > 1e-4:
        issues.append('独立 GAE 复算与训练代码不一致')
    missing_next = sum(not row['terminated'] and row.get('next_observation') is None
                       for row in rows)
    if missing_next:
        issues.append('{} 条非真终止样本无 next_observation'.format(missing_next))
    values = [float(row['value']) for row in rows]
    return {
        'episode': str(directory), 'policy_hash': rows[0]['policy_hash'],
        'success': bool(summary.get('success')), 'finish_reason': summary.get('finish_reason'),
        'transitions': len(rows), 'done_count': sum(bool(row['done']) for row in rows),
        'terminated_count': sum(bool(row['terminated']) for row in rows),
        'truncated_count': sum(bool(row['done']) and not bool(row['terminated']) for row in rows),
        'missing_next_observation_count': missing_next,
        'last_next_value': rows[-1]['next_value'],
        'reward_sum': sum(row['reward'] for row in rows),
        'value_mean': statistics.mean(values),
        'gae_return_mean': statistics.mean(independent_gae),
        'mc_return_mean': statistics.mean(independent_mc),
        'gae_value_mse': statistics.mean((v - r) ** 2 for v, r in zip(values, independent_gae)),
        'mc_value_mse': statistics.mean((v - r) ** 2 for v, r in zip(values, independent_mc)),
        'gae_max_absolute_recompute_error': max_return_error,
        'issues': issues,
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--train-root', action='append', required=True)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    directories = []
    for root in args.train_root:
        directories.extend(sorted((Path(root) / 'train').glob('episode[0-9][0-9][0-9]')))
    results = []
    for directory in directories:
        if (directory / 'rollout.jsonl').is_file():
            results.append(audit_episode(directory))
    issues = [(row['episode'], issue) for row in results for issue in row['issues']]
    output = {
        'version': 'known_goal_v3_independent_return_audit_v1',
        'gamma': GAMMA, 'gae_lambda': LAMBDA,
        'episodes': results, 'issues': issues,
        'episode_count': len(results),
        'transition_count': sum(row.get('transitions', 0) for row in results),
    }
    target = Path(args.output)
    target.parent.mkdir(parents=True, exist_ok=True)
    if target.exists():
        raise SystemExit('拒绝覆盖既有审计: {}'.format(target))
    target.write_text(json.dumps(output, indent=2, ensure_ascii=False,
                                 allow_nan=False) + '\n', encoding='utf-8')
    print('episodes={} transitions={} issues={}'.format(
        output['episode_count'], output['transition_count'], len(issues)), flush=True)
    for episode, issue in issues:
        print('{}: {}'.format(episode, issue), flush=True)
    return 0 if not issues else 2


if __name__ == '__main__':
    sys.exit(main())
