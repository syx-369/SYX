#!/usr/bin/env python3
"""只读 PPO longtrain 产物并核验训练量、冻结评估和数值完整性。"""

import argparse
import csv
import json
import math
import pathlib


def read_json(path):
    return json.loads(pathlib.Path(path).read_text())


def csv_rows(path):
    with pathlib.Path(path).open() as stream:
        return list(csv.DictReader(stream))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--root', required=True)
    args = parser.parse_args()
    root = pathlib.Path(args.root).resolve()
    protocol = read_json(root / 'protocol.json')
    summary = read_json(root / 'overall_longtrain_summary.json')
    training = summary['training']
    metrics = csv_rows(root / 'training_metrics.csv')
    finite_fields = ('policy_loss', 'value_loss', 'entropy', 'approx_kl',
                     'clip_fraction', 'grad_norm', 'rollout_return_mean',
                     'advantage_mean', 'advantage_std')
    finite = all(math.isfinite(float(row[field]))
                 for row in metrics for field in finite_fields)
    milestone_audits = []
    for path in sorted((root / 'milestone_eval').glob('update_*/summary.json')):
        data = read_json(path)
        milestone_audits.append({
            'update': data['csv_row']['update'],
            'frozen': bool(data['frozen']),
            'episodes': len(data['episodes'])})
    before = read_json(root / 'checkpoint_before_final_eval.json')
    after = read_json(root / 'checkpoint_after_final_eval.json')
    final_eval = csv_rows(root / 'final_eval.csv')
    final_random = csv_rows(root / 'final_random.csv')
    all_episode_csv = csv_rows(root / 'training_episodes.csv') + final_eval + final_random
    mask_clean = True
    for path in list((root / 'train').glob('train*/episode_summary.json')) + list(
            (root / 'final_eval').glob('eval*/episode_summary.json')) + list(
            (root / 'final_random').glob('random*/episode_summary.json')):
        mask_clean &= read_json(path).get('action_mask_violations', 0) == 0
    targets = protocol['targets']
    checks = {
        'minimum_transitions': training['transitions'] >=
        targets['minimum_transitions'],
        'minimum_decision_transitions': training['decision_transitions'] >=
        targets['minimum_decision_transitions'],
        'minimum_rollout_updates': training['rollout_updates'] >=
        targets['minimum_rollout_updates'],
        'training_metrics_finite': finite,
        'action_mask_clean': mask_clean,
        'all_recorded_episodes_valid': all(
            str(row['valid']).lower() == 'true' for row in all_episode_csv),
        'milestone_eval_frozen': all(
            row['frozen'] and row['episodes'] == 2
            for row in milestone_audits),
        'final_eval_frozen': before == after,
        'final_eval_count': len(final_eval) == 5,
        'final_random_count': len(final_random) == 5,
    }
    audit = {
        'artifact_valid': all(checks.values()),
        'checks': checks,
        'milestones': milestone_audits,
        'training': training,
        'final_checkpoint_before': before,
        'final_checkpoint_after': after,
        'note': '本审计只判断产物和冻结协议；学习趋势与 PPO/Random 优劣留待后续分析。',
    }
    path = root / 'longtrain_audit.json'
    path.write_text(json.dumps(
        audit, indent=2, sort_keys=True, ensure_ascii=False,
        allow_nan=False) + '\n')
    print(json.dumps(audit, indent=2, ensure_ascii=False))
    return 0 if audit['artifact_valid'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
