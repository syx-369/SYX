#!/usr/bin/env python3
"""在同一冻结 PPO 观测上重放训练前/后权重，区分权重效应与仿真时序。"""

import argparse
from collections import defaultdict
import json
import math
from pathlib import Path

from terrain_graph.goal_ppo_training_v3 import make_goal_ppo_v3_trainer
from terrain_graph.ppo_buffer import RolloutTransition


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_RUN_ROOT = ROOT / 'artifacts/known_goal_v31_stage1_validation_20261013'


def near_goal_path_flags(observation):
    index_by_id = {node_id: index for index, node_id in
                   enumerate(observation.node_ids)}
    flags = []
    for candidate in observation.candidates:
        distances = []
        for node_id in candidate.path_node_ids:
            feature = observation.node_features[index_by_id[node_id]]
            distances.append(math.hypot(feature[-2] * 40.,
                                        feature[-1] * 40.))
        flags.append(bool(distances) and min(distances) <= 3.0)
    return flags


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run-root', type=Path, default=DEFAULT_RUN_ROOT)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    root = args.run_root.resolve()
    progress = json.loads((root / 'progress.json').read_text())
    trainers = {}
    hashes = {}
    for name in ('before', 'after'):
        trainer = make_goal_ppo_v3_trainer(
            seed=777, training=False, device='cpu', map_fusion='cross')
        trainer.load(str(root / 'frozen' / (name + '.pt')),
                     load_optimizer=False)
        trainers[name] = trainer
        hashes[name] = trainer.audit_state()['model_parameter_sha256']
    rows = []
    for result in progress['runs']:
        source = result['method']
        if source not in trainers:
            continue
        run = Path(result['run_dir'])
        with (run / 'rollout.jsonl').open(encoding='utf-8') as stream:
            transitions = [RolloutTransition.from_dict(json.loads(line))
                           for line in stream if line.strip()]
        for step, transition in enumerate(transitions, 1):
            observation = transition.observation
            proposals = {name: trainer.select_action(
                observation, deterministic=True)
                for name, trainer in trainers.items()}
            if proposals[source].node_id != transition.node_id:
                raise ValueError('logged action cannot be replayed: %s %d' %
                                 (run, step))
            flags = near_goal_path_flags(observation)
            rows.append({
                'scene_id': result['scene_id'], 'seed': result['seed'],
                'source_method': source, 'step': step,
                'legal_candidate_count': len(observation.candidates),
                'near_goal_path_candidate_count': sum(flags),
                'before_node_id': proposals['before'].node_id,
                'after_node_id': proposals['after'].node_id,
                'action_flipped': proposals['before'].node_id !=
                                  proposals['after'].node_id,
                'before_near_goal_path_probability': sum(
                    probability for probability, flag in zip(
                        proposals['before'].probabilities, flags) if flag),
                'after_near_goal_path_probability': sum(
                    probability for probability, flag in zip(
                        proposals['after'].probabilities, flags) if flag),
            })
    grouped = defaultdict(list)
    for row in rows:
        grouped[(row['scene_id'], row['source_method'])].append(row)
    summary = []
    for (scene_id, source), items in sorted(grouped.items()):
        near = [item for item in items
                if item['near_goal_path_candidate_count'] > 0]
        summary.append({
            'scene_id': scene_id, 'source_method': source,
            'observations': len(items),
            'action_flips': sum(item['action_flipped'] for item in items),
            'near_goal_opportunities': len(near),
            'near_goal_action_flips': sum(
                item['action_flipped'] for item in near),
            'mean_near_goal_mass_before': sum(
                item['before_near_goal_path_probability'] for item in near)
                / max(1, len(near)),
            'mean_near_goal_mass_after': sum(
                item['after_near_goal_path_probability'] for item in near)
                / max(1, len(near)),
        })
    output = args.output.resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open('x', encoding='utf-8') as stream:
        json.dump({'version': 'goal_v31_fixed_observation_shift_v1',
                   'model_parameter_sha256': hashes,
                   'note': '两权重使用同一保存观测；不预测动作改变后的真实闭环轨迹',
                   'summary': summary, 'rows': rows},
                  stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write('\n')
    for item in summary:
        print(item)


if __name__ == '__main__':
    main()
