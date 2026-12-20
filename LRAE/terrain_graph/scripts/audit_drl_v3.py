#!/usr/bin/env python3
"""v3 冻结与离线验收；只读取实验，生成审计文件，不影响策略决策。"""
import argparse
import collections
import csv
import hashlib
import json
import math
import pathlib
import shutil
import subprocess


def dump(path, data):
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False) + '\n')


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def csv_out(path, rows):
    if not rows:
        path.write_text('empty\n')
        return
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with path.open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)


def freeze(repo, dest):
    dest.mkdir(parents=True, exist_ok=False)
    for name, args in [('status', ['status', '--short']),
                       ('log', ['log', '-1']), ('diff', ['diff'])]:
        (dest / ('git_' + name + '.txt')).write_text(subprocess.check_output(
            ['git', '-C', str(repo)] + args, text=True))
    files = sorted(p for p in (repo / 'terrain_graph').rglob('*')
                   if p.is_file() and 'artifacts' not in p.parts and
                   '__pycache__' not in p.parts and p.suffix != '.pyc')
    manifest = {}
    for p in files:
        relative = p.relative_to(repo)
        manifest[str(relative)] = sha(p)
        target = dest / 'source' / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(p, target)
    dump(dest / 'manifest.json', manifest)
    dump(dest / 'protocol.json', dict(scene=1, spawn=[-14,-14,0.3], seed=4777,
        max_steps=4, max_sim_time=120, success_known_area_gain=150,
        random_episodes=3, train_episodes=12, eval_episodes=3, settle_seconds=2,
        checkpoint='checkpoints/terrain_graph_drl_v0.pt',
        fresh_initialization=True))


def analyze(root, smoke=False):
    episodes, transitions, rewards, masks, refreshes, checkpoints = [], [], [], [], [], []
    reasons = collections.defaultdict(list)
    paths = [root] if smoke else sorted(p.parent for p in root.glob('*/*/run_metadata.json'))
    for directory in paths:
        phase = 'smoke' if smoke else directory.parent.name
        run = directory.name
        meta = json.loads((directory / 'run_metadata.json').read_text())
        summary = json.loads((directory / 'episode_summary.json').read_text())
        summary.update(phase=phase, run_id=run, infrastructure_status=meta['status'])
        episodes.append(summary)
        events = [json.loads(line) for line in (directory / 'audit_events.jsonl').read_text().splitlines()]
        actions = {e['step']: e for e in events if e['kind'] == 'action'}
        ends = {e['step']: e for e in events if e['kind'] == 'transition'}
        pulses = list(csv.DictReader((directory / 'target_refresh.csv').open()))
        cycles = list(csv.DictReader((directory / 'goal_cycles.csv').open()))
        start = json.loads((directory / 'policy_start.json').read_text())
        weights = start['reward_config']
        for step, a in actions.items():
            index = a['node_ids'].index(a['node_id'])
            probabilities = a['probabilities']
            pos = a['candidate_ids'].index(a['node_id'])
            valid = (a['node_id'] in a['candidate_ids'] and
                     index in a['candidate_indices'] and a['action_mask'][index])
            random_uniform = all(abs(p - 1/len(probabilities)) < 1e-7 for p in probabilities)
            argmax = probabilities[pos] >= max(probabilities) - 1e-7
            masks.append(dict(phase=phase, run_id=run, step=step, valid=valid,
                random_uniform=random_uniform if phase=='random' else None,
                argmax=argmax if phase=='eval' else None))
            if step not in ends:
                continue
            end = ends[step]
            info = end['info']
            terms = info['reward_terms']
            raw_gain = end['known_area_after'] - a['known_area_before']
            travel = max(0., end['travel_after'] - a['travel_before'])
            risk = a['selected_candidate']['path_mean_risk']
            failure = (info['outcome'] in ('FAILED','TIMEOUT','SAFE_STOP') or
                (info['outcome']=='CANCELLED' and info['outcome_reason'] not in
                 ('target became visited','target disappeared','greedy target became invalid')))
            success = info['known_area_gain_m2'] >= start['episode_config']['success_known_area_gain_m2']
            parts = [weights['w_exploration'] * max(0,raw_gain)/weights['exploration_gain_scale_m2'],
                     -weights['w_travel']*travel, -weights['w_terrain']*risk*travel,
                     -weights['failure_penalty']*failure, weights['finish_bonus']*success]
            diff = abs(sum(parts)-end['reward'])
            online = [terms[k] for k in ('exploration_term','travel_term','terrain_term','failure_term','finish_term')]
            matched = diff < 1e-8 and all(abs(x-y)<1e-8 for x,y in zip(parts,online)) and failure==info['execution_failure']
            rewards.append(dict(phase=phase, run_id=run, step=step,
                reward_online=end['reward'], reward_recomputed=sum(parts),
                absolute_error=diff, passed=matched, area_reward=parts[0],
                distance_penalty=parts[1], terrain_penalty=parts[2],
                failure_penalty=parts[3], success_bonus=parts[4]))
            row = dict(phase=phase, run_id=run, step=step,
                node_id=a['node_id'], candidate_count=len(probabilities),
                chosen_probability=probabilities[pos], entropy=a['entropy'],
                critic_value_at_selection=a['critic_value'], outcome=info['outcome'],
                reason=info['outcome_reason'], execution_failure=failure,
                reward=end['reward'], travel_distance=travel, path_mean_risk=risk,
                top_k=json.dumps(sorted(zip(a['candidate_ids'],probabilities),key=lambda x:-x[1])[:5]))
            row.update(end['train_metrics'])
            # 策略熵保存的是选择时熵；更新最后一轮熵另列，避免混淆。
            row['update_entropy'] = row['entropy']
            row['entropy'] = a['entropy']
            transitions.append(row)
            reasons[(info['outcome_reason'], failure)].append(end['reward'])
            pulse = [p for p in pulses if int(p['step'])==step]
            stamps = [float(p['stamp']) for p in pulse]
            gaps = [b-a for a,b in zip(stamps,stamps[1:])]
            cycle = next((c for c in cycles if int(c['target_sequence'])==step), {})
            duration = float(cycle.get('execution_duration',0))
            stale = 'target stale' in cycle.get('cancel_reason','')
            consistent = bool(pulse) and all(int(p['node_id'])==a['node_id'] and
                float(p['x'])==a['selected_candidate']['x'] and float(p['y'])==a['selected_candidate']['y'] for p in pulse)
            refreshes.append(dict(phase=phase,run_id=run,step=step,
                duration=duration,long_action=duration>5,publications=len(pulse),
                mean_hz=(len(stamps)-1)/(stamps[-1]-stamps[0]) if len(stamps)>1 and stamps[-1]>stamps[0] else None,
                max_gap=max(gaps,default=0),timestamps_increase=all(g>0 for g in gaps),
                locked_id_and_position=consistent,stale=stale,
                executing_samples=sum(p['state']=='EXECUTING' for p in pulse)))
        if phase=='eval':
            checkpoints.append(dict(run_id=run,start=summary['audit_start'],end=summary['audit_end'],
                unchanged=summary['audit_start']==summary['audit_end'],
                no_updates=all(e['train_metrics'].get('update_epochs')==0 for e in ends.values()),
                deterministic=summary['deterministic']))
    def stats(rows):
        fields = ['episode_reward','known_area_gain_m2','exploration_ratio','success',
                  'path_length_m','terrain_cost_risk_m','failure_count']
        return dict(episodes=len(rows), **{k:sum(float(r[k]) for r in rows)/len(rows) if rows else None for k in fields})
    phase_stats = {phase:stats([e for e in episodes if e['phase']==phase]) for phase in ('random','train','eval','smoke')}
    train = sorted((e for e in episodes if e['phase']=='train'),key=lambda x:x['episode_index'])
    phase_stats['train_first6'] = stats(train[:6])
    phase_stats['train_last6'] = stats(train[6:])
    violations = sum(not m['valid'] for m in masks)
    long_actions = [r for r in refreshes if r['long_action']]
    stale_pass = bool(long_actions) and all(not r['stale'] and r['locked_id_and_position'] and
                 r['timestamps_increase'] and r['max_gap']<5 for r in refreshes)
    checkpoint_pass = bool(checkpoints) and all(c['unchanged'] and c['no_updates'] and c['deterministic'] for c in checkpoints)
    if checkpoints:
        checkpoint_pass = checkpoint_pass and all(c['start']==checkpoints[0]['start'] for c in checkpoints)
    cancel_rows = [dict(reason=k[0],count=len(v),failure_flag=k[1],mean_reward=sum(v)/len(v)) for k,v in reasons.items()]
    csv_out(root/'transition_summary.csv',transitions)
    csv_out(root/'reward_audit.csv',rewards)
    csv_out(root/'cancel_reason_summary.csv',cancel_rows)
    csv_out(root/'training_curve.csv',[{k:e[k] for k in ('episode_index','phase','run_id','episode_reward','known_area_gain_m2','exploration_ratio','success','path_length_m','terrain_cost_risk_m','failure_count','checkpoint_updates')} for e in sorted(episodes,key=lambda e:e['episode_index'])])
    csv_out(root/'evaluation_summary.csv',[dict(phase=k,**v) for k,v in phase_stats.items() if v['episodes']])
    dump(root/'action_mask_audit.json',dict(checks=len(masks),violations=violations,actions=masks))
    dump(root/'checkpoint_audit.json',dict(passed=checkpoint_pass,evaluations=checkpoints))
    dump(root/'stale_target_audit.json',dict(passed=stale_pass,long_actions=len(long_actions),actions=refreshes))
    gates = {}
    if not smoke:
        r,t,e = (phase_stats[p] for p in ('random','train','eval'))
        gates = dict(A=e['episodes']==3 and all(x['infrastructure_status']=='VALID' for x in episodes if x['phase']=='eval'),
            B=e['episode_reward'] is not None and r['episode_reward'] is not None and e['episode_reward']>r['episode_reward'],
            C=e['exploration_ratio'] is not None and r['exploration_ratio'] is not None and e['exploration_ratio']>=r['exploration_ratio'],
            D=len(train)==12 and phase_stats['train_last6']['episode_reward']>phase_stats['train_first6']['episode_reward'],
            E=bool(masks) and violations==0 and all(m['random_uniform'] is not False and m['argmax'] is not False for m in masks),
            F=checkpoint_pass, G=stale_pass, H=bool(rewards) and all(r['passed'] for r in rewards),
            I=None)
    result = dict(phases=phase_stats,gates=gates,
        verdict='PENDING_INFRASTRUCTURE_REVIEW' if not smoke else 'SMOKE_REVIEW',
        reward_max_error=max((r['absolute_error'] for r in rewards),default=None),
        valid_episodes=sum(e['infrastructure_status']=='VALID' for e in episodes),
        episodes=len(episodes),mask_violations=violations,long_actions=len(long_actions),
        note='I 门槛需结合仿真、控制器、规划器日志逐项审计，不能从 summary 无 error 推断。')
    dump(root/'overall_summary.json',result)
    print(json.dumps(result,indent=2,ensure_ascii=False))


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--freeze',type=pathlib.Path)
    p.add_argument('--root',type=pathlib.Path)
    p.add_argument('--smoke',action='store_true')
    args=p.parse_args()
    if args.freeze:
        freeze(pathlib.Path(__file__).resolve().parents[2],args.freeze)
    if args.root:
        analyze(args.root,args.smoke)
