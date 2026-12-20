#!/usr/bin/env python3
"""只读真实日志并生成 PPO qualification 审计；不启动仿真/训练。"""
import argparse
import collections
import csv
import hashlib
import json
import math
import pathlib
import statistics

def read(p):return json.loads(p.read_text())
def write(p,x):p.write_text(json.dumps(x,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
def csvrows(p):return list(csv.DictReader(p.open())) if p.exists() else []
def output_csv(path,rows):
    if not rows:return
    with path.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--root',required=True);a=parser.parse_args()
    root=pathlib.Path(a.root);episodes=[];actions=[];reward_errors=[];infra=[];mask_errors=[];refresh=[]
    total_distribution=collections.defaultdict(collections.Counter)
    for p in sorted(root.glob('*/*/episode_summary.json')):
        phase=p.parent.parent.name
        if phase not in ('train','eval','random','smoke'):continue
        s=read(p);m=read(p.parent/'run_metadata.json');audit=read(p.parent/'ppo_episode_audit.json')
        episodes.append(dict(phase=phase,run_id=p.parent.name,valid=m['status']=='VALID',
            reward=s['episode_reward'],known_area_gain=s['known_area_gain_m2'],distance=s['path_length_m'],
            terrain_cost=s['terrain_cost_risk_m'],success_proxy=s['success'],
            transitions=audit['transitions'],decision_transitions=audit['decision_transition_count'],
            failure_reason=s['finish_reason'],execution_failures=s['failure_count'],
            mask_violations=s['action_mask_violations'],updates=s['checkpoint_updates']))
        total_distribution[phase].update(audit['candidate_distribution'])
        runtime=csvrows(p.parent/'runtime.csv');cycles=csvrows(p.parent/'goal_cycles.csv')
        rates={k:max([float(r.get(k,0)) for r in runtime] or [0]) for k in
            ('velodyne_hz_sim','plane_hz_sim','informative_graph_hz_sim','local_planner_hz_sim')}
        controllers=m.get('controller_states_at_ready',{})
        stale=any('stale' in r.get('cancel_reason','') for r in cycles)
        infra.append(dict(run_id=p.parent.name,phase=phase,
            passed=m['status']=='VALID' and s['error'] is None and len(controllers)==5 and
            all(v=='running' for v in controllers.values()) and all(v>0 for v in rates.values()) and not stale,
            controllers=controllers,topic_rates=rates,stale=stale))
        for line in (p.parent/'rollout.jsonl').read_text().splitlines():
            t=json.loads(line);o=t['observation'];idx=t['local_index'];pos=t['action_position'];k=len(o['candidate_indices'])
            legal=(o['node_ids'][idx]==t['node_id'] and o['candidate_indices'][pos]==idx and
                o['action_mask'][idx] and o['candidates'][pos]['node_id']==t['node_id'])
            if not legal:mask_errors.append([phase,p.parent.name,idx])
            actions.append(dict(phase=phase,run_id=p.parent.name,node_id=t['node_id'],local_index=idx,
                candidate_count=k,old_log_probability=t['old_log_probability'],value=t['value'],
                reward=t['reward'],next_value=t['next_value'],done=t['done'],terminated=t['terminated'],
                outcome=t['outcome'],path_risk=t['path_risk'],known_area_gain=t['known_area_gain']))
        for row in csvrows(p.parent/'transitions.csv'):
            recomputed=float(row['exploration_gain_m2'])/10-.05*float(row['travel_distance_m'])-.2*float(row['terrain_cost_risk_m'])-2*(row['execution_failure']=='True')+float(row['success_bonus'])
            reward_errors.append(dict(phase=phase,run_id=p.parent.name,step=int(row['step']),
                online=float(row['reward']),recomputed=recomputed,error=abs(float(row['reward'])-recomputed)))
        grouped=collections.defaultdict(list)
        for row in csvrows(p.parent/'target_refresh.csv'):grouped[row['step']].append(row)
        for step,rows in grouped.items():
            stamps=[float(r['stamp']) for r in rows]
            refresh.append(dict(phase=phase,run_id=p.parent.name,step=step,
                duration=stamps[-1]-stamps[0],max_gap=max([b-a for a,b in zip(stamps,stamps[1:])] or [0]),
                fixed_target=len({(r['node_id'],r['x'],r['y']) for r in rows})==1))
    phases={}
    for phase in ('train','eval','random'):
        rows=[e for e in episodes if e['phase']==phase]
        phases[phase]=dict(episodes=len(rows),**{k:statistics.mean(e[k] for e in rows) if rows else None for k in
            ('reward','known_area_gain','distance','terrain_cost','success_proxy')},
            transitions=sum(e['transitions'] for e in rows),decisions=sum(e['decision_transitions'] for e in rows))
    updates=[read(p)['metrics'] for p in sorted((root/'updates').glob('update*.json'))]
    finite=bool(updates) and all(v is None or math.isfinite(v) for u in updates for v in u.values())
    before=read(root/'checkpoint_before_eval.json');after=read(root/'checkpoint_after_eval.json')
    eval_audits=[read(p) for p in root.glob('eval/*/ppo_episode_audit.json')]
    frozen=before==after and all(x['audit_start']==x['audit_end'] and
        x['audit_start']['model_parameter_sha256']==before['model_parameter_sha256'] for x in eval_audits)
    preference=[];argmax_ok=True
    for p in root.glob('eval/*/audit_events.jsonl'):
        for line in p.read_text().splitlines():
            e=json.loads(line)
            if e['kind']!='action':continue
            k=len(e['candidate_ids']);pos=e['candidate_ids'].index(e['node_id']);probs=e['probabilities']
            argmax_ok &= probs[pos]>=max(probs)-1e-7
            if k>=2:preference.append(dict(run_id=p.parent.name,step=e['step'],candidate_count=k,
                node_id=e['node_id'],probability=probs[pos],uniform=1/k,entropy=e['entropy'],
                nonuniform=probs[pos]-1/k>.05))
    gates=dict(A=phases['train']['transitions']>=128,B=phases['train']['decisions']>=50,
        C=not mask_errors and sum(e['mask_violations'] for e in episodes)==0,
        D=finite,E=before['file_sha256']==after['file_sha256'] and before['checkpoint_update_count']>0,
        F=frozen and len(eval_audits)==5,G=phases['eval']['reward']>phases['random']['reward'],
        H=phases['eval']['known_area_gain']>=phases['random']['known_area_gain'],
        I=all(i['passed'] for i in infra) and phases['eval']['episodes']==5 and phases['random']['episodes']==5,
        J=sum(e['nonuniform'] for e in preference)>=2 and argmax_ok)
    summary=dict(verdict='PASS' if all(gates.values()) else 'FAIL',gates=gates,phases=phases,
        candidate_distribution=dict(total_distribution),rollout_updates=len(updates),
        reward_max_error=max([r['error'] for r in reward_errors] or [0]),
        mask_errors=mask_errors,eval_frozen=frozen,preferences=preference,
        note='J预定为至少2个多候选状态的最大概率超过均匀概率0.05；所有A-J通过才宣布资格通过；不宣称统计显著。')
    if summary['reward_max_error']>1e-6 or not argmax_ok:
        summary['verdict']='FAIL'
    output_csv(root/'episode_summary.csv',episodes);output_csv(root/'transition_summary.csv',actions)
    output_csv(root/'training_metrics.csv',updates);output_csv(root/'reward_audit.csv',reward_errors)
    write(root/'infrastructure_audit.json',infra);write(root/'target_refresh_audit.json',refresh)
    write(root/'overall_summary.json',summary)
    print(json.dumps(summary,indent=2,ensure_ascii=False))

if __name__=='__main__':main()
