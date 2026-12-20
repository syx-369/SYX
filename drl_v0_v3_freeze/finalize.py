"""离线整理固定 v3 实验的证据；不改变训练或仿真。"""
import collections
import csv
import hashlib
import json
import math
import pathlib
import re
import statistics

repo=pathlib.Path('/home/ni/SYX/LRAE')
root=repo/'terrain_graph/artifacts/drl_v0_overfit/scene1_seed4777_v3'
freeze=pathlib.Path('/home/ni/SYX/drl_v0_v3_freeze')

def read(p): return json.loads(p.read_text())
def dump(p,x): p.write_text(json.dumps(x,indent=2,ensure_ascii=False)+'\n')
def rows(p): return list(csv.DictReader(p.open()))
def digest(p): return hashlib.sha256(p.read_bytes()).hexdigest()

overall=read(root/'overall_summary.json')
infra=[]
for directory in sorted(p.parent for p in root.glob('*/*/run_metadata.json')):
    meta=read(directory/'run_metadata.json')
    summary=read(directory/'episode_summary.json')
    runtime=rows(directory/'runtime.csv')
    cycles=rows(directory/'goal_cycles.csv')
    log=(directory/'logs/closed_loop_console.log').read_text(errors='replace')
    live_failures=[line for line in log.splitlines() if
                  re.search(r'process has died.*exit code [1-9]|policy error:|ModuleNotFoundError|Segmentation fault',line)]
    controllers=meta.get('controller_states_at_ready',{})
    rates={k:max((float(r.get(k,0)) for r in runtime),default=0)
           for k in ('velodyne_hz_sim','registered_hz_sim','plane_hz_sim',
                     'informative_graph_hz_sim','local_planner_hz_sim')}
    stale=[c['cancel_reason'] for c in cycles if 'stale' in c['cancel_reason']]
    spawn=[]
    for p in (directory/'logs/ros').glob('*/*spawn*stdout.log'):
        spawn += [line for line in p.read_text(errors='replace').splitlines() if 'Spawn status:' in line]
    valid=(meta['status']=='VALID' and summary['error'] is None and
           len(controllers)==5 and all(x=='running' for x in controllers.values()) and
           all(v>0 for v in rates.values()) and not live_failures and not stale)
    infra.append(dict(run_id=directory.name,phase=directory.parent.name,passed=valid,
        controllers=controllers,max_observed_topic_rates=rates,stale_reasons=stale,
        live_process_failures=live_failures,spawn_status=spawn,
        final_episode_reason=summary['finish_reason'],
        execution_reasons=collections.Counter(c['cancel_reason'] for c in cycles),
        elapsed_sim_time=summary['episode_sim_duration_s']))
dump(root/'infrastructure_audit.json',dict(passed=all(r['passed'] for r in infra),episodes=infra,
    interpretation='使用控制器 ready 状态、运行期 topic 频率、执行原因及非零进程退出交叉核验。仿真关闭后的服务断开不计运行期策略失败；spawn 服务超时如发生则保留原始行并结合控制器/传感器后续就绪判断。'))
checkpoint=read(root/'checkpoint_audit.json')
before=read(root/'checkpoint_before_eval.json')
after=read(root/'checkpoint_after_eval.json')
keys=('file_sha256','model_sha256','optimizer_sha256','checkpoint_update_count','optimizer_update_count')
disk_unchanged=all(before[k]==after[k] for k in keys)
checkpoint.update(before_eval=before,after_eval=after,disk_unchanged=disk_unchanged)
checkpoint['passed'] = checkpoint['passed'] and disk_unchanged
dump(root/'checkpoint_audit.json',checkpoint)
trans=rows(root/'transition_summary.csv')
mask=read(root/'action_mask_audit.json')
stale=read(root/'stale_target_audit.json')
independent_masks=[]
for p in root.glob('*/*/audit_events.jsonl'):
    for line in p.read_text().splitlines():
        event=json.loads(line)
        if event['kind']!='action': continue
        o=event['observation']; seen={o['current_index']}; queue=list(seen)
        while queue:
            i=queue.pop()
            for j,connected in enumerate(o['adjacency'][i]):
                if connected and j not in seen: seen.add(j);queue.append(j)
        legal=all(i in seen and i!=o['current_index'] and
                  o['node_features'][i][2]>.1 and o['node_features'][i][3]==0 and
                  o['node_features'][i][4]<.8 for i in o['candidate_indices'])
        mapping=[o['node_ids'][i] for i in o['candidate_indices']]==event['candidate_ids']
        independent_masks.append(dict(run_id=p.parent.name,step=event['step'],
                                       reachable_and_thresholds=legal,stable_id_mapping=mapping))
mask['independent_graph_checks']=independent_masks
mask['independent_passed']=all(x['reachable_and_thresholds'] and x['stable_id_mapping'] for x in independent_masks)
violations=sum(int(read(p)['action_mask_violations']) for p in root.glob('*/*/episode_summary.json'))
mask['online_violations']=violations
mask['online_checks']=sum(int(read(p)['action_mask_checks']) for p in root.glob('*/*/episode_summary.json'))
mask['counts_match']=mask['checks']==mask['online_checks']
dump(root/'action_mask_audit.json',mask)
manifest=read(freeze/'manifest.json')
changed=[p for p,h in manifest.items() if digest(repo/p)!=h]
baseline=read(repo/'terrain_graph/config/greedy_terrain_v1_manifest.json')['baseline_files_sha256']
baseline_changed=[p for p,h in baseline.items() if digest(repo/p)!=h]
dump(root/'source_audit.json',dict(source_snapshot=str(freeze),changed_files=changed,
    baseline_changed=baseline_changed,commit=(freeze/'git_log.txt').read_text().splitlines()[0]))
overall['gates']['E'] = overall['gates']['E'] and violations==0 and mask['counts_match'] and mask['independent_passed']
overall['gates']['F'] = checkpoint['passed']
overall['gates']['I'] = len(infra)==18 and all(i['passed'] for i in infra)
overall['verdict']='PASS' if all(v is True for v in overall['gates'].values()) and not changed and not baseline_changed else 'FAIL'
overall['source_unchanged']=not changed and not baseline_changed
overall['failed_gates']=[k for k,v in overall['gates'].items() if v is not True]
overall['note']='固定 3/12/3 小样本单场景验收；所有失败保留，不进行统计显著性或泛化声明。'
train=[r for r in trans if r['phase']=='train']
evals=[r for r in trans if r['phase']=='eval' and int(r['candidate_count'])>1]
overall['policy_preferences']=dict(multi_candidate_eval_actions=len(evals),
    chosen_nodes=[int(r['node_id']) for r in evals],
    chosen_probabilities=[float(r['chosen_probability']) for r in evals],
    entropy=[float(r['entropy']) for r in evals],
    uniform_probabilities=[1/int(r['candidate_count']) for r in evals])
overall['training_diagnostics']=dict(real_transitions=len(train),
    finite_metrics=all(math.isfinite(float(r[k])) for r in train for k in
                       ('policy_loss','value_loss','total_loss','grad_norm')),
    min_grad_norm=min((float(r['grad_norm']) for r in train),default=None),
    max_grad_norm=max((float(r['grad_norm']) for r in train),default=None),
    update_count=before['checkpoint_update_count'],
    expected_update_count=len(train)*8)
overall['terrain_penalty_nonzero_transitions']=sum(float(r['terrain_penalty'])<0 for r in rows(root/'reward_audit.csv'))
overall['zero_action_episodes']=[str(p.parent.relative_to(root)) for p in root.glob('*/*/episode_summary.json') if read(p)['episode_steps']==0]
active_stats={}
for phase in ('random','train','eval'):
    data=[read(p) for p in root.glob(phase+'/*/episode_summary.json') if read(p)['episode_steps']>0]
    active_stats[phase]={'episodes':len(data),'mean_reward':statistics.mean(d['episode_reward'] for d in data) if data else None}
for name,ids in [('train_first6',range(1,7)),('train_last6',range(7,13))]:
    data=[read(root/'train'/('train%02d'%i)/'episode_summary.json') for i in ids]
    data=[d for d in data if d['episode_steps']>0]
    active_stats[name]={'episodes':len(data),'mean_reward':statistics.mean(d['episode_reward'] for d in data) if data else None}
overall['supplemental_active_only_not_used_for_gates']=active_stats
dump(root/'overall_summary.json',overall)

# 仅生成两张标准研究图，PNG 与原始 CSV 一起保存。
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
curve=rows(root/'training_curve.csv')
fig,axes=plt.subplots(2,1,figsize=(9,6),sharex=True)
for phase,color in [('random','gray'),('train','tab:blue'),('eval','tab:green')]:
    data=[r for r in curve if r['phase']==phase]
    for ax,key in zip(axes,['episode_reward','known_area_gain_m2']):
        ax.plot([int(r['episode_index']) for r in data],[float(r[key]) for r in data],'o-',label=phase,color=color)
axes[0].set_ylabel('Episode reward'); axes[0].legend()
axes[1].set_ylabel('Known area gain (m2)');axes[1].set_xlabel('Episode')
axes[1].axhline(150,color='k',ls='--',lw=1)
fig.tight_layout();fig.savefig(root/'episode_curves.png',dpi=160);plt.close(fig)
fig,axes=plt.subplots(2,1,figsize=(9,6),sharex=True)
for phase,color in [('train','tab:blue'),('eval','tab:green')]:
    data=[(i,r) for i,r in enumerate(trans) if r['phase']==phase and int(r['candidate_count'])>1]
    axes[0].plot([i for i,r in data],[float(r['entropy']) for i,r in data],'o',label=phase,color=color)
    axes[1].plot([i for i,r in data],[float(r['chosen_probability']) for i,r in data],'o',color=color)
axes[0].set_ylabel('Selection entropy');axes[0].legend()
axes[1].set_ylabel('Chosen probability');axes[1].set_xlabel('Transition index (multi-candidate only)')
fig.tight_layout();fig.savefig(root/'policy_preferences.png',dpi=160);plt.close(fig)
print(json.dumps(overall,indent=2,ensure_ascii=False))
