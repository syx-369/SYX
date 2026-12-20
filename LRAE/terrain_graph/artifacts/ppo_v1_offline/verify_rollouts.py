"""独立证据复核：无需 ROS，不更新模型，不改变已冻结实验代码。"""
import collections
import csv
import hashlib
import json
import math
import pathlib
import sys
import torch
sys.path.insert(0, '/home/ni/SYX/LRAE/terrain_graph/scripts')
from run_ppo_qualification import make_trainer
from terrain_graph.ppo_buffer import RolloutTransition, gae
from terrain_graph.drl_training import observation_tensors

root=pathlib.Path('/home/ni/SYX/LRAE/terrain_graph/artifacts/ppo_v1_qualification/scene1_seed4777')
models={}
for p in (root/'checkpoint_versions').glob('*.pt'):
    trainer=make_trainer(False)
    trainer.load(str(p), False)
    models[trainer.audit_state()['model_parameter_sha256']]=trainer
checks=[]
for path in sorted(root.glob('*/*/rollout.jsonl')):
    if not (path.parent/'episode_summary.json').exists():continue
    attempted=set()
    rows=[RolloutTransition.from_dict(json.loads(line)) for line in path.read_text().splitlines()]
    csv_rows=list(csv.DictReader((path.parent/'transitions.csv').open()))
    for index,t in enumerate(rows):
        t.validate();o=t.observation
        reachable={o.current_index};queue=list(reachable)
        while queue:
            i=queue.pop()
            for j,edge in enumerate(o.adjacency[i]):
                if edge and j not in reachable:reachable.add(j);queue.append(j)
        expected={i for i in reachable if i!=o.current_index and o.node_ids[i] not in attempted and
                  o.node_features[i][3]==0 and o.node_features[i][2]>.1 and o.node_features[i][4]<.8}
        entry=dict(episode=path.parent.name,phase=path.parent.parent.name,step=index+1,
                   candidate_set_exact=expected==set(o.candidate_indices),
                   repeated_node=t.node_id in attempted,policy_hash=t.policy_hash)
        attempted.add(t.node_id)
        trainer=models.get(t.policy_hash)
        if trainer:
            f,a,c=observation_tensors(o,trainer.device)
            with torch.no_grad():
                logits,value=trainer.model(f,a,o.current_index,c)
                dist=torch.distributions.Categorical(logits=logits)
                lp=dist.log_prob(torch.tensor(t.action_position))
            entry.update(log_probability_error=abs(float(lp)-t.old_log_probability),
                value_error=abs(float(value)-t.value),
                next_value_error=abs((trainer.state_value(t.next_observation) if not t.terminated else 0)-t.next_value))
        elif t.policy_hash=='random':
            entry['log_probability_error']=abs(t.old_log_probability+math.log(len(o.candidates)))
        else:entry['missing_checkpoint_version']=True
        entry['next_matches_next_action']=(t.done or index+1==len(rows) or t.next_observation==rows[index+1].observation)
        entry['last_is_done']=index!=len(rows)-1 or t.done
        entry['truncated_missing_observation']=t.done and not t.terminated and t.next_observation is None
        r=csv_rows[index]
        summary=json.loads((path.parent/'episode_summary.json').read_text())
        known_after=float(r['known_area_m2'])
        expected_bonus=5.0 if known_after-summary['known_area_start_m2']>=150.0 else 0.
        expected_reward=max(t.known_area_gain,0)/10-.05*float(r['travel_distance_m'])-.2*t.path_risk*float(r['travel_distance_m'])-2.*(r['execution_failure']=='True')+expected_bonus
        entry['reward_error']=abs(expected_reward-t.reward)
        entry['success_bonus_error']=abs(expected_bonus-float(r['success_bonus']))
        checks.append(entry)
source=pathlib.Path('/home/ni/SYX/ppo_v1_qualification_freeze')
manifest=json.loads((source/'manifest.json').read_text())
repo=pathlib.Path('/home/ni/SYX/LRAE')
changed=[p for p,h in manifest.items() if hashlib.sha256((repo/p).read_bytes()).hexdigest()!=h]
result=dict(transitions=len(checks),checkpoint_versions=len(models),source_changed=changed,checks=checks)
result['passed']=bool(checks) and not changed and all(
    c['candidate_set_exact'] and not c['repeated_node'] and c['next_matches_next_action'] and
    c['last_is_done'] and not c.get('missing_checkpoint_version',False) and
    all(c.get(k,0)<1e-5 for k in ('log_probability_error','value_error','next_value_error','reward_error','success_bonus_error'))
    for c in checks)
(root/'independent_rollout_audit.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps({k:v for k,v in result.items() if k!='checks'}))
