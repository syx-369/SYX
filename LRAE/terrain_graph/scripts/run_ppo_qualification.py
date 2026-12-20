#!/usr/bin/env python3
"""串行真实采集、跨回合 on-policy rollout、批量 PPO 与冻结评估。"""
import argparse
import csv
import hashlib
import json
import pathlib
import subprocess
import sys
import time
import torch
import yaml
from terrain_graph.drl_model import GraphPointerActorCritic
from terrain_graph.ppo_training import PPOTrainer, PPOConfig
from terrain_graph.ppo_buffer import RolloutBuffer, RolloutTransition

PACKAGE = pathlib.Path(__file__).resolve().parents[1]

def write(path, value):
    path.parent.mkdir(parents=True,exist_ok=True)
    tmp=path.with_suffix('.tmp')
    tmp.write_text(json.dumps(value,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
    tmp.replace(path)

def read(path): return json.loads(path.read_text())
def sha(path): return hashlib.sha256(path.read_bytes()).hexdigest()

def make_trainer(training=True):
    config=yaml.safe_load((PACKAGE/'config/terrain_graph_ppo_v1.yaml').read_text())
    original=yaml.safe_load((PACKAGE/'config/terrain_graph_drl_v0.yaml').read_text())
    torch.set_num_threads(1);torch.manual_seed(config['ppo']['seed'])
    return PPOTrainer(GraphPointerActorCritic(5,**original['network']),PPOConfig(**config['ppo']),training=training)

def episode(root,phase,index,checkpoint):
    directory=root/phase/('{}{:02d}'.format(phase,index))
    if (directory/'run_metadata.json').exists():
        if read(directory/'run_metadata.json')['status']!='VALID':
            raise RuntimeError('保留并停止于无效回合，不自动覆盖/重试: '+str(directory))
        return directory
    command=['/usr/bin/python3',str(PACKAGE/'scripts/run_ppo_episode.py'),
        '--scene','1','--run-dir',str(directory),'--seed','4777','--episode-index',str(index),
        '--checkpoint',str(checkpoint),'--max-wall-time','1200']
    if phase=='random':command+=['--policy-mode','random']
    elif phase in ('train','smoke'):command+=['--training']
    else:command+=['--deterministic']
    subprocess.run(command,check=True)
    time.sleep(2)
    return directory

def collect(directory):
    return [RolloutTransition.from_dict(json.loads(line)) for line in
            (directory/'rollout.jsonl').read_text().splitlines() if line.strip()]

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--root',required=True)
    parser.add_argument('--smoke',action='store_true');args=parser.parse_args()
    root=pathlib.Path(args.root).resolve();root.mkdir(parents=True,exist_ok=True)
    checkpoint=root/'checkpoints/ppo.pt';t=make_trainer()
    if checkpoint.exists():meta=t.load(str(checkpoint))
    else:
        meta={'consumed_episodes':[]};t.save(str(checkpoint),meta)
    if args.smoke:
        directory=episode(root,'smoke',1,checkpoint)
        rows=collect(directory);summary=read(directory/'episode_summary.json')
        passed=(summary['error'] is None and summary['action_mask_violations']==0 and
                (len(rows)>=4 or summary['finish_reason'] in ('NO_CANDIDATE_TIMEOUT','SAFE_STOP','HORIZON')))
        write(root/'smoke_summary.json',dict(passed=passed,transitions=len(rows),
            checkpoint_unchanged=summary['audit_start']==summary['audit_end'],summary=summary))
        return 0 if passed else 2
    protocol=yaml.safe_load((PACKAGE/'config/terrain_graph_ppo_v1.yaml').read_text())
    write(root/'protocol.json',dict(configuration=protocol,scene=1,spawn=[-14,-14,.3],
        success_early_stop=False, reward_success_semantics='保持原公式，每个完成动作按当前 success proxy 计算 bonus',
        batch_rule='总数 >=64 且 K>=2 数 >=32；仅回合之间更新，保留全部样本',
        stop_rule='至少128条且至少50条决策且至少2批更新，或80回合上限；不挑选/删除零动作回合'))
    buffer=RolloutBuffer();all_rows=[];episodes=[]
    consumed=set(meta.get('consumed_episodes',[]))
    for index in range(1,protocol['qualification']['max_episodes']+1):
        directory=episode(root,'train',index,checkpoint)
        rows=collect(directory);all_rows.extend(rows);episodes.append(str(directory))
        if str(directory) not in consumed:
            for row in rows: buffer.add(row)
        if buffer.ready(t.config.rollout_size,t.config.minimum_decisions):
            batch_rows=[r.to_dict() for r in buffer.transitions]
            metrics=t.update_rollout(buffer)
            consumed.update(episodes)
            batch=root/'updates'/('update{:02d}.json'.format(t.rollout_update_count))
            write(batch,dict(metrics=metrics,transitions=batch_rows))
            t.save(str(checkpoint),dict(consumed_episodes=sorted(consumed)))
            print('PPO UPDATE '+json.dumps(metrics),flush=True)
        decisions=sum(len(r.observation.candidates)>=2 for r in all_rows)
        progress=dict(episodes=index,transitions=len(all_rows),decision_transitions=decisions,
            rollout_updates=t.rollout_update_count,optimizer_updates=t.update_count,
            pending_transitions=len(buffer.transitions),pending_decisions=buffer.decision_count)
        write(root/'progress.json',progress);print('PROGRESS '+json.dumps(progress),flush=True)
        if len(all_rows)>=128 and decisions>=50 and t.rollout_update_count>=2:break
    write(root/'untrained_tail.json', [r.to_dict() for r in buffer.transitions])
    before=dict(file_sha256=sha(checkpoint),**t.audit_state())
    write(root/'checkpoint_before_eval.json',before)
    for phase in ('eval','random'):
        for index in range(1,6):episode(root,phase,index,checkpoint)
    write(root/'checkpoint_after_eval.json',dict(file_sha256=sha(checkpoint),**t.audit_state()))
    print('采集和5+5评估完成；请运行离线完整审计。',flush=True)
    return 0

if __name__=='__main__':sys.exit(main())
