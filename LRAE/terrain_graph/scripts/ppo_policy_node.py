#!/usr/bin/env python3
"""复用 DRL 的 ROS 执行链；只采集冻结 PPO rollout，更新在回合之间执行。"""
import torch
import json
import math
import os
import sys
from dataclasses import fields
# catkin devel wrapper 不导出被包装脚本的类，显式从实际源码目录导入。
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from drl_policy_node import TerrainGraphDRLPolicyNode, atomic_json, rospy
from terrain_graph.ppo_environment import PPOEnvironment
from terrain_graph.ppo_training import PPOTrainer, PPOConfig
from terrain_graph.ppo_buffer import RolloutTransition


class PPOPolicyNode(TerrainGraphDRLPolicyNode):
    environment_class = PPOEnvironment

    def __init__(self):
        self.awaiting = None
        self.rollouts = []
        self.candidate_histogram = dict.fromkeys(('K=0','K=1','K=2','K=3~5','K>5'), 0)
        super().__init__()

    def make_trainer(self, model, config, device):
        values = {f.name: rospy.get_param('~ppo/'+f.name, f.default) for f in fields(PPOConfig)}
        values['seed'] = self.seed
        return PPOTrainer(model, PPOConfig(**values), device, self.training)

    def _save_checkpoint(self):
        # ROS 进程只推理与收集，绝不覆盖主训练器 checkpoint。
        return

    def _flush_transition(self, next_observation, done, terminated):
        if self.awaiting is None:
            return
        observation, action, result, evidence = self.awaiting
        node_id = result.info['action_node_id']
        position = [c.node_id for c in observation.candidates].index(node_id)
        value = float(action.value.cpu()) if action else 0.0
        logp = float(action.log_probability.cpu()) if action else -math.log(len(observation.candidates))
        next_value = self.trainer.state_value(next_observation) if self.trainer and not terminated else 0.0
        transition = RolloutTransition(observation, node_id, observation.candidate_indices[position],
            position, logp, value, result.reward, done, terminated, next_observation, next_value,
            result.info['outcome'], evidence['selected_candidate']['path_mean_risk'],
            result.info['reward_terms']['exploration_gain_raw_m2'],
            self.audit_start['model_parameter_sha256'] if self.trainer else 'random', self.output_dir)
        transition.validate()
        with open(os.path.join(self.output_dir, 'rollout.jsonl'), 'a') as stream:
            stream.write(json.dumps(transition.to_dict())+'\n')
        self.rollouts.append(transition)
        self.awaiting = None

    def _select_and_publish(self, observation):
        self._flush_transition(observation, False, False)
        k = len(observation.candidates)
        bucket = 'K=1' if k==1 else 'K=2' if k==2 else 'K=3~5' if k<=5 else 'K>5'
        self.candidate_histogram[bucket] += 1
        self.selected_observation = observation
        super()._select_and_publish(observation)

    def _complete_pending(self, outcome):
        self._publish_invalid_target('waiting for next PPO action')
        self._update_environment_state()
        result = self.environment.complete_step(outcome, str(self.execution_state.get('reason','')))
        self.awaiting = (self.selected_observation, self.pending_policy, result, self.action_evidence)
        metrics = dict(policy_loss=0., value_loss=0., entropy=self.action_evidence['entropy'],
                       advantage=0., grad_norm=0., update_epochs=0,
                       critic_value=self.action_evidence['critic_value'])
        self._record_transition(result, metrics)
        self.pending_policy = self.pending_started_wall = self.pending_target_message = None
        if result.done or outcome=='SAFE_STOP':
            self._finish_episode(result.info, 'SAFE_STOP' if outcome=='SAFE_STOP' else 'HORIZON')

    def _finish_episode(self, info, reason):
        if self.finished:
            return
        if reason=='NO_CANDIDATE_TIMEOUT':
            self.candidate_histogram['K=0'] += 1
        try:
            next_observation = self.environment.get_observation() if self.initialized else None
        except ValueError:
            next_observation = None
        terminated = reason not in ('HORIZON',)
        self._flush_transition(next_observation, True, terminated)
        # 即使没有动作也落盘，不能删除 K=0 episode。
        path = os.path.join(self.output_dir,'rollout.jsonl')
        if not os.path.exists(path):
            open(path,'a').close()
        gain = self.known_area_m2-self.environment.initial_known_area_m2 if self.initialized else 0
        info = dict(info or {})
        info['terminal'] = dict(info.get('terminal',{}), success=gain>=150.)
        atomic_json(os.path.join(self.output_dir,'ppo_episode_audit.json'), dict(
            transitions=len(self.rollouts), decision_transition_count=sum(
                len(t.observation.candidates)>=2 for t in self.rollouts),
            candidate_distribution=self.candidate_histogram,
            candidate_distribution_unit='每次实际选点及每次无候选终止，不按 timer 重复计数',
            audit_start=self.audit_start, audit_end=self.trainer.audit_state() if self.trainer else None,
            horizon=dict(max_steps=self.episode_config.max_steps,max_sim_time= self.episode_config.max_sim_time_s),
            success_early_stop=False))
        super()._finish_episode(info, reason)

    def timer_callback(self, event):
        # 原 v0 仅动作结束时检查时间；v1 明确在 300 s 截断正在执行的动作。
        with self._lock:
            if self.initialized and not self.finished:
                elapsed = self._sim_time()-self.environment.started_sim_time_s
                if elapsed >= self.episode_config.max_sim_time_s:
                    if self.environment.pending is not None:
                        self.execution_state = dict(self.execution_state, reason='qualification horizon')
                        self._complete_pending('TRUNCATED')
                    else:
                        self._finish_episode({'terminal':{'time_limit':True}},'HORIZON')
                    return
        super().timer_callback(event)


if __name__=='__main__':
    torch.set_num_threads(1)
    rospy.init_node('terrain_graph_drl_policy')
    PPOPolicyNode()
    rospy.spin()
