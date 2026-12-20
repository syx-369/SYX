#!/usr/bin/env python3
"""离线数学、变长图、安全掩码及 checkpoint 回归测试。"""
import unittest
import tempfile
import dataclasses
import math
try:
    import torch
    import numpy as np
    from terrain_graph.drl_model import GraphPointerActorCritic
    from terrain_graph.drl_observation import PolicyNode, PolicyEdge, ObservationConfig, build_observation
    from terrain_graph.ppo_training import PPOTrainer, PPOConfig, clipped_policy_loss
    from terrain_graph.ppo_buffer import RolloutTransition, RolloutBuffer, gae
    from terrain_graph.ppo_environment import PPOEnvironment
    from terrain_graph.drl_environment import RewardConfig, EpisodeConfig
except ImportError:
    torch = None


def graph(k=3):
    nodes = [PolicyNode(i, float(i), float(i%2), .5, .2, False) for i in range(k+1)]
    # visited、低 utility、高 risk、不可达节点全部保留在图而不在 mask。
    nodes += [PolicyNode(90,2,2,.5,.2,True),PolicyNode(91,2,3,0,.2,False),
              PolicyNode(92,3,3,.5,.9,False),PolicyNode(93,3,4,.5,.2,False)]
    edges = [PolicyEdge(0,n.node_id,1,.2,.2,True) for n in nodes[1:] if n.node_id!=93]
    return build_observation(nodes,edges,(0,0),ObservationConfig())


def trainer():
    torch.set_num_threads(1)
    torch.manual_seed(4777)
    return PPOTrainer(GraphPointerActorCritic(5), PPOConfig())


def transition(t, o, reward=1., episode='test'):
    a=t.select_action(o)
    return RolloutTransition(o,a.node_id,o.candidate_indices[a.action_position],a.action_position,
        float(a.log_probability),float(a.value),reward,True,True,None,0.,'REACHED',.2,1.,
        t.audit_state()['model_parameter_sha256'],episode)


@unittest.skipIf(torch is None,'requires PTV3 Torch')
class PPOTests(unittest.TestCase):
    def test_gae_terminal_and_truncation(self):
        t=trainer(); a=transition(t,graph(2))
        a=dataclasses.replace(a,value=2.,reward=1.,done=False,terminated=False,next_value=3.)
        b=dataclasses.replace(a,value=3.,reward=2.,done=True,terminated=True,next_value=100.)
        adv,ret=gae([a,b],.9,.8)
        np.testing.assert_allclose(adv,[.98,-1],atol=1e-6)
        np.testing.assert_allclose(ret,[2.98,2],atol=1e-6)
        trunc=dataclasses.replace(b,terminated=False,next_value=4.)
        self.assertAlmostEqual(float(gae([trunc],.9,.8)[0][0]),2.6,places=5)
        self.assertAlmostEqual(float(gae([b,a],.9,.8)[0][0]),-1.)

    def test_ratio_clip_value_entropy(self):
        old=torch.tensor([0.,0.]); new=torch.log(torch.tensor([1.5,.5]))
        loss,ratios=clipped_policy_loss(new,old,torch.tensor([1.,-1.]),.2)
        self.assertAlmostEqual(float(loss),-.2,places=6)
        self.assertTrue(torch.allclose(ratios,torch.tensor([1.5,.5])))
        self.assertEqual(float(.5*(torch.tensor(3.)-1).pow(2)),2.)
        self.assertAlmostEqual(float(torch.distributions.Categorical(logits=torch.zeros(5)).entropy()),math.log(5),places=6)

    def test_mask_1000_samples_variable_graphs(self):
        t=trainer()
        for k in [1,2,5]:
            o=graph(k)
            for _ in range(334):
                a=t.select_action(o)
                self.assertIn(a.node_id,range(1,k+1))
                self.assertFalse(a.log_probability.requires_grad)

    def test_stable_mapping_and_frozen_snapshot(self):
        t=trainer(); o=graph(5); row=transition(t,o)
        b=RolloutBuffer();b.add(row)
        restored=RolloutTransition.from_dict(row.to_dict())
        self.assertEqual(restored,row)
        perm=list(reversed(range(len(o.node_ids))))
        inverse={old:new for new,old in enumerate(perm)}
        reordered=dataclasses.replace(o,node_ids=tuple(o.node_ids[i] for i in perm),
            node_features=tuple(o.node_features[i] for i in perm),
            adjacency=tuple(tuple(o.adjacency[i][j] for j in perm) for i in perm),
            current_index=inverse[o.current_index],
            candidate_indices=tuple(inverse[i] for i in o.candidate_indices),
            candidates=tuple(dataclasses.replace(c,node_index=inverse[c.node_index]) for c in o.candidates))
        changed=dataclasses.replace(row,observation=reordered,local_index=inverse[row.local_index])
        changed.validate()
        self.assertEqual(b.transitions[0].observation,o)
        with self.assertRaises(ValueError):
            dataclasses.replace(changed,local_index=row.local_index).validate()

    def test_update_shuffle_checkpoint_and_eval(self):
        t=trainer();b=RolloutBuffer()
        for i in range(64): b.add(transition(t,graph([1,2,5][i%3]),float(i%3)))
        before=t.audit_state()
        metrics=t.update_rollout(b)
        self.assertTrue(all(np.isfinite(v) for v in metrics.values() if v is not None))
        self.assertEqual(t.update_count,32)
        self.assertNotEqual(before['model_parameter_sha256'],t.audit_state()['model_parameter_sha256'])
        for order in t.last_epoch_orders: self.assertEqual(sorted(order),list(range(64)))
        self.assertNotEqual(t.last_epoch_orders[0],t.last_epoch_orders[1])
        with tempfile.TemporaryDirectory() as d:
            t.save(d+'/model.pt'); other=trainer();other.load(d+'/model.pt')
            self.assertEqual(other.audit_state(),t.audit_state())
            other.training=False;start=other.audit_state();other.select_action(graph(),True)
            self.assertEqual(start,other.audit_state())
            with self.assertRaises(RuntimeError):other.update_rollout(b)

    def test_batch_and_policy_version_guard(self):
        t=trainer();b=RolloutBuffer();row=transition(t,graph())
        b.add(row)
        with self.assertRaises(ValueError): t.update_rollout(b)
        with self.assertRaises(ValueError): b.add(dataclasses.replace(row,policy_hash='different'))
        with self.assertRaises(RuntimeError):t.update(None)

    def test_success_does_not_end_horizon(self):
        e=PPOEnvironment(ObservationConfig(),RewardConfig(),EpisodeConfig(16,300,150))
        e.known_area_m2=200
        self.assertFalse(e.is_done(2)[0]);self.assertTrue(e.is_done(2)[1]['success'])
        e.steps=16;self.assertTrue(e.is_done(2)[0])


if __name__=='__main__': unittest.main()
