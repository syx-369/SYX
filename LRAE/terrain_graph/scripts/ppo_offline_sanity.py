#!/usr/bin/env python3
"""独立人工三候选 bandit sanity，绝不混入真实 qualification 数据。"""
import json
import pathlib
import sys
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[1]/'test'))
from test_ppo_training import trainer, graph, transition
from terrain_graph.ppo_buffer import RolloutBuffer
from dataclasses import replace

def main():
    t=trainer();o=graph(3);history=[]
    for iteration in range(31):
        action=t.select_action(o,True)
        probability=action.probabilities[1]
        history.append(dict(iteration=iteration,probability_B=probability))
        if probability>.9: break
        if iteration==30: break
        buffer=RolloutBuffer()
        for _ in range(64):
            row=transition(t,o)
            buffer.add(replace(row,reward=1. if row.node_id==2 else 0.))
        metrics=t.update_rollout(buffer)
        history[-1]['update']=metrics
    print(json.dumps(dict(passed=probability>.9,history=history),indent=2))
    return 0 if probability>.9 else 1

if __name__=='__main__':sys.exit(main())
