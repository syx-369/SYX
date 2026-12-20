"""PPO-v2.2 checkpoint 隔离；PPO 数学与 v2.1 完全一致。"""

from terrain_graph.ppo_training_v21 import PPOV21Trainer


class PPOV22Trainer(PPOV21Trainer):
    checkpoint_version = 'Terrain-Graph-PPO-v2.2'
