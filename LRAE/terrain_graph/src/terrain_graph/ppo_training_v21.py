"""PPO-v2.1 只隔离 checkpoint 版本；PPO 数学和网络完全复用 v2。"""

from terrain_graph.ppo_training_v2 import PPOV2Trainer


class PPOV21Trainer(PPOV2Trainer):
    checkpoint_version = 'Terrain-Graph-PPO-v2.1'
