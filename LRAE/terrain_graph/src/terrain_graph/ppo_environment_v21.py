"""PPO-v2.1 reward 语义：固定 horizon 中 success bonus 每回合只发一次。"""

from terrain_graph.ppo_environment import PPOEnvironment


class PPOV21Environment(PPOEnvironment):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.success_bonus_awarded = False

    def reset(self):
        self.success_bonus_awarded = False
        return super().reset()

    def compute_reward(self, outcome, finish, outcome_reason=''):
        award = bool(finish and not self.success_bonus_awarded)
        result = super().compute_reward(outcome, award, outcome_reason)
        if award:
            self.success_bonus_awarded = True
        return result
