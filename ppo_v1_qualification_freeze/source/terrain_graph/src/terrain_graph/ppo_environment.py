"""PPO qualification 只改变 horizon，不更改原 reward 计算。"""
from terrain_graph.drl_environment import TerrainGraphRLEnvironment


class PPOEnvironment(TerrainGraphRLEnvironment):
    def is_done(self, candidate_count=None, terminal_on_no_candidate=True):
        _, info = super().is_done(candidate_count, terminal_on_no_candidate)
        return (info['time_limit'] or info['step_limit'] or
                (terminal_on_no_candidate and info['no_candidate'])), info
