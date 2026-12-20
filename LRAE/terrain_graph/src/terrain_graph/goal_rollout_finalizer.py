"""独立到达监视器确认回合结束后，修正最后一条已保存 PPO transition。"""

from copy import deepcopy


def finalize_goal_rollout(rows, reward_terms, finish_reason, arrival_bonus):
    """返回新列表、奖励增量和是否修改；输入原始记录不变。"""
    if not rows:
        return rows, reward_terms, 0.0, False
    if len(rows) != len(reward_terms):
        raise ValueError('rollout 与奖励明细条数不一致')
    result = deepcopy(rows)
    terms = deepcopy(reward_terms)
    last = result[-1]
    if any(item['done'] for item in result[:-1]):
        raise ValueError('同一回合的非末尾 transition 已结束')
    if not last['done']:
        last['done'] = True
    terminal = finish_reason in ('GOAL_REACHED', 'SAFE_STOP', 'NO_CANDIDATE_TIMEOUT')
    if terminal:
        last['terminated'] = True
        last['next_value'] = 0.0
        last['next_observation'] = None
    reward_delta = 0.0
    if finish_reason == 'GOAL_REACHED' and not terms[-1].get('arrival', 0.0):
        reward_delta = float(arrival_bonus)
        terms[-1]['arrival'] = reward_delta
        last['reward'] = float(last['reward']) + reward_delta
    changed = result != rows or terms != reward_terms
    return result, terms, reward_delta, changed
