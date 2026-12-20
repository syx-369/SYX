#!/usr/bin/env python3
"""PPO-v2 单回合入口；仿真、执行和清理逻辑继续复用已验证的 runner。"""

import sys

from run_drl_episode import main


if __name__ == '__main__':
    sys.exit(main([
        '--closed-launch', 'ppo_closed_loop_v2.launch',
        '--max-steps', '16', '--max-sim-time', '300'] + sys.argv[1:]))
