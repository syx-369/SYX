#!/usr/bin/env python3
"""PPO-v2.1 单回合入口。"""

import sys

from run_drl_episode import main


if __name__ == '__main__':
    sys.exit(main([
        '--closed-launch', 'ppo_closed_loop_v21.launch',
        '--max-steps', '16', '--max-sim-time', '300'] + sys.argv[1:]))
