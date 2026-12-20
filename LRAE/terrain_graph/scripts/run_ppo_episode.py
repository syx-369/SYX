#!/usr/bin/env python3
"""PPO 单回合启动入口，复用原仿真启动和清理逻辑。"""
import sys
from run_drl_episode import main

if __name__=='__main__':
    sys.exit(main(['--closed-launch','ppo_closed_loop.launch','--max-steps','16',
                   '--max-sim-time','300']+sys.argv[1:]))
