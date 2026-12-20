#!/usr/bin/env python3
"""Scene 4 可视化试跑适配器；保持 Scene 1 既有实验入口不变。"""

from pathlib import Path
import sys


def main():
    original = Path(__file__).with_name('run_known_goal_episode.py')
    source = original.read_text(encoding='utf-8')
    # 通用入口已按 task_config 选择 Scene 4。
    sys.argv.extend((
        '--task-config',
        str(original.parent.parent / 'config/known_goal_scene4_visual.yaml'),
    ))
    scope = {'__name__': '__main__', '__file__': str(original)}
    exec(compile(source, str(original), 'exec'), scope)


if __name__ == '__main__':
    main()
