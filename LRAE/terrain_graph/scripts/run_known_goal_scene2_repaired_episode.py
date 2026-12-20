#!/usr/bin/env python3
"""Scene 2 专用 1.5 m 安全图试验入口；原 Scene 1/2 入口保持原样。"""

from pathlib import Path
import sys


def main():
    original = Path(__file__).with_name('run_known_goal_episode.py')
    source = original.read_text(encoding='utf-8')
    # 通用入口已按 task_config 选择 Scene 2 和 1.5 m 专用闭环。
    sys.argv.extend((
        '--task-config',
        str(original.parent.parent / 'config/known_goal_scene2_visual.yaml'),
    ))
    scope = {'__name__': '__main__', '__file__': str(original)}
    exec(compile(source, str(original), 'exec'), scope)


if __name__ == '__main__':
    main()
