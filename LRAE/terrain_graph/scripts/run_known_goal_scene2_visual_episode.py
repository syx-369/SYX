#!/usr/bin/env python3
"""Scene 2 可视化试跑适配器；不改动 Scene 1 的既有实验入口。"""

from pathlib import Path
import sys


def main():
    original = Path(__file__).with_name('run_known_goal_episode.py')
    source = original.read_text(encoding='utf-8')
    substitutions = (
        ("if task['scene_id'] != 1 or task['map_prior'] != 'none':",
         "if task['scene_id'] != 2 or task['map_prior'] != 'none':"),
        ("'scene_id:=1',", "'scene_id:=2',"),
    )
    for old, new in substitutions:
        if source.count(old) != 1:
            raise RuntimeError('Scene 1 入口已变化，拒绝自动适配：{}'.format(old))
        source = source.replace(old, new, 1)
    sys.argv.extend((
        '--task-config',
        str(original.parent.parent / 'config/known_goal_scene2_visual.yaml'),
    ))
    scope = {'__name__': '__main__', '__file__': str(original)}
    exec(compile(source, str(original), 'exec'), scope)


if __name__ == '__main__':
    main()
