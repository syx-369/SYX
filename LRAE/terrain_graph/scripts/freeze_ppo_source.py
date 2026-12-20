#!/usr/bin/env python3
"""将 PPO 实验前代码快照放在 ROS 包之外，避免重复发现 launch。"""
import hashlib
import json
import pathlib
import shutil
import subprocess
import sys

repo=pathlib.Path(__file__).resolve().parents[2]
dest=pathlib.Path(sys.argv[1]).resolve()
dest.mkdir(parents=True,exist_ok=False)
for name,args in [('status',['status','--short']),('log',['log','-1']),('diff',['diff'])]:
    (dest/('git_'+name+'.txt')).write_text(subprocess.check_output(['git','-C',str(repo)]+args,text=True))
manifest={}
for p in sorted((repo/'terrain_graph').rglob('*')):
    if not p.is_file() or 'artifacts' in p.parts or '__pycache__' in p.parts:continue
    rel=p.relative_to(repo);manifest[str(rel)]=hashlib.sha256(p.read_bytes()).hexdigest()
    target=dest/'source'/rel;target.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(p,target)
(dest/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
shutil.copyfile(repo/'terrain_graph/config/terrain_graph_ppo_v1.yaml',dest/'protocol.yaml')
