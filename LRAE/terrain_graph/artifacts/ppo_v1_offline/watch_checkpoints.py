"""只读监测资格验证 checkpoint，保留每个版本供事后概率重算；不训练。"""
import hashlib
import json
import pathlib
import shutil
import time

root = pathlib.Path('/home/ni/SYX/LRAE/terrain_graph/artifacts/ppo_v1_qualification/scene1_seed4777')
versions = root / 'checkpoint_versions'
versions.mkdir(exist_ok=True)
source = root / 'checkpoints/ppo.pt'
while True:
    if source.exists():
        payload = source.read_bytes()
        digest = hashlib.sha256(payload).hexdigest()
        target = versions / (digest + '.pt')
        if not target.exists():
            target.write_bytes(payload)
            print(json.dumps({'checkpoint_sha256': digest, 'captured_unix': time.time()}), flush=True)
    if (root / 'checkpoint_after_eval.json').exists():
        break
    time.sleep(5)
