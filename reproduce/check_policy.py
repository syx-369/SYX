"""Offline, inference only. Compare frozen weights and all saved scene 1 actions."""
import json
import sys
from pathlib import Path
import torch

sys.path.append("/usr/lib/python3/dist-packages")
from terrain_graph.ppo_buffer import observation_from_dict
from terrain_graph.goal_ppo_training_v3 import make_goal_ppo_v3_trainer

root = Path(__file__).resolve().parents[1] / "LRAE/terrain_graph/artifacts"
episode = root / "nav3d/cloud1/episode"
audit = json.loads((episode / "ppo_goal_audit.json").read_text())
trainer = make_goal_ppo_v3_trainer(seed=7602, training=False, device="cpu")
trainer.load(
    str(root / "known_goal_v31_guard_hold_qualification_20261013/frozen/after.pt"),
    load_optimizer=False,
)
if trainer.audit_state()["model_parameter_sha256"] != audit["policy_hash"]:
    raise ValueError("Different frozen policy")
results = []
for line in (episode / "rollout.jsonl").read_text().splitlines():
    r = json.loads(line)
    action = trainer.select_action(
        observation_from_dict(r["observation"]), deterministic=True
    )
    results.append((r["node_id"], action.node_id))
print("Recorded and inferred node IDs:", results)
if len(results) != 7 or any(i != j for i, j in results):
    raise ValueError("Decision replay mismatch")
print("Frozen policy OK, PyTorch", torch.__version__)
