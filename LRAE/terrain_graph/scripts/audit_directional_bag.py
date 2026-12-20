#!/usr/bin/env python3
"""Compare scalar and directional searches on identical recorded graphs."""
import csv
from dataclasses import replace
import json
import math
from pathlib import Path
import sys

import rosbag
from terrain_graph.drl_observation import (
    _astar,
    _path_details,
    _safe_adjacency,
    nodes_from_message,
    edges_from_message,
    ObservationConfig,
)


def audit(folder):
    maps = {}
    rows = fitted = increased = 0
    with (folder / "episode/direction_edges.csv").open() as stream:
        for r in csv.DictReader(stream):
            rows += 1
            fitted += int(bool(r["pitch"]))
            increased += int(float(r["mean"]) > float(r["mean0"]) + 1e-6)
            maps.setdefault(round(float(r["stamp"]), 5), {})[
                (int(r["src"]), int(r["dst"]))
            ] = tuple(float(r[k]) for k in ["mean0", "max0", "mean", "max"])
    cfg = ObservationConfig(path_planner="terrain_astar")
    matched = frames = 0
    tests = []
    ids = []
    with rosbag.Bag(str(folder / "navigation.bag")) as bag:
        for topic, m, t in bag.read_messages():
            if topic.endswith("execution_state"):
                ids = json.loads(m.data)["active_path_node_ids"]
            if not topic.endswith("informative_graph") or not m.edges:
                continue
            frames += 1
            values = maps[round(m.header.stamp.to_sec(), 5)]
            nodes = {n.node_id: n for n in nodes_from_message(m.nodes)}
            edges = edges_from_message(m.edges)
            baseline = []
            for e in edges:
                old, peak, mean, high = values[e.from_id, e.to_id]
                assert abs(e.mean_risk - mean) < 1e-6 and abs(e.max_risk - high) < 1e-6
                baseline.append(replace(e, mean_risk=old, max_risk=peak))
                matched += 1
            if len(ids) < 2 or not {ids[0], ids[-1]}.issubset(nodes):
                continue
            paths = []
            for options in (baseline, edges):
                adj, _ = _safe_adjacency(nodes, options)
                cost, prev, pe = _astar(adj, nodes, ids[0], ids[-1], cfg)
                if math.isfinite(cost):
                    paths.append(_path_details(ids[-1], ids[0], prev, pe)[0])
            if len(paths) == 2:
                tests.append(dict(stamp=t.to_sec(), scalar=paths[0], directional=paths[1]))
    report = dict(
        edge_observations=rows,
        fitted=fitted,
        increased=increased,
        recorded_edges_verified=matched,
        nonempty_graphs=frames,
        compared_snapshots=len(tests),
        different_paths=sum(r["scalar"] != r["directional"] for r in tests),
    )
    print(folder, report)
    (folder / "direction_audit.json").write_text(json.dumps(dict(**report, paths=tests), indent=2))


for arg in sys.argv[1:]:
    audit(Path(arg))
