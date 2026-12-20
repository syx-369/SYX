#!/usr/bin/env python3
"""Replay identical occupancy snapshots through three graph builders (no policy)."""
import argparse
import csv
import time

import numpy as np
import rosbag
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

from terrain_graph.core import TerrainGrid, build_graph
from terrain_graph.frontier import is_execution_safe
from terrain_graph.sampled_graph import SampledGraph


def measure(grid, model):
    start = time.perf_counter()
    graph = model.build(grid) if model else build_graph(grid)
    ms = 1000 * (time.perf_counter() - start)
    idx = {n.node_id: k for k, n in enumerate(graph.nodes)}
    edges = [
        (idx[e.from_id], idx[e.to_id])
        for e in graph.edges
        if is_execution_safe(e.blocked, e.unknown_ratio, 0.3)
    ]
    largest = int(bool(idx))
    if edges:
        mat = coo_matrix(
            (np.ones(len(edges)), tuple(zip(*edges))), shape=(len(idx), len(idx))
        )
        _, labels = connected_components(mat, directed=False)
        largest = int(max(np.bincount(labels)))
    return len(idx), len(edges), largest, round(ms, 2)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag")
    parser.add_argument("output")
    parser.add_argument("--stride", type=int, default=100)
    args = parser.parse_args()
    if args.stride < 1:
        parser.error("stride must be positive")
    models = [None, SampledGraph("random"), SampledGraph("adaptive")]
    topic = "/plane_OccMap"
    with rosbag.Bag(args.bag, "r") as bag, open(args.output, "x", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            (
                "index",
                "stamp",
                "mode",
                "nodes",
                "safe_edges",
                "largest_component",
                "graph_ms",
            )
        )
        last = bag.get_message_count(topic_filters=[topic]) - 1
        for i, (_, msg, t) in enumerate(bag.read_messages(topics=[topic])):
            if i % args.stride and i != last:
                continue
            m = msg.info
            grid = TerrainGrid(
                m.origin.position.x,
                m.origin.position.y,
                m.resolution,
                m.width,
                m.height,
                msg.data,
            )
            for model in models:
                writer.writerow(
                    (
                        i,
                        t.to_sec(),
                        model.mode if model else "grid",
                        *measure(grid, model),
                    )
                )


if __name__ == "__main__":
    main()
