#!/usr/bin/env python3
"""从已保存的在线 OccupancyGrid 快照做 PPO-v3 地图遮挡重建烟测。"""

import argparse
import gzip
import json
import os
from pathlib import Path

import numpy as np
import torch
from torch.nn import functional as F

from terrain_graph.core import TerrainGrid
from terrain_graph.drl_model_v3 import TerrainMapPretrainerV3
from terrain_graph.map_v3 import crop_terrain_patch


def load_patches(paths, stride=5, crops_per_snapshot=2, seed=4777):
    rng = np.random.RandomState(seed)
    patches = []
    for path in paths:
        with gzip.open(path, 'rt', encoding='utf-8') as stream:
            for index, line in enumerate(stream):
                if index % stride:
                    continue
                frame = json.loads(line)
                grid = TerrainGrid(
                    frame['origin_x'], frame['origin_y'],
                    frame['resolution'], frame['width'],
                    frame['height'], frame['data'])
                data = np.asarray(frame['data'], dtype=np.int16)
                known_safe = np.flatnonzero((data >= 0) & (data < 99))
                if not len(known_safe):
                    continue
                chosen = rng.choice(
                    known_safe, size=min(crops_per_snapshot, len(known_safe)),
                    replace=False)
                for cell in chosen:
                    row, col = divmod(int(cell), grid.width)
                    center = (
                        grid.origin_x + (col + 0.5) * grid.resolution,
                        grid.origin_y + (row + 0.5) * grid.resolution)
                    patch = torch.tensor(
                        crop_terrain_patch(grid, center),
                        dtype=torch.float32)
                    visible = F.avg_pool2d(
                        patch[:1].unsqueeze(0), 4, 4)
                    if int((visible >= .25).sum()) < 2:
                        continue
                    patches.append(patch)
    if not patches:
        raise ValueError('no useful observed map patches in snapshots')
    return torch.stack(patches)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--train-snapshot', action='append', required=True)
    parser.add_argument('--validation-snapshot', action='append', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--epochs', type=int, default=5)
    parser.add_argument('--batch-size', type=int, default=8)
    parser.add_argument('--snapshot-stride', type=int, default=5)
    parser.add_argument('--crops-per-snapshot', type=int, default=2)
    parser.add_argument('--seed', type=int, default=4777)
    parser.add_argument('--device', choices=('auto', 'cpu', 'cuda'),
                        default='auto')
    args = parser.parse_args()
    if min(args.epochs, args.batch_size, args.snapshot_stride,
           args.crops_per_snapshot) < 1:
        raise ValueError('training counts must be positive')
    train_sources = {str(Path(p).resolve()) for p in args.train_snapshot}
    val_sources = {str(Path(p).resolve()) for p in args.validation_snapshot}
    if train_sources & val_sources:
        raise ValueError('training/validation snapshot files overlap')
    destination = Path(args.output).resolve()
    if destination.exists():
        raise FileExistsError('refusing to overwrite pretraining checkpoint')
    torch.set_num_threads(1)
    torch.manual_seed(args.seed)
    train = load_patches(sorted(train_sources), args.snapshot_stride,
                         args.crops_per_snapshot, args.seed)
    validation = load_patches(
        sorted(val_sources), args.snapshot_stride,
        args.crops_per_snapshot, args.seed + 1)
    device = ('cuda' if args.device == 'auto' and
              torch.cuda.is_available() else
              'cpu' if args.device == 'auto' else args.device)
    if device == 'cuda' and not torch.cuda.is_available():
        raise RuntimeError('CUDA requested but unavailable')
    trainer = TerrainMapPretrainerV3().to(device)
    optimizer = torch.optim.AdamW(trainer.parameters(), lr=3e-4)
    history = []
    for epoch in range(args.epochs):
        trainer.train()
        order = torch.randperm(len(train))
        losses = []
        for indices in order.split(args.batch_size):
            image = train[indices].to(device)
            optimizer.zero_grad()
            loss = trainer.loss(image)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(trainer.parameters(), 1.0)
            optimizer.step()
            losses.append(float(loss.detach().cpu()))
        trainer.eval()
        with torch.no_grad():
            val_losses = [
                float(trainer.loss(images.to(device)).cpu())
                for images in validation.split(args.batch_size)]
        record = {
            'epoch': epoch + 1,
            'train_loss': float(np.mean(losses)),
            'validation_loss': float(np.mean(val_losses))}
        history.append(record)
        print(json.dumps(record, ensure_ascii=False), flush=True)
    destination.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        'version': 'Terrain-Map-SSL-v3',
        'map_encoder_state': trainer.map_encoder.state_dict(),
        'metadata': {
            'task': 'masked observed-cell traversability/risk reconstruction',
            'map_channels': ['observed', 'traversable', 'risk'],
            'patch_shape': [3, 32, 32],
            'train_sources': sorted(train_sources),
            'validation_sources': sorted(val_sources),
            'train_patches': len(train),
            'validation_patches': len(validation),
            'seed': args.seed, 'device': device,
            'history': history,
            'formal_result': False}}
    temporary = str(destination) + '.tmp'
    torch.save(payload, temporary)
    os.replace(temporary, destination)
    print('saved', destination, flush=True)


if __name__ == '__main__':
    main()
