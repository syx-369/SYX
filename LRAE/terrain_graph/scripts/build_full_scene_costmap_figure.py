#!/usr/bin/env python3
"""由仿真碰撞几何生成整场地形代价示意图；不属于机器人在线观测或评估结果。"""

import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use('Agg')
import matplotlib.tri as mtri
import numpy as np
from shapely.geometry import Polygon
from shapely.ops import unary_union
from shapely import vectorized
from nav_msgs.msg import OccupancyGrid

from build_scene1_reference_candidate import (
    apply_matrix, collada_meshes, model_path, pose_matrix, sha256)
from capture_terrain_costmap_figure import render


def load_mesh(source):
    if source.suffix.lower() != '.obj':
        return collada_meshes(source)
    points, faces = [], []
    with source.open(encoding='utf-8', errors='replace') as stream:
        for line in stream:
            fields = line.split()
            if not fields:
                continue
            if fields[0] == 'v':
                points.append([float(v) for v in fields[1:4]])
            elif fields[0] == 'f':
                indices = [int(v.split('/')[0]) for v in fields[1:]]
                indices = [v-1 if v > 0 else len(points)+v for v in indices]
                faces.extend((indices[0], indices[i], indices[i+1])
                             for i in range(1,len(indices)-1))
    if not points or not faces:
        raise ValueError('空 OBJ 碰撞网格: ' + str(source))
    return [(np.asarray(points), np.asarray(faces))]


def load_collisions(world_path):
    world = ET.parse(world_path).getroot().find('world')
    saved_poses = {m.get('name'): m.findtext('pose')
                   for m in world.findall('state/model')}
    cache, meshes, hashes = {}, [], {}
    box_faces = np.asarray([[0,1,3],[0,3,2],[4,6,7],[4,7,5],
                            [0,4,5],[0,5,1],[2,3,7],[2,7,6],
                            [0,2,6],[0,6,4],[1,5,7],[1,7,3]])
    for model in world.findall('model'):
        name = model.get('name')
        model_transform = pose_matrix(saved_poses.get(name, model.findtext('pose')))
        for link in model.findall('link'):
            link_transform = model_transform @ pose_matrix(link.findtext('pose'))
            for collision in link.findall('collision'):
                geometry = collision.find('geometry')
                transform = link_transform @ pose_matrix(collision.findtext('pose'))
                if geometry.find('mesh') is not None:
                    mesh = geometry.find('mesh')
                    uri = mesh.findtext('uri').strip()
                    source = model_path(uri)
                    if uri not in cache:
                        cache[uri] = load_mesh(source)
                        hashes[uri] = sha256(source)
                    scale = [float(v) for v in (mesh.findtext('scale') or '1 1 1').split()]
                    for points, faces in cache[uri]:
                        meshes.append((name, apply_matrix(
                            points, transform @ np.diag(scale + [1.])), faces))
                elif geometry.find('box') is not None:
                    size = np.asarray([float(v) for v in geometry.findtext('box/size').split()])
                    points = np.asarray([(x,y,z) for x in (-.5,.5)
                                         for y in (-.5,.5) for z in (-.5,.5)]) * size
                    meshes.append((name, apply_matrix(points, transform), box_faces))
                else:
                    raise ValueError('尚不支持的碰撞形状: ' + name)
    return meshes, hashes


def build(world_path, output, resolution):
    if output.exists() and any(output.iterdir()):
        raise ValueError('拒绝覆盖已有全场地图目录')
    output.mkdir(parents=True, exist_ok=True)
    meshes, hashes = load_collisions(world_path)
    ground_index = max((i for i,m in enumerate(meshes) if m[0] == 'map_yewai'),
                       key=lambda i: len(meshes[i][2]))
    _, vertices, faces = meshes[ground_index]
    faces = faces.copy()
    tri_xy = vertices[faces, :2]
    signed = ((tri_xy[:,1,0]-tri_xy[:,0,0])*(tri_xy[:,2,1]-tri_xy[:,0,1])
              -(tri_xy[:,1,1]-tri_xy[:,0,1])*(tri_xy[:,2,0]-tri_xy[:,0,0]))
    faces[signed < 0] = faces[signed < 0][:, [0,2,1]]
    if np.any(np.abs(signed) < 1e-12):
        raise ValueError('地表碰撞网格含退化 XY 三角形')
    triangulation = mtri.Triangulation(vertices[:,0], vertices[:,1], faces)
    interpolator = mtri.LinearTriInterpolator(triangulation, vertices[:,2])
    lower, upper = vertices[:,:2].min(0), vertices[:,:2].max(0)
    width, height = np.ceil((upper-lower) / resolution).astype(int)
    xx, yy = np.meshgrid(lower[0]+(np.arange(width)+.5)*resolution,
                         lower[1]+(np.arange(height)+.5)*resolution)
    elevation = np.ma.filled(interpolator(xx, yy), np.nan)
    # 与在线前端的半径 0.25 m / 0.1 m 采样思想一致；这里直接采样真实表面。
    oy, ox = np.meshgrid(np.arange(-2,3)*.1, np.arange(-2,3)*.1, indexing='ij')
    sample_x = xx[...,None] + ox.ravel()
    sample_y = yy[...,None] + oy.ravel()
    sample_z = np.ma.filled(interpolator(sample_x, sample_y), np.nan)
    valid = np.isfinite(sample_z)
    count = valid.sum(-1)
    points = np.stack((sample_x, sample_y, np.nan_to_num(sample_z)), axis=-1)
    mean = (points*valid[...,None]).sum(-2) / np.maximum(count[...,None],1)
    centered = (points-mean[...,None,:])*valid[...,None]
    covariance = np.einsum('...ni,...nj->...ij', centered, centered)
    covariance /= np.maximum(count[...,None,None],1)
    eigenvalues, eigenvectors = np.linalg.eigh(covariance)
    normals = eigenvectors[...,0]
    slope = np.degrees(np.arccos(np.clip(np.abs(normals[...,2]),0,1)))
    residual = np.maximum(eigenvalues[...,0],0)
    known = np.isfinite(elevation) & (count >= 10)
    risk = .8*(slope/40.) + .2*(residual/.01)
    risk[(slope >= 40.) | (residual >= .01)] = 1.
    risk = np.clip(risk,0,1)
    print('地表风险完成，正在投影场景碰撞体', flush=True)
    blocked = np.zeros_like(known)
    obstacle_stats = []
    for index, (name, points, collision_faces) in enumerate(meshes):
        if index == ground_index:
            continue
        triangles = points[collision_faces]
        centers = triangles[:,:,:2].mean(1)
        ground_z = np.ma.filled(interpolator(centers[:,0], centers[:,1]), np.nan)
        near_body = (np.isfinite(ground_z)
                     & (triangles[:,:,2].min(1) <= ground_z+.65)
                     & (triangles[:,:,2].max(1) >= ground_z+.05))
        polygons = [Polygon(triangle[:,:2]).buffer(resolution*.5)
                    for triangle in triangles[near_body]]
        if polygons:
            footprint = unary_union(polygons)
            affected = vectorized.contains(footprint,xx,yy) & known
            blocked |= affected
            obstacle_stats.append(dict(name=name, selected_triangles=int(near_body.sum()),
                                       occupied_cells=int(affected.sum())))
    risk[blocked] = 1.
    risk[~known] = np.nan
    raw = np.full(known.shape,-1,dtype=np.int16)
    raw[known] = np.minimum(98,np.floor(risk[known]*100)).astype(np.int16)
    raw[known & (risk >= 1.)] = 100
    np.savez_compressed(output/'full_scene_geometry.npz', elevation=elevation,
                        slope_deg=slope, plane_residual_m2=residual, risk=risk,
                        obstacle_mask=blocked, raw=raw, origin_xy=lower,
                        resolution=resolution)
    provenance = dict(
        status='OFFLINE_FULL_SCENE_ILLUSTRATION',
        scene_id=2, source_world=str(world_path.resolve()),
        world_sha256=sha256(world_path), collision_mesh_sha256=hashes,
        dimensions_m=(upper-lower).tolist(), bounds_xy=[lower.tolist(),upper.tolist()],
        resolution_m=resolution, known_cells=int(known.sum()),
        total_cells=int(known.size), coverage_fraction=float(known.mean()),
        risk_formula='0.8*slope/40deg + 0.2*plane_MSE/0.01m2; saturate if either threshold exceeded',
        ground_sampling='original collision triangles, local 5x5 samples at 0.1m, covariance plane fit',
        collision_rule='triangle projections intersecting ground+0.05..0.65m, buffered by half a raster cell',
        state_poses_used=True, obstacles=obstacle_stats,
        limitation='离线碰撞几何计算，未经过激光遮挡、噪声和在线体素化；不等于实际在线地图，不输入 PPO，不表示机器人完整探索过场景。')
    (output/'provenance.json').write_text(json.dumps(provenance,ensure_ascii=False,indent=2),encoding='utf-8')
    message = OccupancyGrid()
    message.header.frame_id='world'
    message.info.width=int(width)
    message.info.height=int(height)
    message.info.resolution=resolution
    message.info.origin.position.x=float(lower[0])
    message.info.origin.position.y=float(lower[1])
    message.info.origin.orientation.w=1.
    message.data=raw.flatten().tolist()
    render(message,output/'full_scene2_costmap','offline collision geometry',
           '场景二：全场地形通行代价图（离线几何计算）',full_extent=True)
    print(json.dumps({k:provenance[k] for k in ('dimensions_m','known_cells','total_cells','coverage_fraction')},ensure_ascii=False),flush=True)


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--world',type=Path,default=Path('simworld/worlds/map_scene_2.world'))
    parser.add_argument('--output-dir',type=Path,required=True)
    parser.add_argument('--resolution',type=float,default=.3)
    args=parser.parse_args()
    if args.resolution <= 0:
        raise SystemExit('resolution must be positive')
    build(args.world,args.output_dir,args.resolution)
