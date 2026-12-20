#!/usr/bin/env python3
"""Scene 1 碰撞几何参考掩码候选；只供核验，绝不自动标为 VALIDATED。"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.interpolate import LinearNDInterpolator, NearestNDInterpolator
from scipy.ndimage import binary_erosion, label
from shapely.geometry import MultiPoint
from shapely import vectorized

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
from terrain_graph.full_exploration import ReferenceMask

NS = {'c': 'http://www.collada.org/2005/11/COLLADASchema'}
SPAWN = (-14.0, -14.0)


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def model_path(uri):
    if not uri.startswith('model://'):
        raise ValueError('unsupported collision URI: ' + uri)
    relative = uri[len('model://'):]
    for root in os.environ.get('GAZEBO_MODEL_PATH', '').split(':'):
        candidate = Path(root) / relative
        if root and candidate.is_file():
            return candidate
    raise FileNotFoundError('source benchmark_env.sh; missing ' + uri)


def pose_matrix(text):
    x, y, z, roll, pitch, yaw = [
        float(v) for v in (text or '0 0 0 0 0 0').split()]
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    result = np.eye(4)
    result[:3, :3] = rz @ ry @ rx
    result[:3, 3] = [x, y, z]
    return result


def apply_matrix(points, matrix):
    return (np.column_stack((points, np.ones(len(points)))) @ matrix.T)[:, :3]


def collada_meshes(path):
    root = ET.parse(path).getroot()
    if root.findtext('.//c:asset/c:up_axis', namespaces=NS) != 'Z_UP':
        raise ValueError('collision DAE is not Z_UP: ' + str(path))
    unit = root.find('.//c:asset/c:unit', NS)
    meter = float(unit.get('meter', '1')) if unit is not None else 1.0
    geometries = {}
    for geometry in root.findall('.//c:library_geometries/c:geometry', NS):
        mesh = geometry.find('c:mesh', NS)
        vertex = mesh.find('c:vertices/c:input', NS)
        source_id = vertex.get('source').lstrip('#')
        source = next(s for s in mesh.findall('c:source', NS)
                      if s.get('id') == source_id)
        stride = int(source.find('c:technique_common/c:accessor', NS)
                     .get('stride', '3'))
        raw = np.fromstring(source.findtext('c:float_array', namespaces=NS),
                            sep=' ')
        points = raw.reshape(-1, stride)[:, :3]
        faces = []
        for triangles in mesh.findall('c:triangles', NS):
            inputs = triangles.findall('c:input', NS)
            width = max(int(i.get('offset', '0')) for i in inputs) + 1
            vertex_offset = next(int(i.get('offset', '0')) for i in inputs
                                 if i.get('semantic') == 'VERTEX')
            indices = np.fromstring(
                triangles.findtext('c:p', namespaces=NS), sep=' ',
                dtype=np.int64)
            faces.append(indices.reshape(-1, 3, width)[:, :, vertex_offset])
        if not faces:
            raise ValueError('mesh has no triangles: ' + str(path))
        geometries[geometry.get('id')] = (points, np.vstack(faces))
    instances = []
    units = np.diag([meter, meter, meter, 1.0])

    def visit(node, parent):
        raw = node.findtext('c:matrix', namespaces=NS)
        local = np.array([float(v) for v in raw.split()]).reshape(4, 4) \
            if raw else np.eye(4)
        cumulative = parent @ local
        for item in node.findall('c:instance_geometry', NS):
            points, faces = geometries[item.get('url').lstrip('#')]
            instances.append((apply_matrix(points, units @ cumulative),
                              faces.copy()))
        for child in node.findall('c:node', NS):
            visit(child, cumulative)

    for scene in root.findall('.//c:library_visual_scenes/c:visual_scene', NS):
        for node in scene.findall('c:node', NS):
            visit(node, np.eye(4))
    if not instances:
        raise ValueError('no instanced geometry: ' + str(path))
    return instances


def world_meshes(world_path):
    world = ET.parse(world_path).getroot().find('world')
    result, hashes = [], {}
    for model in world.findall('model'):
        model_pose = pose_matrix(model.findtext('pose'))
        for link in model.findall('link'):
            link_pose = model_pose @ pose_matrix(link.findtext('pose'))
            for collision in link.findall('collision'):
                mesh = collision.find('geometry/mesh')
                if mesh is None:
                    raise ValueError('non-mesh collision needs separate audit')
                uri = mesh.findtext('uri').strip()
                source = model_path(uri)
                hashes[uri] = sha256(source)
                scale = [float(v) for v in
                         (mesh.findtext('scale') or '1 1 1').split()]
                if len(scale) != 3:
                    raise ValueError('invalid SDF mesh scale')
                matrix = (link_pose @ pose_matrix(collision.findtext('pose')) @
                          np.diag(scale + [1.0]))
                for points, faces in collada_meshes(source):
                    result.append((model.get('name'),
                                   apply_matrix(points, matrix), faces))
    return result, hashes


def disk(cells):
    y, x = np.mgrid[-cells:cells + 1, -cells:cells + 1]
    return x * x + y * y <= cells * cells


def build(world_path, output_dir, resolution, max_slope_deg,
          max_step_m, clearance_m, robot_height_m):
    if (resolution <= 0 or max_slope_deg <= 0 or max_step_m <= 0 or
            clearance_m <= 0 or robot_height_m <= 0):
        raise ValueError('reference generation parameters must be positive')
    meshes, hashes = world_meshes(world_path)
    ground = [m for m in meshes if m[0] == 'map_yewai']
    if len(ground) != 1:
        raise ValueError('expected one ground collision mesh')
    vertices = ground[0][1]
    lower = np.floor(vertices[:, :2].min(axis=0) / resolution) * resolution
    upper = np.ceil(vertices[:, :2].max(axis=0) / resolution) * resolution
    width, height = np.rint((upper - lower) / resolution).astype(int)
    columns, rows = np.meshgrid(np.arange(width), np.arange(height))
    xx = lower[0] + (columns + 0.5) * resolution
    yy = lower[1] + (rows + 0.5) * resolution
    interpolate = LinearNDInterpolator(
        vertices[:, :2], vertices[:, 2], fill_value=np.nan)
    elevation = interpolate(xx, yy)
    floor = np.isfinite(elevation)
    nearest = NearestNDInterpolator(vertices[:, :2], vertices[:, 2])
    filled = np.where(floor, elevation, nearest(xx, yy))
    dy, dx = np.gradient(filled, resolution)
    slope = np.degrees(np.arctan(np.hypot(dx, dy)))
    step = np.zeros_like(filled)
    for axis in (0, 1):
        delta = np.abs(np.diff(filled, axis=axis))
        if axis == 0:
            step[1:] = np.maximum(step[1:], delta)
            step[:-1] = np.maximum(step[:-1], delta)
        else:
            step[:, 1:] = np.maximum(step[:, 1:], delta)
            step[:, :-1] = np.maximum(step[:, :-1], delta)
    radius_cells = max(1, int(math.ceil(clearance_m / resolution)))
    interior = binary_erosion(floor, structure=disk(radius_cells))
    blocked = np.zeros_like(floor, dtype=bool)
    obstacle_rows = []
    for name, points, faces in meshes:
        if name == 'map_yewai':
            continue
        center = points.mean(axis=0)
        ground_z = float(interpolate(center[0], center[1]))
        if not math.isfinite(ground_z):
            ground_z = float(nearest(center[0], center[1]))
        heights = points[faces][:, :, 2]
        nearby = ((heights.min(axis=1) <= ground_z + robot_height_m) &
                  (heights.max(axis=1) >= ground_z + 0.02))
        if not nearby.any():
            obstacle_rows.append([name, 0, 0])
            continue
        footprint = MultiPoint(
            points[np.unique(faces[nearby].ravel()), :2]).convex_hull
        affected = vectorized.contains(footprint.buffer(clearance_m), xx, yy)
        blocked |= affected
        obstacle_rows.append([name, int(nearby.sum()), int(affected.sum())])
    feasible = (interior & (slope <= max_slope_deg) &
                (step <= max_step_m) & ~blocked)
    sx = int(math.floor((SPAWN[0] - lower[0]) / resolution))
    sy = int(math.floor((SPAWN[1] - lower[1]) / resolution))
    if not 0 <= sx < width or not 0 <= sy < height or not feasible[sy, sx]:
        raise ValueError('fixed spawn excluded by provisional thresholds')
    components, count = label(
        feasible, structure=np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]]))
    reachable = components == components[sy, sx]
    reference = ReferenceMask(
        '1', float(lower[0]), float(lower[1]), resolution,
        int(width), int(height), tuple(reachable.astype(int).ravel().tolist()),
        (sx, sy))
    reference.validate()
    output_dir.mkdir(parents=True, exist_ok=False)
    parameters = dict(resolution=resolution, max_slope_deg=max_slope_deg,
                      max_step_m=max_step_m, clearance_m=clearance_m,
                      robot_height_m=robot_height_m)
    audit = {
        'status': 'PROVISIONAL_GEOMETRY_AUDIT',
        'warning': 'not validated ground truth; never use in paper results',
        'ground_bounds_xyz': [vertices.min(axis=0).tolist(),
                              vertices.max(axis=0).tolist()],
        'floor_cells': int(floor.sum()),
        'interior_cells': int(interior.sum()),
        'slope_step_cells': int((interior & (slope <= max_slope_deg) &
                                  (step <= max_step_m)).sum()),
        'obstacle_cells': int(blocked.sum()),
        'feasible_cells': int(feasible.sum()),
        'reachable_cells': reference.cell_count,
        'disconnected_cells': int(feasible.sum()) - reference.cell_count,
        'component_count': int(count),
        'obstacles': obstacle_rows, 'parameters': parameters,
    }
    payload = dict(
        scene_id='1', frame_id='world',
        origin_x=reference.origin_x, origin_y=reference.origin_y,
        resolution=resolution, width=reference.width, height=reference.height,
        traversable=list(reference.traversable),
        spawn_cell=list(reference.spawn_cell),
        validation_status='PROVISIONAL_GEOMETRY_AUDIT',
        world_sha256=sha256(world_path), collision_mesh_sha256=hashes,
        generator_sha256=sha256(__file__), generation_parameters=parameters)
    (output_dir / 'reference_candidate.json').write_text(
        json.dumps(payload, ensure_ascii=False, indent=2) + '\n',
        encoding='utf-8')
    (output_dir / 'audit.json').write_text(
        json.dumps(audit, ensure_ascii=False, indent=2) + '\n',
        encoding='utf-8')
    fig, axes = plt.subplots(1, 3, figsize=(15, 5), constrained_layout=True)
    extent = [lower[0], lower[0] + width * resolution,
              lower[1], lower[1] + height * resolution]
    for axis, data, title, cmap in zip(
            axes, (slope, blocked, reachable),
            ('Terrain slope (degrees)', 'Inflated collision footprints',
             'Provisional spawn-connected mask'),
            ('magma', 'gray_r', 'Greens')):
        axis.imshow(data, origin='lower', extent=extent, cmap=cmap)
        axis.plot(*SPAWN, 'ro', markersize=4)
        axis.set(title=title, xlabel='x (m)', ylabel='y (m)')
        axis.set_aspect('equal')
    fig.savefig(output_dir / 'reference_candidate.png', dpi=160)
    plt.close(fig)
    return audit


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output-dir', required=True)
    parser.add_argument('--resolution', type=float, default=0.3)
    parser.add_argument('--max-slope-deg', type=float, default=25.0)
    parser.add_argument('--max-step-m', type=float, default=0.20)
    parser.add_argument('--clearance-m', type=float, default=0.55)
    parser.add_argument('--robot-height-m', type=float, default=0.50)
    args = parser.parse_args()
    world = Path(__file__).resolve().parents[2] / 'simworld/worlds/map_scene_1.world'
    print(json.dumps(build(
        world, Path(args.output_dir), args.resolution, args.max_slope_deg,
        args.max_step_m, args.clearance_m, args.robot_height_m),
        ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
