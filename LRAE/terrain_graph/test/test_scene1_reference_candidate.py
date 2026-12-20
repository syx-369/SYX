"""离线 COLLADA/SDF 坐标链测试；用带 NumPy/Shapely 的 Conda Python 运行。"""

import json
import math
from pathlib import Path
import sys
import unittest

import numpy as np

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / 'scripts'))
sys.path.insert(0, str(PACKAGE / 'src'))
from build_scene1_reference_candidate import apply_matrix, pose_matrix, world_meshes
from terrain_graph.full_exploration import ReferenceMask


class Scene1ReferenceCandidateTest(unittest.TestCase):
    def test_sdf_pose_rotation_and_translation(self):
        matrix = pose_matrix('2 3 4 0 0 {}'.format(math.pi / 2))
        self.assertTrue(np.allclose(
            apply_matrix(np.array([[1., 0., 0.]]), matrix),
            [[2., 4., 4.]], atol=1e-9))

    def test_world_collision_meshes_and_generated_mask(self):
        world = PACKAGE.parent / 'simworld/worlds/map_scene_1.world'
        meshes, hashes = world_meshes(world)
        ground = [points for name, points, _ in meshes if name == 'map_yewai']
        self.assertEqual(len(ground), 1)
        self.assertEqual(len(hashes), 5)
        self.assertAlmostEqual(ground[0][:, 0].min(), -16.3125, places=4)
        self.assertAlmostEqual(ground[0][:, 0].max(), 16.3916586, places=4)
        candidate = (PACKAGE / 'artifacts/full_exploration_scene1/'
                     'reference_candidate_v3_world/reference_candidate.json')
        if candidate.is_file():
            payload = json.loads(candidate.read_text())
            self.assertEqual(payload['validation_status'],
                             'PROVISIONAL_GEOMETRY_AUDIT')
            self.assertEqual(payload['frame_id'], 'world')
            self.assertEqual(payload['collision_mesh_sha256'], hashes)
            reference = ReferenceMask.from_json(candidate)
            self.assertEqual(reference.cell_count, 8582)


if __name__ == '__main__':
    unittest.main()
