import json
import math
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from terrain_graph.full_exploration import (FullExplorationCoverage,
                                            MapToWorld, ReferenceMask)


class FullExplorationTest(unittest.TestCase):
    def reference(self):
        return ReferenceMask('unit_scene', -1.0, -1.0, 1.0, 3, 2,
                             (1, 1, 1, 1, 0, 0), (0, 0))

    def test_rolling_windows_accumulate_without_counting_outside(self):
        metric = FullExplorationCoverage(self.reference())
        self.assertEqual(metric.update(-1, -1, 1, 2, 2,
                                       [0, 0, -1, -1], 1), 0.5)
        self.assertEqual(metric.update(0, -1, 1, 3, 2,
                                       [0, 0, 0, -1, -1, 0], 2), 0.75)
        self.assertFalse(metric.complete)
        self.assertEqual(metric.update(-1, 0, 1, 1, 1, [0], 3), 1.0)
        self.assertTrue(metric.complete)
        self.assertEqual(metric.first_complete_time_s, 3)
        metric.update(-1, -1, 1, 1, 1, [-1], 4)
        self.assertEqual(metric.coverage, 1.0)
        self.assertEqual(metric.first_complete_time_s, 3)

    def test_disconnected_or_unvalidated_mask_is_rejected(self):
        with self.assertRaisesRegex(ValueError, 'disconnected'):
            FullExplorationCoverage(ReferenceMask(
                'unit_scene', 0, 0, 1, 3, 1, (1, 0, 1), (0, 0)))
        with self.assertRaisesRegex(ValueError, 'traversable'):
            FullExplorationCoverage(ReferenceMask(
                'unit_scene', 0, 0, 1, 1, 1, (0,), (0, 0)))

    def test_misaligned_map_and_time_regression_are_rejected(self):
        metric = FullExplorationCoverage(self.reference())
        with self.assertRaisesRegex(ValueError, 'aligned'):
            metric.update(-0.5, -1, 1, 1, 1, [0], 1)
        metric.update(-1, -1, 1, 1, 1, [0], 2)
        with self.assertRaisesRegex(ValueError, 'timestamp'):
            metric.update(-1, -1, 1, 1, 1, [0], 1)

    def test_ros_float32_resolution_rounding_is_accepted(self):
        reference = ReferenceMask('unit_scene', -0.3, 0, 0.3, 2, 1,
                                  (1, 1), (0, 0))
        metric = FullExplorationCoverage(reference)
        self.assertEqual(metric.update(-0.30000001192092896, 0,
                                       0.30000001192092896, 2, 1,
                                       [0, 0], 1), 1.0)
        with self.assertRaisesRegex(ValueError, 'resolution'):
            metric.update(-0.3, 0, 0.31, 2, 1, [0, 0], 2)

    def test_world_reference_uses_paired_odom_transform(self):
        transform = MapToWorld.from_pose_pair(
            (10, 20, 0), (0, 0, math.sin(math.pi/4), math.cos(math.pi/4)),
            (0, 0, 0), (0, 0, 0, 1))
        self.assertAlmostEqual(transform.tx, 10)
        self.assertAlmostEqual(transform.ty, 20)
        self.assertAlmostEqual(transform.apply(0.5, 0.5)[0], 9.5)
        reference = ReferenceMask('unit_scene', 9, 20, 1, 1, 1,
                                  (1,), (0, 0))
        metric = FullExplorationCoverage(reference)
        self.assertEqual(metric.update(0, 0, 1, 1, 1, [0], 1,
                                       map_to_world=transform), 1.0)

    def test_json_loading_requires_frozen_mask_fields(self):
        payload = dict(scene_id='unit_scene', origin_x=-1, origin_y=-1,
                       resolution=1, width=3, height=2,
                       traversable=[1, 1, 1, 1, 0, 0], spawn_cell=[0, 0])
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'mask.json')
            with open(path, 'w', encoding='utf-8') as stream:
                json.dump(payload, stream)
            self.assertEqual(ReferenceMask.from_json(path).area_m2, 4.0)


if __name__ == '__main__':
    unittest.main()
