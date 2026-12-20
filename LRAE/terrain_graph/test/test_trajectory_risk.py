"""不依赖 ROS 的轨迹地形风险单元测试。"""

import math
import unittest

from terrain_graph.core import TerrainGrid
from terrain_graph.trajectory_risk import TrajectoryRiskAccumulator


class TrajectoryRiskTests(unittest.TestCase):
    def setUp(self):
        self.grid = TerrainGrid(-1, 0, 1, 4, 1, [0, 49, -1, 100])
        self.metric = TrajectoryRiskAccumulator(max_map_age_s=5)
        self.metric.set_map(self.grid, 10, 'map')
        self.metric.reset(-0.5, 0.5, 10, 'map')

    def test_known_unknown_blocked_and_integral(self):
        self.metric.add_pose(1.0, 0.5, 11, 'map')
        self.metric.add_pose(2.5, 0.5, 12, 'map')
        result = self.metric.snapshot()
        self.assertAlmostEqual(result['distance_m'], 3)
        self.assertAlmostEqual(result['known_distance_m'], 2)
        self.assertAlmostEqual(result['unknown_distance_m'], 1)
        self.assertAlmostEqual(result['blocked_distance_m'], .5)
        self.assertAlmostEqual(result['risk_integral_m'], 1)
        self.assertAlmostEqual(result['risk_per_known_m'], .5)
        self.assertEqual(result['max_risk'], 1)

    def test_stale_map_not_assumed_safe(self):
        self.metric.add_pose(.5, .5, 20, 'map')
        result = self.metric.snapshot()
        self.assertEqual(result['stale_map_distance_m'], 1)
        self.assertEqual(result['unknown_distance_m'], 1)
        self.assertIsNone(result['risk_per_known_m'])

    def test_frame_mismatch_not_assumed_safe(self):
        self.metric.reset(-.5, .5, 10, 'odom')
        self.metric.add_pose(.5, .5, 11, 'odom')
        result = self.metric.snapshot()
        self.assertEqual(result['frame_mismatch_distance_m'], 1)
        self.assertEqual(result['unknown_distance_m'], 1)

    def test_jump_backward_time_and_nonfinite_are_ignored(self):
        self.metric.add_pose(3, .5, 11, 'map')
        self.metric.add_pose(3, .5, 10, 'map')
        self.metric.add_pose(math.nan, .5, 12, 'map')
        result = self.metric.snapshot()
        self.assertEqual(result['distance_m'], 0)
        self.assertEqual(result['ignored_jump_count'], 1)
        self.assertEqual(result['ignored_time_count'], 1)
        self.assertEqual(result['ignored_invalid_count'], 1)

    def test_no_map_counts_unknown(self):
        metric = TrajectoryRiskAccumulator()
        metric.reset(0, 0, 1, 'map')
        metric.add_pose(1, 0, 2, 'map')
        self.assertEqual(metric.snapshot()['unknown_distance_m'], 1)


if __name__ == '__main__':
    unittest.main()
