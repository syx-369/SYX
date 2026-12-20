import importlib.util
import json
from pathlib import Path
import tempfile
import unittest
from unittest import mock

import rospy
from nav_msgs.msg import OccupancyGrid, Odometry
from std_msgs.msg import String


SCRIPT = (Path(__file__).resolve().parents[1] / 'scripts' /
          'full_exploration_monitor_node.py')
SPEC = importlib.util.spec_from_file_location('coverage_monitor_tested', SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class CoverageMonitorTest(unittest.TestCase):
    def test_map_and_path_are_recorded_without_changing_ros(self):
        with tempfile.TemporaryDirectory() as directory:
            mask_path = Path(directory) / 'mask.json'
            mask_path.write_text(json.dumps({
                'scene_id': '1', 'origin_x': 0, 'origin_y': 0,
                'resolution': 1, 'width': 2, 'height': 2,
                'traversable': [1, 1, 1, 1], 'spawn_cell': [0, 0]}))
            with mock.patch.object(rospy, 'Subscriber') as subscriber:
                with mock.patch.object(rospy, 'on_shutdown') as register:
                    monitor = MODULE.CoverageMonitor(
                        str(mask_path), directory, 0.95, '1', 0.5, 0.5)
                    register.assert_called_once()
            self.assertEqual(subscriber.call_count, 2)
            monitor.execution_callback(
                String(data='{"total_travel_distance": 2.0}'))
            grid = OccupancyGrid()
            grid.header.stamp = rospy.Time.from_sec(4)
            grid.info.origin.position.x = 0
            grid.info.origin.position.y = 0
            grid.info.resolution = 1
            grid.info.width = 2
            grid.info.height = 2
            grid.data = [0, 0, 0, 0]
            monitor.map_callback(grid)
            result = json.loads(
                (Path(directory) / 'full_coverage.json').read_text())
            self.assertEqual(result['status'], 'OBSERVED')
            self.assertEqual(result['coverage'], 1.0)
            self.assertEqual(result['first_complete_sim_time_s'], 4)
            self.assertEqual(result['first_complete_path_length_m'], 2.0)
            self.assertEqual(result['map_count'], 1)
            monitor.on_shutdown()
            last_map = json.loads((Path(directory) /
                                   'full_coverage_last_map.json').read_text())
            self.assertEqual(last_map['data'], [0, 0, 0, 0])
            known = json.loads((Path(directory) /
                                'full_coverage_known_indices.json').read_text())
            self.assertEqual(known['known_reference_indices'], [0, 1, 2, 3])

    def test_world_reference_requires_paired_odom_alignment(self):
        with tempfile.TemporaryDirectory() as directory:
            mask_path = Path(directory) / 'world_mask.json'
            mask_path.write_text(json.dumps({
                'scene_id': '1', 'frame_id': 'world',
                'origin_x': -14.5, 'origin_y': -14.5,
                'resolution': 1, 'width': 2, 'height': 2,
                'traversable': [1, 1, 1, 1], 'spawn_cell': [0, 0]}))
            with mock.patch.object(rospy, 'Subscriber') as subscriber:
                with mock.patch.object(rospy, 'on_shutdown'):
                    monitor = MODULE.CoverageMonitor(
                        str(mask_path), directory, 0.95, '1', -14, -14)
            self.assertEqual(subscriber.call_count, 4)
            self.assertEqual(monitor.snapshot()['status'],
                             'WAITING_FOR_ALIGNMENT')
            raw = Odometry()
            raw.header.stamp = rospy.Time.from_sec(1)
            raw.pose.pose.position.x = -14
            raw.pose.pose.position.y = -14
            raw.pose.pose.position.z = 0.3
            raw.pose.pose.orientation.w = 1
            local = Odometry()
            local.header.stamp = rospy.Time.from_sec(1)
            local.pose.pose.orientation.w = 1
            monitor.map_odom_callback(local)
            monitor.world_odom_callback(raw)
            self.assertEqual(monitor.alignment_pairs, 1)
            self.assertAlmostEqual(monitor.map_to_world.tx, -14)
            grid = OccupancyGrid()
            grid.header.stamp = rospy.Time.from_sec(2)
            grid.info.origin.position.x = -0.5
            grid.info.origin.position.y = -0.5
            grid.info.resolution = 1
            grid.info.width = 2
            grid.info.height = 2
            grid.data = [0, 0, 0, 0]
            monitor.map_callback(grid)
            result = monitor.snapshot()
            self.assertEqual(result['status'], 'OBSERVED')
            self.assertEqual(result['coverage'], 1.0)
            monitor.on_shutdown()
            self.assertEqual(json.loads((Path(directory) /
                'full_coverage_last_map.json').read_text())
                ['map_to_world']['tx'], -14)


if __name__ == '__main__':
    unittest.main()
