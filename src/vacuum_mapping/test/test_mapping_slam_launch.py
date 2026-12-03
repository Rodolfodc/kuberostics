"""launch_testing of mapping.launch.py in SLAM mode with the synthetic robot (no simulator): the real slam_toolbox,
map_saver, room_segmenter and lifecycle manager, at the slow rates of the simulator, with sim_slowdown 5.

Requirements: 003-R05 (/map latched and map -> my_robot_odom), R07 (save), R18, R26, R27, R30 (start pose recorded).
"""
import os
import tempfile
import unittest

os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
os.environ.pop('ROS_LOCALHOST_ONLY', None)

import launch_testing.actions  # noqa: E402
import numpy as np  # noqa: E402
import pytest  # noqa: E402
import yaml  # noqa: E402
from launch import LaunchDescription  # noqa: E402
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable  # noqa: E402
from launch.launch_description_sources import PythonLaunchDescriptionSource  # noqa: E402
from rclpy.qos import DurabilityPolicy  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402
from vacuum_interfaces.msg import Notification  # noqa: E402

from mapping_fixtures import ROOM, FakeRobot, Probe, isolation, launch_file, wait_for  # noqa: E402
from vacuum_mapping.map_io import read_map  # noqa: E402

MAPS_DIR = tempfile.mkdtemp(prefix='mapping_slam_')


@pytest.mark.launch_test
def generate_test_description():
    return LaunchDescription([
        *[SetEnvironmentVariable(k, v) for k, v in isolation().items()],
        IncludeLaunchDescription(PythonLaunchDescriptionSource(launch_file()),
                                 launch_arguments={'maps_dir': MAPS_DIR, 'sim_slowdown': '5.0'}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


class TestSlamMapping(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.probe = Probe(FakeRobot)
        cls.notifications = []
        cls.probe.node.create_subscription(Notification, '/myRobot/notifications', cls.notifications.append, 10)

    @classmethod
    def tearDownClass(cls):
        cls.probe.close()

    def occupied_near_walls(self):
        grid = self.probe.maps[-1]
        data = np.array(grid.data).reshape(grid.info.height, grid.info.width)
        rows, cols = np.nonzero(data > 50)
        x = grid.info.origin.position.x + (cols + 0.5) * grid.info.resolution
        y = grid.info.origin.position.y + (rows + 0.5) * grid.info.resolution
        return all(np.any(np.abs(axis - wall) < 0.15) for axis, wall in ((x, ROOM[1]), (y, ROOM[2]), (y, ROOM[3])))

    def test_003_R05_R07_R30_slam_builds_the_map_and_it_is_saved(self):
        probe = self.probe
        for name in ('slam_toolbox', 'map_saver', 'room_segmenter'):
            self.assertTrue(probe.is_active(name), f'{name} is not active')
        self.assertTrue(wait_for(lambda: probe.maps, 90.0), 'no /map: scans were dropped?')

        self.assertEqual(probe.publishers_of('/map'), ['slam_toolbox'])
        (info,) = probe.node.get_publishers_info_by_topic('/map')
        self.assertEqual(info.qos_profile.durability, DurabilityPolicy.TRANSIENT_LOCAL)
        self.assertTrue(wait_for(lambda: any(t.header.frame_id == 'map' and t.child_frame_id == 'my_robot_odom'
                                             for t in probe.dynamic), 30.0), 'no map -> my_robot_odom')
        self.assertFalse([t for t in probe.static if t.header.frame_id == 'map'], 'a static map transform too')
        correction = [t for t in probe.dynamic if t.header.frame_id == 'map'][-1].transform.translation
        self.assertAlmostEqual(correction.z, 0.0, delta=1e-3)
        self.assertLess(abs(correction.x) + abs(correction.y), 0.15, 'exact odometry, large SLAM correction')
        self.assertTrue(wait_for(self.occupied_near_walls, 60.0), 'the walls of the room are not in the map')

        result = probe.call(Trigger, '/myRobot/map/save', Trigger.Request())
        self.assertTrue(result.success, result.message)
        yaml_path = os.path.join(MAPS_DIR, 'house.yaml')
        with open(yaml_path, encoding='utf-8') as f:
            meta = yaml.safe_load(f)
        self.assertLess(meta['free_thresh'], (255 - 205) / 255, 'unknown cells would load back as free')
        self.assertTrue(os.path.isfile(os.path.join(MAPS_DIR, 'house.pgm')))
        self.assertGreater((read_map(yaml_path).cells == 0).sum(), 100)
        with open(os.path.join(MAPS_DIR, 'house_rooms.yaml'), encoding='utf-8') as f:
            self.assertEqual(yaml.safe_load(f)['start_pose_xyyaw'], [0.0, 0.0, 0.0])
        self.assertTrue(wait_for(lambda: any(n.code == 'MAP_SAVED' for n in self.notifications), 10.0))
