"""launch_testing of mapping.launch.py with `map_file` (003-R27): a fixture map and rooms file, the real
map_server, static_transform_publisher, room_segmenter and lifecycle manager. No simulator.

Requirements: 003-R06 (map_server owns /map, slam_toolbox not started), R18, R23, R27, R30 (static transform from the
recorded start pose).
"""
import math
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
from nav_msgs.msg import OccupancyGrid  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402
from vacuum_interfaces.msg import RoomArray  # noqa: E402
from vacuum_interfaces.srv import SetRoomLabel  # noqa: E402

from grid_fixtures import two_rooms  # noqa: E402
from mapping_fixtures import LATCHED, Probe, isolation, launch_file, wait_for  # noqa: E402
from vacuum_mapping.core.types import UNKNOWN, Raster  # noqa: E402
from vacuum_mapping.map_io import write_map  # noqa: E402
from vacuum_mapping.rooms_io import RoomsFile, write_rooms  # noqa: E402

MAPS_DIR = tempfile.mkdtemp(prefix='mapping_file_')
MAP_FILE = os.path.join(MAPS_DIR, 'flat.yaml')
ROOMS_FILE = os.path.join(MAPS_DIR, 'flat_rooms.yaml')
START = (1.0, 0.5, 0.3)
UNKNOWN_CELLS = 3     # first cells of row 0, inside the outer wall of the fixture


def flat_with_unknown():
    flat = two_rooms(0.7)
    cells = flat.cells.copy()
    cells[0, :UNKNOWN_CELLS] = UNKNOWN
    return Raster(cells, flat.resolution)


@pytest.mark.launch_test
def generate_test_description():
    write_map(flat_with_unknown(), MAP_FILE)
    write_rooms(ROOMS_FILE, RoomsFile('flat', START, 1, ()))
    return LaunchDescription([
        *[SetEnvironmentVariable(k, v) for k, v in isolation().items()],
        IncludeLaunchDescription(PythonLaunchDescriptionSource(launch_file()),
                                 launch_arguments={'map_file': MAP_FILE}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


class TestMapFileMapping(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.probe = Probe()
        cls.rooms, cls.labels = [], []
        cls.probe.node.create_subscription(OccupancyGrid, '/myRobot/map/room_labels', cls.labels.append, LATCHED)
        cls.probe.node.create_subscription(RoomArray, '/myRobot/map/rooms', cls.rooms.append, LATCHED)

    @classmethod
    def tearDownClass(cls):
        cls.probe.close()

    def static_map_odom(self):
        return [t for t in self.probe.static
                if t.header.frame_id == 'map' and t.child_frame_id == 'my_robot_odom']

    def test_003_R06_R23_R27_R30_saved_map_static_transform_and_rooms(self):
        probe = self.probe
        for name in ('map_server', 'room_segmenter'):
            self.assertTrue(probe.is_active(name), f'{name} is not active')
        self.assertTrue(wait_for(lambda: probe.maps and self.labels and self.rooms and self.rooms[-1].rooms, 60.0),
                        'no /map, room_labels or rooms')
        # 003-R18: an unknown cell stays unknown through the real map_server and in room_labels
        for grid in (probe.maps[-1], self.labels[-1]):
            self.assertEqual(list(grid.data[:UNKNOWN_CELLS]), [-1] * UNKNOWN_CELLS)
            self.assertNotEqual(grid.data[UNKNOWN_CELLS], -1)
        self.assertEqual(probe.publishers_of('/map'), ['map_server'])
        self.assertNotIn('slam_toolbox', probe.node.get_node_names())

        self.assertTrue(wait_for(self.static_map_odom, 30.0), 'no static map -> my_robot_odom')
        t = self.static_map_odom()[-1].transform
        yaw = 2.0 * math.atan2(t.rotation.z, t.rotation.w)
        np.testing.assert_allclose((t.translation.x, t.translation.y, yaw), START, atol=1e-6)

        self.assertEqual(len(self.rooms[-1].rooms), 2)
        reply = probe.call(SetRoomLabel, '/myRobot/rooms/set_label',
                           SetRoomLabel.Request(id='room_01', label='kitchen'))
        self.assertTrue(reply.success, reply.message)
        with open(ROOMS_FILE, encoding='utf-8') as f:
            saved = yaml.safe_load(f)
        self.assertEqual(saved['rooms'][0]['label'], 'kitchen')
        self.assertEqual(saved['start_pose_xyyaw'], list(START))

        refused = probe.call(Trigger, '/myRobot/map/save', Trigger.Request())
        self.assertFalse(refused.success)
        self.assertIn('SLAM mode only', refused.message)
