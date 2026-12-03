"""Live-graph test: skeleton with mapping:=true (SLAM mode). lifecycle_manager_core brings up slam_toolbox, map_saver
and room_segmenter together with the core nodes, and slam_toolbox alone publishes /map and map -> my_robot_odom.
No simulator: the test process publishes the odometry TF and a constant scan.

Requirements: 003-R05, 003-R26.
"""
import os
import sys
import unittest

import pytest
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import graph_support as gs  # noqa: E402

MODULE = 28          # domain from the bringup range (graph_support, 100-129); modules run one at a time
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
MAPPING_NODES = ('slam_toolbox', 'map_saver', 'room_segmenter')


@pytest.mark.launch_test
def generate_test_description():
    import tempfile
    return gs.launch_skeleton(MODULE, extra_args={'mapping': 'true', 'maps_dir': tempfile.mkdtemp()})


def transform(stamp, parent, child):
    t = TransformStamped()
    t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, parent, child
    t.transform.rotation.w = 1.0
    return t


class TestSkeletonMapping(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.probe = gs.Probe(MODULE)
        node = cls.probe.node
        cls.maps, cls.tf = [], []
        node.create_subscription(OccupancyGrid, '/map', cls.maps.append, LATCHED)
        node.create_subscription(TFMessage, '/tf', lambda m: cls.tf.extend(m.transforms), 100)
        cls.scan = node.create_publisher(LaserScan, '/scan', 10)
        cls.broadcaster = TransformBroadcaster(node)
        cls.static = StaticTransformBroadcaster(node)
        stamp = node.get_clock().now().to_msg()
        cls.static.sendTransform([transform(stamp, 'base_footprint', 'base_link'),
                                  transform(stamp, 'base_link', 'laser_link')])
        node.create_timer(0.1, cls._publish_odom)
        node.create_timer(0.2, cls._publish_scan)

    @classmethod
    def tearDownClass(cls):
        cls.probe.close()

    @classmethod
    def _publish_odom(cls):
        cls.broadcaster.sendTransform(transform(cls.probe.node.get_clock().now().to_msg(),
                                                'my_robot_odom', 'base_footprint'))

    @classmethod
    def _publish_scan(cls):
        msg = LaserScan()
        msg.header.stamp, msg.header.frame_id = cls.probe.node.get_clock().now().to_msg(), 'laser_link'
        msg.angle_min, msg.angle_increment = -1.5707963267948966, 0.006981317007977318
        msg.angle_max = msg.angle_min + 451 * msg.angle_increment
        msg.range_min, msg.range_max = 0.055, 10.0
        msg.ranges = [2.0] * 452
        cls.scan.publish(msg)

    def test_01_core_manager_activates_the_mapping_nodes_with_the_core(self):
        self.assertTrue(self.probe.wait_core_active(), 'lifecycle_manager_core never reported is_active == true')
        for name in (*gs.core_config_nodes(), *MAPPING_NODES):
            self.assertEqual(self.probe.lifecycle_label(name), 'active', name)

    def test_02_slam_toolbox_alone_owns_map_and_map_to_odom(self):
        self.assertTrue(self.probe.wait_for(lambda: self.maps, 90.0, 0.2), 'no /map')
        self.assertEqual([p.node_name for p in self.probe.publishers_of('/map')], ['slam_toolbox'])
        self.assertTrue(self.probe.wait_for(
            lambda: any(t.header.frame_id == 'map' and t.child_frame_id == 'my_robot_odom' for t in self.tf),
            30.0, 0.2))
        self.assertNotIn('map_tf_static', [name for name, _ in self.probe.node_names()])
