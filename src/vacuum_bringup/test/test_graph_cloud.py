"""Live-graph test: skeleton.launch.py cloud:=true with the default empty mqtt_host (009b-R01, R04).

cloud_sync must come up ACTIVE under lifecycle_manager_optional with no broker configured (it records the spool and
never connects), and the core must be active too. Domain: bringup range through graph_support.domain_for.
"""
import os
import sys
import unittest

import pytest
from launch_testing.actions import ReadyToTest  # noqa: F401  (generate_test_description returns it via graph_support)

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import graph_support as gs  # noqa: E402

MODULE = 26
TIMEOUT_S = 240.0


@pytest.mark.launch_test
def generate_test_description():
    return gs.launch_skeleton(MODULE, extra_args={'cloud': 'true'})


class TestCloudUp(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.probe = gs.Probe(MODULE)

    @classmethod
    def tearDownClass(cls):
        cls.probe.close()

    def test_01_009b_R01_core_and_cloud_sync_are_active_with_an_empty_mqtt_host(self):
        self.assertTrue(self.probe.wait_core_active(TIMEOUT_S))
        self.assertTrue(self.probe.wait_for(lambda: self.probe.lifecycle_label('cloud_sync') == 'active', 90.0),
                        self.probe.lifecycle_label('cloud_sync'))
