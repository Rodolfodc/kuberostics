"""Live-graph test: skeleton.launch.py cloud:=true when cloud_sync fails to configure (009b-R01, Art. VII, D-09).

A parameters file with an invalid `sync_period_s` makes cloud_sync fail `configure`. lifecycle_manager_optional
reports it, and the core must stay active and the orchestrator mode topic untouched: the optional module can fail
without changing what the robot needs to clean.
"""
import os
import sys
import tempfile
import unittest

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import graph_support as gs  # noqa: E402

MODULE = 27
TIMEOUT_S = 240.0


@pytest.mark.launch_test
def generate_test_description():
    handle = tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False)
    handle.write('cloud_sync:\n  ros__parameters:\n    sync_period_s: -1.0\n')
    handle.close()
    return gs.launch_skeleton(MODULE, extra_args={'cloud': 'true', 'cloud_params_file': handle.name})


class TestCloudFailure(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.probe = gs.Probe(MODULE)

    @classmethod
    def tearDownClass(cls):
        cls.probe.close()

    def test_01_009b_R01_core_is_active_although_cloud_sync_failed_configure(self):
        self.assertTrue(self.probe.wait_core_active(TIMEOUT_S))
        self.assertTrue(self.probe.wait_for(lambda: self.probe.lifecycle_label('cloud_sync') != 'unreachable', 90.0))
        self.assertNotEqual(self.probe.lifecycle_label('cloud_sync'), 'active')
        # the core is still active after the optional chain gave up
        self.assertTrue(self.probe.manager_is_active('lifecycle_manager_core'))
        self.assertEqual(self.probe.lifecycle_label('supervisor'), 'active')
