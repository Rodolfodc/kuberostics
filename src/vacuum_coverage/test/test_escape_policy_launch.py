"""launch_testing of launch/stuck_escape.launch.py with `strategy:=policy` (spec 008-R15, R16, Art. V.2): the real
processes, synthetic weights written at test time, a fake mode topic and the fake world instead of the simulator.
One scenario, in order: a broken weights file is not even read outside CHARGED; in CHARGED it is rejected and the
goal runs scripted; good weights are not loaded outside CHARGED; in CHARGED they load and drive the next goal.
Throughout, `escape_server` publishes velocity only on /myRobot/mux/escape (Art. VI).

The domain ID comes from conftest.py (range 1-5, this package, serialized with its other tests by colcon).
"""
import math
import os
import shutil
import tempfile
import threading
import time
import unittest

import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from rclpy.action import ActionClient
from rclpy.action.client import GoalStatus
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import String
from vacuum_interfaces.action import Escape

from autostart_wait import AutostartWaiter
from policy_weights import stub_document, write_weights
from world_fixtures import QOS, FakeWorld, wait_for

WEIGHTS_DIR = tempfile.mkdtemp(prefix='escape_policy_launch_')
WEIGHTS = os.path.join(WEIGHTS_DIR, 'policy.json')


@pytest.mark.launch_test
def generate_test_description():
    with open(WEIGHTS, 'w', encoding='utf-8') as f:
        f.write('{broken')
    source = os.path.join(get_package_share_directory('vacuum_coverage'), 'launch', 'stuck_escape.launch.py')
    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', os.environ['ROS_DOMAIN_ID']),
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '0'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(source),
                                 launch_arguments={'strategy': 'policy', 'policy_path': WEIGHTS}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


class TestEscapePolicyLaunch(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.context = rclpy.Context()
        rclpy.init(context=cls.context, domain_id=int(os.environ['ROS_DOMAIN_ID']))
        cls.world = FakeWorld(cls.context)
        cls.probe = rclpy.create_node('escape_policy_launch_probe', context=cls.context)
        cls.autostart = AutostartWaiter(cls.probe, ('stuck_detector', 'escape_server'))
        cls.client = ActionClient(cls.probe, Escape, '/myRobot/escape')
        cls.telemetry = {}
        cls.probe.create_subscription(DiagnosticArray, '/myRobot/telemetry/escape_server', cls._on_telemetry, 10)
        cls.mode = 'CLEANING'
        cls.mode_pub = cls.probe.create_publisher(String, '/myRobot/behaviour/mode', QOS)
        cls.probe.create_timer(0.1, lambda: cls.mode_pub.publish(String(data=cls.mode)))
        cls.executor = MultiThreadedExecutor(num_threads=6, context=cls.context)
        for n in (cls.world, cls.probe):
            cls.executor.add_node(n)
        cls.thread = threading.Thread(target=cls.executor.spin, daemon=True)
        cls.thread.start()

    @classmethod
    def tearDownClass(cls):
        cls.executor.shutdown()
        for n in (cls.world, cls.probe):
            n.destroy_node()
        cls.context.try_shutdown()
        cls.thread.join(timeout=2)
        shutil.rmtree(WEIGHTS_DIR, ignore_errors=True)

    @classmethod
    def _on_telemetry(cls, msg):
        cls.telemetry.clear()
        cls.telemetry.update({kv.key: kv.value for kv in msg.status[0].values})

    def _wait_telemetry(self, key, value, total_s=30.0):
        self.assertTrue(wait_for(lambda: self.telemetry.get(key) == value, total_s),
                        f'{key} never became {value!r}: {self.telemetry}')

    def _fresh_telemetry(self, settle_s=2.5):
        """Telemetry published after `settle_s` of the current mode (it is published at 1 Hz)."""
        time.sleep(settle_s)
        self.telemetry.clear()
        self.assertTrue(wait_for(lambda: 'policy_loads' in self.telemetry, 10.0), 'no telemetry')
        return dict(self.telemetry)

    def _escape(self):
        """One Escape goal from a wedged pose; returns its result. Success is not asserted (the node tests do):
        on a stalled host the goal can end "odometry lost", which says nothing about the load gate or the strategy."""
        time.sleep(0.5)                                     # the last command has expired in the fake world
        self.world.x = self.world.y = self.world.yaw = 0.0
        time.sleep(0.5)
        goal = Escape.Goal(timeout_s=0.0)
        goal.event.cause = 'NO_PROGRESS'
        goal.event.scan_ranges = [2.0 if -math.pi + i * math.radians(1.0) > 0 else 1.0 for i in range(360)]
        future = self.client.send_goal_async(goal)
        self.assertTrue(wait_for(future.done, 30.0))
        handle = future.result()
        self.assertTrue(handle.accepted)
        result_future = handle.get_result_async()
        self.assertTrue(wait_for(result_future.done, 60.0), 'no Escape result')
        self.assertEqual(handle.status, GoalStatus.STATUS_SUCCEEDED)
        return result_future.result().result

    def test_008_R15_R16_load_only_in_charged_and_rejected_file_runs_scripted(self):
        self.autostart.wait_active(self, self.proc_info)
        self.assertTrue(self.client.wait_for_server(timeout_sec=30.0))
        self.assertTrue(wait_for(lambda: self.mode_pub.get_subscription_count() >= 1, 30.0),
                        'escape_server does not listen to the mode')

        # 008-R16: outside CHARGED the file is not read, so even a broken one is neither loaded nor rejected
        seen = self._fresh_telemetry()
        self.assertEqual((seen['policy_loads'], seen['policy_rejects'], seen['policy_loaded']), ('0', '0', 'false'))

        # 008-R16, R15: CHARGED reads it, rejects it, and the goal runs the scripted escape
        type(self).mode = 'CHARGED'
        self._wait_telemetry('policy_rejects', '1')
        self.assertEqual(self.telemetry['policy_loaded'], 'false')
        sent = self.world.count('escape')
        self.assertEqual(self._escape().strategy, 'scripted')
        self.assertGreater(self.world.count('escape'), sent, 'the scripted fallback commanded nothing')

        # 008-R16: good weights written outside CHARGED stay unread
        type(self).mode = 'CLEANING'
        time.sleep(1.0)
        write_weights(WEIGHTS_DIR, stub_document(2))       # always turn left
        seen = self._fresh_telemetry()
        self.assertEqual((seen['policy_loads'], seen['policy_loaded']), ('0', 'false'))

        # 008-R16: back in CHARGED they load, and the next goal is driven by the policy
        type(self).mode = 'CHARGED'
        self._wait_telemetry('policy_loaded', 'true')
        self.assertEqual(self.telemetry['policy_loads'], '1')
        self.assertEqual(self._escape().strategy, 'rl')

        # Art. VI: velocity only on mux/escape
        self.assertGreater(self.world.count('escape'), 0)
        self.assertEqual(self.world.total_moving_other_than_escape(), 0)
        self.assertEqual(self.world.cmd_vel_msgs, [])
        twists = [topic for topic, types in self.probe.get_publisher_names_and_types_by_node('escape_server', '/')
                  if 'geometry_msgs/msg/Twist' in types]
        self.assertEqual(twists, ['/myRobot/mux/escape'])


@launch_testing.post_shutdown_test()
class TestExitCodes(unittest.TestCase):
    def test_008_R15_processes_exit_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
