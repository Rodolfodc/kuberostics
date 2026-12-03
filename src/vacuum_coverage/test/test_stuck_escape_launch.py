"""launch_testing of launch/stuck_escape.launch.py: the real stuck_detector and escape_server processes alone, with
the fake world of the test (odometry, laser, command on /myRobot/cmd_vel) instead of the simulator (005-R28, R26,
R33). The pair must reach ACTIVE by itself (autostart), turn a wedged robot into a StuckEvent, run an Escape goal
that moves the robot only through /myRobot/mux/escape, pass the contract checks of its own entries (Art. IV) and exit
with code 0 at teardown (Art. III).

The domain ID comes from conftest.py (range 1-5, this package, serialized with its other tests by colcon).
"""
import os
import threading
import unittest

import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from rclpy.action import ActionClient
from rclpy.action.client import GoalStatus
from rclpy.executors import MultiThreadedExecutor
from vacuum_contract_tests.contract import build_expectations, check_named_type, check_topic, find_contract, load_contract
from vacuum_contract_tests.graph import endpoints
from vacuum_interfaces.action import Escape
from vacuum_interfaces.msg import StuckEvent

from autostart_wait import AutostartWaiter
from trace_helpers import dump_on_failure, launch_trace_env, step
from world_fixtures import FakeWorld, forward_command_publisher, wait_for

OWNERS = {'stuck_detector', 'escape_server'}


@pytest.mark.launch_test
def generate_test_description():
    source = os.path.join(get_package_share_directory('vacuum_coverage'), 'launch', 'stuck_escape.launch.py')
    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', os.environ['ROS_DOMAIN_ID']),
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '0'),
        *launch_trace_env(),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(source)),
        launch_testing.actions.ReadyToTest(),
    ])


class TestStuckEscapeAlone(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.context = rclpy.Context()
        rclpy.init(context=cls.context, domain_id=int(os.environ['ROS_DOMAIN_ID']))
        cls.world = FakeWorld(cls.context)
        cls.probe = rclpy.create_node('stuck_escape_launch_probe', context=cls.context)
        cls.events = []
        cls.probe.create_subscription(StuckEvent, '/myRobot/stuck', cls.events.append, 10)
        cls.autostart = AutostartWaiter(cls.probe, ('stuck_detector', 'escape_server'))
        cls.client = ActionClient(cls.probe, Escape, '/myRobot/escape')
        cls.cmd, _ = forward_command_publisher(cls.probe, 0.2)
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

    def test_R28_R33_pair_autostarts_detects_stuck_escapes_and_matches_the_contract(self):
        with dump_on_failure('stuck_escape'):
            self._body()

    def _body(self):
        step('autostart.wait_active begin')
        self.autostart.wait_active(self, self.proc_info)
        step('autostart.wait_active done', commanded_linear=self.cmd['linear'])

        # 005-R01/R04: the wedged robot (it ignores /myRobot/cmd_vel) yields a NO_PROGRESS event with the laser
        step('waiting for StuckEvent', odom_age_s='see fake_world beat', cmd_linear=self.cmd['linear'])
        self.assertTrue(wait_for(lambda: bool(self.events), 60.0), 'no StuckEvent')
        step('StuckEvent received', cause=self.events[0].cause, ranges=len(self.events[0].scan_ranges))
        self.assertEqual(self.events[0].cause, 'NO_PROGRESS')
        self.assertEqual(len(self.events[0].scan_ranges), 360)
        self.cmd['linear'] = 0.0                 # stop commanding: no more events from here on

        # 005-R08/R12/R13/R33: the Escape goal moves the robot through mux/escape only and ends with success
        step('escape wait_for_server begin')
        self.assertTrue(self.client.wait_for_server(timeout_sec=30.0))
        step('escape wait_for_server done')
        goal = Escape.Goal(timeout_s=0.0)
        goal.event = self.events[0]
        step('escape send_goal', timeout_s=goal.timeout_s)
        future = self.client.send_goal_async(goal)
        self.assertTrue(wait_for(future.done, 30.0, label='goal response'))
        handle = future.result()
        step('escape goal response', accepted=handle.accepted)
        self.assertTrue(handle.accepted)
        result_future = handle.get_result_async()
        self.assertTrue(wait_for(result_future.done, 60.0, label='escape result'), 'no Escape result')
        step('escape result', status=handle.status, success=result_future.result().result.success,
             strategy=result_future.result().result.strategy, escape_msgs=self.world.count('escape'))
        self.assertEqual(handle.status, GoalStatus.STATUS_SUCCEEDED)
        self.assertTrue(result_future.result().result.success)
        self.assertEqual(result_future.result().result.strategy, 'scripted')
        self.assertGreater(self.world.count('escape'), 10)
        self.assertEqual(self.world.total_moving_other_than_escape(), 0)

        # Art. IV: the entries owned by the real nodes pass the same contract checks as the stubs
        contract = load_contract(find_contract())
        problems = []
        for exp in build_expectations(contract):
            if not set(exp.owners) & OWNERS:
                continue
            if exp.kind == 'topic':
                problems += check_topic(
                    exp, endpoints(self.probe.get_publishers_info_by_topic(exp.name), exp),
                    endpoints(self.probe.get_subscriptions_info_by_topic(exp.name), exp))
            elif exp.kind == 'service':
                problems += check_named_type(exp, self.probe.get_service_names_and_types())
            else:
                from rclpy.action import get_action_names_and_types
                problems += check_named_type(exp, get_action_names_and_types(self.probe))
        self.assertEqual(problems, [])


@launch_testing.post_shutdown_test()
class TestExitCodes(unittest.TestCase):
    def test_R28_processes_exit_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
