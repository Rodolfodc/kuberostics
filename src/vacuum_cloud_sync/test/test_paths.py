"""009b-R07: one absolute policy_path for cloud_sync and escape_server."""
import os

from vacuum_cloud_sync.paths import resolve_policy_path, resolve_spool_dir


def test_009b_R07_empty_argument_uses_ros_home_then_dot_ros():
    assert resolve_policy_path('', {'ROS_HOME': '/data/ros'}) == '/data/ros/vacuum/escape_policy.json'
    assert resolve_policy_path('  ', {}) == os.path.expanduser('~/.ros/vacuum/escape_policy.json')
    assert resolve_policy_path(None, {'ROS_HOME': ''}) == os.path.expanduser('~/.ros/vacuum/escape_policy.json')


def test_009b_R07_given_path_is_expanded_made_absolute_and_stable():
    assert resolve_policy_path('~/p.json', {}) == os.path.expanduser('~/p.json')
    assert resolve_policy_path('/x/../y/p.json', {}) == '/y/p.json'
    once = resolve_policy_path('rel/p.json', {})
    assert os.path.isabs(once) and resolve_policy_path(once, {}) == once     # resolving twice changes nothing


def test_009b_R02_spool_dir_default_follows_ros_home():
    assert resolve_spool_dir('', {'ROS_HOME': '/r'}) == '/r/vacuum/cloud_sync'
    assert resolve_spool_dir('/s', {}) == '/s'
