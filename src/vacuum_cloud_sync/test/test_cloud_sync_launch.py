"""009b-R01, R07: structure of cloud_sync.launch.py (built, never launched)."""
import importlib.util
import pathlib

import pytest

pytest.importorskip('launch_ros')
from launch import LaunchContext                                                  # noqa: E402
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions   # noqa: E402
from launch_ros.actions import Node                                               # noqa: E402

LAUNCH = pathlib.Path(__file__).resolve().parents[1] / 'launch' / 'cloud_sync.launch.py'


@pytest.fixture(scope='module')
def module():
    spec = importlib.util.spec_from_file_location('cloud_sync_launch', LAUNCH)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def flat(value):
    """A launch parameter value (substitution tuples, nested) as plain Python."""
    if isinstance(value, (list, tuple)):
        if value and all(hasattr(v, 'perform') for v in value):
            return perform_substitutions(LaunchContext(), list(value)).replace('\n...\n', '').strip()
        return [flat(v) for v in value]
    if hasattr(value, 'perform'):
        return flat((value,))
    return value


def params_of(node):
    out = {}
    for entry in node._Node__parameters:
        if isinstance(entry, dict):
            for key, value in entry.items():
                name = perform_substitutions(LaunchContext(), list(key))
                out[name] = flat(value)
    return out


def test_009b_R01_default_has_the_node_and_its_own_optional_manager(module):
    node, manager = module.cloud_sync_actions(True, '', '/p/escape_policy.json')
    assert isinstance(node, Node) and node.node_executable == 'cloud_sync'
    assert manager.node_executable == 'lifecycle_manager'
    params = params_of(manager)
    assert params['node_names'] == [['cloud_sync']] or params['node_names'] == ['cloud_sync']
    assert 'optional' in perform_substitutions(LaunchContext(), normalize_to_list_of_substitutions(
        manager._Node__node_name))
    assert float(params['bond_timeout'] if not isinstance(params['bond_timeout'], list) else params['bond_timeout'][0]) == 0.0


def test_009b_R01_without_manager_only_the_node_is_started(module):
    actions = module.cloud_sync_actions(False, '', '')
    assert len(actions) == 1 and actions[0].node_executable == 'cloud_sync'


def test_009b_R07_policy_path_is_resolved_to_an_absolute_string(module, monkeypatch):
    monkeypatch.setenv('ROS_HOME', '/tmp/rh')
    (node,) = module.cloud_sync_actions(False, '', '')
    assert params_of(node)['policy_path'] == '/tmp/rh/vacuum/escape_policy.json'


def test_009b_R01_params_file_comes_before_the_policy_argument(module):
    (node,) = module.cloud_sync_actions(False, '/etc/cloud.yaml', '/p.json')
    entries = node._Node__parameters
    assert len(entries) == 2 and isinstance(entries[1], dict)
