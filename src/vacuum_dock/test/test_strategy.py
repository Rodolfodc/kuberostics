"""Strategy manifests, discovery and the launch decision. Requirements: 012-R20, R21, R22, R70, R71, D-45."""
import os

import pytest
import yaml

from vacuum_dock.core.strategy import (Manifest, StrategyError, available_strategies, decide_launch,
                                       resolve_strategy)

HERE = os.path.dirname(os.path.abspath(__file__))
STRATEGIES = os.path.join(HERE, '..', 'strategies')


def write(tmp_path, name, doc):
    (tmp_path / f'{name}.yaml').write_text(yaml.safe_dump(doc))
    return str(tmp_path)


GOOD = {'name': 'mine', 'manager': 'core', 'timeout_params': [],
        'nodes': [{'package': 'p', 'executable': 'e', 'name': 'docking_server'}]}


def test_012_R70_built_in_manifests_are_listed_and_valid():
    assert available_strategies(STRATEGIES) == ['ia368ii', 'opennav', 'stub']
    for name in available_strategies(STRATEGIES):
        assert resolve_strategy(name, STRATEGIES).name == name


def test_012_R21_ia368ii_has_no_nodes_so_the_goal_is_disabled_and_opennav_stays_in_nav():
    ia = resolve_strategy('ia368ii', STRATEGIES)
    assert ia.nodes == () and not ia.dock_goal_enabled
    nav = resolve_strategy('opennav', STRATEGIES)
    assert nav.manager == 'nav' and nav.dock_goal_enabled and nav.docking_server().name == 'docking_server'
    assert {n.name for n in nav.nodes} == {'docking_server', 'dock_pose_estimator'}
    assert nav.node_manager('dock_pose_estimator') == 'core' and nav.node_manager('docking_server') == 'nav'
    assert resolve_strategy('stub', STRATEGIES).manager == 'core'


def test_012_R70_unknown_name_lists_the_available_names():
    with pytest.raises(StrategyError, match='unknown dock strategy .nope.; available: ia368ii, opennav, stub'):
        resolve_strategy('nope', STRATEGIES)
    for bad in ('', '../x'):
        with pytest.raises(StrategyError):
            resolve_strategy(bad, STRATEGIES)


@pytest.mark.parametrize('mutate, message', [
    (lambda d: d.update(manager='own'), "manager must be 'nav' or 'core'"),
    (lambda d: d.pop('manager'), 'missing key.*manager'),
    (lambda d: d.update(name='other'), "name 'other' differs from the file name"),
    (lambda d: d.update(nodes=GOOD['nodes'] * 2), 'exactly one node named docking_server'),
    (lambda d: d.update(nodes=[{'package': 'p', 'executable': 'e', 'name': 'x'}]), 'exactly one node named docking_server'),
    (lambda d: d.update(nodes=[{'package': 'p', 'name': 'docking_server'}]), 'nodes.0.*executable'),
    (lambda d: d.update(timeout_params='x'), 'timeout_params must be a list'),
    (lambda d: d.update(bogus=1), 'unknown key.*bogus'),
])
def test_012_R70_invalid_manifest_names_the_file_and_the_field(tmp_path, mutate, message):
    doc = yaml.safe_load(yaml.safe_dump(GOOD))
    doc['name'] = 'mine'
    mutate(doc)
    directory = write(tmp_path, 'mine', doc)
    with pytest.raises(StrategyError, match=message) as err:
        resolve_strategy('mine', directory)
    assert 'mine.yaml' in str(err.value)


def test_012_R70_a_manifest_with_no_nodes_is_the_legacy_one_only_when_it_says_so(tmp_path):
    directory = write(tmp_path, 'legacy', {'name': 'legacy', 'manager': 'core', 'nodes': []})
    assert resolve_strategy('legacy', directory).dock_goal_enabled is False


def test_012_R20_explicit_unknown_strategy_fails_the_launch_decision_with_the_list():
    with pytest.raises(StrategyError, match='available: ia368ii, opennav, stub'):
        decide_launch('nope', 'sim', True, STRATEGIES, lambda pkg: True)


def test_012_R20_implicit_default_is_opennav_with_the_simulated_beacon():
    d = decide_launch('', '', True, STRATEGIES, lambda pkg: True)
    assert (d.strategy.name, d.beacon, d.fallback_reason) == ('opennav', 'sim', '')


def test_012_R20_implicit_default_falls_back_to_ia368ii_with_a_reason_when_a_package_is_missing():
    d = decide_launch('', '', True, STRATEGIES, lambda pkg: pkg != 'opennav_docking')
    assert (d.strategy.name, d.beacon) == ('ia368ii', 'ia368ii')
    assert "package 'opennav_docking'" in d.fallback_reason and 'opennav' in d.fallback_reason


def test_012_R20_implicit_default_falls_back_when_nav_is_off():
    d = decide_launch('', '', False, STRATEGIES, lambda pkg: True)
    assert d.strategy.name == 'ia368ii' and 'nav:=true' in d.fallback_reason


def test_012_R20_explicit_opennav_without_nav_or_package_fails_with_the_reason():
    with pytest.raises(StrategyError, match='nav:=true'):
        decide_launch('opennav', 'sim', False, STRATEGIES, lambda pkg: True)
    with pytest.raises(StrategyError, match="package 'opennav_docking'"):
        decide_launch('opennav', 'sim', True, STRATEGIES, lambda pkg: False)


def test_012_R22_opennav_refuses_the_ia368ii_beacon_and_ia368ii_accepts_either():
    with pytest.raises(StrategyError, match='beacon:=sim'):
        decide_launch('opennav', 'ia368ii', True, STRATEGIES, lambda pkg: True)
    assert decide_launch('ia368ii', 'sim', True, STRATEGIES, lambda pkg: True).beacon == 'sim'
    assert decide_launch('ia368ii', '', True, STRATEGIES, lambda pkg: True).beacon == 'sim'
    assert decide_launch('ia368ii', 'ia368ii', True, STRATEGIES, lambda pkg: True).beacon == 'ia368ii'
    with pytest.raises(StrategyError, match="beacon must be 'sim' or 'ia368ii'"):
        decide_launch('ia368ii', 'laser', True, STRATEGIES, lambda pkg: True)


def test_012_R20_stub_core_hosted_needs_neither_nav_nor_external_packages():
    d = decide_launch('stub', 'sim', False, STRATEGIES, lambda pkg: pkg.startswith('vacuum_'))
    assert d.strategy.name == 'stub'


def test_012_R71_manager_node_names_get_the_docking_server_appended():
    nav = resolve_strategy('opennav', STRATEGIES)
    assert nav.node_names_for('nav') == ['docking_server'] and nav.node_names_for('core') == ['dock_pose_estimator']
    stub = resolve_strategy('stub', STRATEGIES)
    assert stub.node_names_for('core') == ['docking_server'] and stub.node_names_for('nav') == []
    assert isinstance(stub, Manifest)


def test_012_R23_every_node_a_strategy_appends_is_listed_in_node_classification():
    path = os.path.join(HERE, '..', '..', 'vacuum_bringup', 'config', 'node_classification.yaml')
    if not os.path.exists(path):
        pytest.skip('vacuum_bringup sources not available in this tree')
    listed = set(yaml.safe_load(open(path))['appended_by_strategy'])
    appended = {n.name for name in available_strategies(STRATEGIES) for n in resolve_strategy(name, STRATEGIES).nodes}
    assert appended | {'dock_monitor'} == listed
