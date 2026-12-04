"""Structure tests of the Nav2 wiring in skeleton.launch.py (005-R35, 005-R19, 005-R34, 005-R39). The launch description is
built, never launched; the live graph is test_graph_nav_sequenced.py."""
import importlib.util
import pathlib

import pytest
import yaml
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions

PKG = pathlib.Path(__file__).resolve().parent.parent


def load(name):
    spec = importlib.util.spec_from_file_location(name, PKG / 'launch' / f'{name}.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope='module')
def entities():
    return list(load('skeleton').generate_launch_description().entities)


def text(value, context=None):
    return perform_substitutions(context or LaunchContext(), normalize_to_list_of_substitutions(value))


def declared(entities):
    return {e.name: text(e.default_value) for e in entities if isinstance(e, DeclareLaunchArgument)}


def _flat(entities):
    """The entities with the bodies of scoped groups (the cloud include sits in one) listed after their group."""
    from launch.actions import GroupAction
    for e in entities:
        yield e
        if isinstance(e, GroupAction):
            yield from _flat(e._GroupAction__actions)


def include_of(entities, fragment):
    found = [e for e in _flat(entities) if isinstance(e, IncludeLaunchDescription)
             and fragment in text(e._IncludeLaunchDescription__launch_description_source.location)]
    assert len(found) == 1, f'expected one include of {fragment}, found {len(found)}'
    return found[0]


def args_of(include, **configs):
    context = LaunchContext()
    context.launch_configurations.update({'with_sequencer': 'false', 'sim_slowdown': '1.0', 'robot': 'myrobot',
                                           'strategy': 'scripted', 'policy_path': '', **configs})
    return {text(k, context): text(v, context) for k, v in include.launch_arguments}, context


def test_005_R35_lifecycle_nav_yaml_lists_the_nav2_nodes_of_nav_launch():
    names = yaml.safe_load((PKG / 'config' / 'lifecycle_nav.yaml').read_text())[
        'lifecycle_manager_nav']['ros__parameters']['node_names']
    assert names == load('nav').NAV_NODES


def test_005_R35_nav_is_off_by_default(entities):
    assert declared(entities)['nav'] == 'false'
    include = include_of(entities, 'nav.launch.py')
    context = LaunchContext()
    context.launch_configurations['nav'] = 'false'
    assert include.condition.evaluate(context) is False
    context.launch_configurations['nav'] = 'true'
    assert include.condition.evaluate(context) is True


def test_005_R35_with_the_sequencer_nav_launch_does_not_start_its_own_manager(entities):
    include = include_of(entities, 'nav.launch.py')
    args, _ = args_of(include, with_sequencer='true')
    assert args['with_manager'] == 'False' or args['with_manager'] == 'false'
    args, _ = args_of(include, with_sequencer='false')
    assert args['with_manager'].lower() == 'true'


def test_005_R34_sim_slowdown_is_forwarded_to_nav_and_coverage(entities):
    assert declared(entities)['sim_slowdown'] == '1.0'
    for fragment in ('nav.launch.py', 'coverage.launch.py', 'stuck_escape.launch.py'):
        args, _ = args_of(include_of(entities, fragment), sim_slowdown='7')
        assert args['sim_slowdown'] == '7', fragment


def test_005_R35_real_coverage_replaces_the_stub_and_is_off_by_default(entities):
    assert declared(entities)['real_coverage'] == 'false'
    include = include_of(entities, 'coverage.launch.py')
    args, _ = args_of(include)
    assert args['autostart'].lower() == 'false'         # lifecycle_manager_core starts it
    context = LaunchContext()
    context.launch_configurations.update({'real_coverage': 'false', 'real_nodes': 'false'})
    assert include.condition.evaluate(context) is False
    from launch_ros.actions import Node
    stub = [e for e in entities if isinstance(e, Node) and e.node_executable == 'coverage_server']
    assert len(stub) == 1
    assert stub[0].condition.evaluate(context) is True
    context.launch_configurations['real_coverage'] = 'true'
    assert stub[0].condition.evaluate(context) is False
    assert include.condition.evaluate(context) is True


def test_005_R35_no_manager_without_nodes_is_launched_or_listed(entities):
    """A Nav2 lifecycle_manager with node_names [] aborts, so the sequencer lists only managers that have nodes;
    lifecycle_manager_optional has one (cloud_sync) only with cloud:=true (009b-R01)."""
    from launch_ros.actions import Node
    managers = [e for e in entities if isinstance(e, Node) and e.node_executable == 'lifecycle_manager'
                and 'lifecycle_manager_nav' in text(e._Node__node_name)]
    assert len(managers) == 1
    sequencers = [e for e in entities if isinstance(e, Node) and e.node_executable == 'lifecycle_sequencer']
    assert len(sequencers) == 4                          # one per combination of nav and cloud
    listed = {}
    for with_nav in ('true', 'false'):
        for cloud in ('true', 'false'):
            context = _ctx('true', with_nav, cloud)
            active = [s for s in sequencers if s.condition.evaluate(context)]
            assert len(active) == 1
            (value,) = [v for k, v in active[0]._Node__parameters[-1].items() if text(list(k)) == 'managers']
            listed[(with_nav, cloud)] = [text(item).split()[0].strip('"') for item in value]
    assert listed[('true', 'false')] == ['lifecycle_manager_core', 'lifecycle_manager_nav']
    assert listed[('false', 'false')] == ['lifecycle_manager_core']
    assert listed[('true', 'true')] == ['lifecycle_manager_core', 'lifecycle_manager_nav',
                                        'lifecycle_manager_optional']
    assert listed[('false', 'true')] == ['lifecycle_manager_core', 'lifecycle_manager_optional']
    assert managers[0].condition.evaluate(_ctx('true', 'true')) and not managers[0].condition.evaluate(_ctx('true', 'false'))
    optional = [e for e in entities if isinstance(e, Node) and 'optional' in text(e._Node__node_name)]
    assert len(optional) == 1                            # launched only with cloud:=true
    assert not optional[0].condition.evaluate(_ctx('false', 'false', 'false'))
    assert optional[0].condition.evaluate(_ctx('false', 'false', 'true'))


def test_009b_R01_cloud_is_off_by_default_and_wires_cloud_sync_without_its_own_manager(entities):
    from launch_ros.actions import Node
    assert declared(entities)['cloud'] == 'false' and declared(entities)['policy_path'] == ''
    from launch.actions import GroupAction
    include = include_of(entities, 'cloud_sync.launch.py')
    (group,) = [e for e in entities if isinstance(e, GroupAction)]       # the scoped group carries the condition
    assert not group.condition.evaluate(_ctx('false', 'false', 'false'))
    assert group.condition.evaluate(_ctx('false', 'false', 'true'))
    args, _ = args_of(include, cloud_params_file='/p.yaml', policy_path='/x/y.json')
    assert args['with_manager'] == 'false' and args['params_file'] == '/p.yaml'
    assert args['policy_path'] == '/x/y.json'            # resolved once, absolute, the same string for every user
    (optional,) = [e for e in entities if isinstance(e, Node) and 'optional' in text(e._Node__node_name)]
    for sequencer, expected in (('false', True), ('true', False)):
        context = _ctx(sequencer, 'false', 'true')
        (autostart,) = [v for k, v in optional._Node__parameters[0].items() if text(list(k)) == 'autostart']
        assert text(autostart.value if hasattr(autostart, 'value') else autostart, context).lower() == str(expected).lower()


def _ctx(with_sequencer, nav, cloud='false'):
    context = LaunchContext()
    context.launch_configurations.update({'with_sequencer': with_sequencer, 'nav': nav, 'cloud': cloud})
    return context


def supervisor_escape_timeout(entities, factor):
    from launch_ros.actions import Node
    node = next(e for e in entities if isinstance(e, Node) and e.node_executable == 'supervisor')
    context = LaunchContext()
    context.launch_configurations['sim_slowdown'] = factor
    params = node._Node__parameters
    assert len(params) == 1
    values = {perform_substitutions(context, list(key)): value for key, value in params[0].items()}
    value = values['escape_timeout_s']
    return float(text(value.value if hasattr(value, 'value') else value, context))


def test_001_R09_supervisor_escape_timeout_scales_with_sim_slowdown(entities):
    assert supervisor_escape_timeout(entities, '1.0') == 20.0
    assert supervisor_escape_timeout(entities, '6') == 120.0


def test_001_R09_supervisor_escape_timeout_rejects_an_invalid_factor(entities):
    with pytest.raises(ValueError):
        supervisor_escape_timeout(entities, '0')


@pytest.mark.parametrize('argument', ['', 'rel/p.json', '/x/y.json'])
def test_009b_R07_escape_server_and_cloud_sync_get_the_same_resolved_policy_path(entities, argument):
    cloud, _ = args_of(include_of(entities, 'cloud_sync.launch.py'), cloud_params_file='', policy_path=argument,
                       strategy='scripted')
    escape, _ = args_of(include_of(entities, 'stuck_escape.launch.py'), policy_path=argument, strategy='scripted')
    assert escape['policy_path'] == cloud['policy_path']
    assert pathlib.Path(escape['policy_path']).is_absolute()


def test_009b_R07_strategy_is_declared_scripted_and_forwarded_to_escape_server(entities):
    assert declared(entities)['strategy'] == 'scripted'
    (argument,) = [e for e in entities if isinstance(e, DeclareLaunchArgument) and e.name == 'strategy']
    assert list(argument.choices) == ['scripted', 'policy']
    for strategy in ('scripted', 'policy'):
        args, _ = args_of(include_of(entities, 'stuck_escape.launch.py'), strategy=strategy, policy_path='')
        assert args['strategy'] == strategy


def test_009b_R07_contract_lists_the_policy_launch_arguments():
    contract = next(p / 'specs' / '000-system' / 'contracts' / 'topics.yaml' for p in PKG.parents
                    if (p / 'specs' / '000-system' / 'contracts' / 'topics.yaml').is_file())
    document = yaml.safe_load(contract.read_text())

    def find(node, key):
        if key in node:
            return node[key]
        return next((found for v in node.values() if isinstance(v, dict) and (found := find(v, key))), None)
    for launch in ('stuck_escape_launch', 'skeleton_launch'):
        arguments = find(document, launch)
        assert arguments['strategy']['default'] == 'scripted'
        assert arguments['strategy']['values'] == ['scripted', 'policy']
        assert arguments['policy_path']['default'] == ''


def test_009b_R01_the_cloud_include_cannot_replace_the_nav2_params_file(entities):
    """cloud:=true with nav:=true broke Nav2 ("params_file .../cloud_sync.yaml has no local_costmap"): the include
    passes `params_file` and the launch arguments of an include stay visible to every later action. It must sit in a
    scoped group, and no include left at the top level may pass `params_file` (nav.launch.py declares it)."""
    from launch.actions import GroupAction
    groups = [e for e in entities if isinstance(e, GroupAction)]
    cloud = [g for g in groups if any(
        isinstance(a, IncludeLaunchDescription)
        and 'cloud_sync.launch.py' in text(a._IncludeLaunchDescription__launch_description_source.location)
        for a in g._GroupAction__actions)]
    assert len(cloud) == 1 and cloud[0]._GroupAction__scoped
    (include,) = [a for a in cloud[0]._GroupAction__actions if isinstance(a, IncludeLaunchDescription)]
    assert 'params_file' in {text(k) for k, _ in include.launch_arguments}              # why the scope matters
    for top in (e for e in entities if isinstance(e, IncludeLaunchDescription)):
        assert 'params_file' not in {text(k) for k, _ in top.launch_arguments}
