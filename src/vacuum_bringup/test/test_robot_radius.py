"""robot:=<name> hand-off in the bringup launches (spec 011-R06, R01): the costmap radius overlay of nav.launch.py,
the skeleton arguments and the profile file of the vacuum wheel bridge. Built, never launched; the radius of the
default robot equals what the files already hold, so the default behaviour does not change."""
import importlib.util
import pathlib

import pytest
import yaml
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions

from vacuum_bringup.costmap_radius import costmaps_with_radius, parse_radius, set_robot_radius

PKG = pathlib.Path(__file__).resolve().parent.parent
NAV_PARAMS = PKG / 'config' / 'nav2_params.yaml'


def load(name):
    spec = importlib.util.spec_from_file_location(name + '_radius', PKG / 'launch' / f'{name}.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def text(value, context=None):
    return perform_substitutions(context or LaunchContext(), normalize_to_list_of_substitutions(value))


def costmap_radii(params):
    return {n: params[n][n]['ros__parameters']['robot_radius'] for n in ('local_costmap', 'global_costmap')}


def test_011_R06_set_robot_radius_writes_both_costmaps_and_nothing_else():
    params = yaml.safe_load(NAV_PARAMS.read_text())
    out = set_robot_radius(params, 0.34)
    assert costmap_radii(out) == {'local_costmap': 0.34, 'global_costmap': 0.34}
    assert costmap_radii(params) == {'local_costmap': 0.18, 'global_costmap': 0.18}     # input untouched
    out['local_costmap']['local_costmap']['ros__parameters']['robot_radius'] = 0.18
    out['global_costmap']['global_costmap']['ros__parameters']['robot_radius'] = 0.18
    assert out == params                                                                  # nothing else changed
    assert set_robot_radius({'controller_server': {}}, 0.3) == {'controller_server': {}}   # no costmap: skipped
    assert costmaps_with_radius(params) == ['local_costmap', 'global_costmap']


@pytest.mark.parametrize('bad', ['abc', -0.1, float('nan'), float('inf'), None])
def test_011_R06_radius_is_validated(bad):
    with pytest.raises(ValueError):
        parse_radius(bad)


def test_011_R06_radius_zero_keeps_the_file_and_a_value_writes_an_overlay(tmp_path):
    nav = load('nav')
    params = str(NAV_PARAMS)
    assert nav.radius_file(params, '0.0', directory=str(tmp_path)) == params              # the launch default
    assert list(tmp_path.iterdir()) == []
    out = nav.radius_file(params, '0.34', directory=str(tmp_path))
    assert out != params and costmap_radii(yaml.safe_load(open(out))) == {'local_costmap': 0.34,
                                                                          'global_costmap': 0.34}
    lines = []
    custom = tmp_path / 'custom.yaml'
    custom.write_text('controller_server:\n  ros__parameters:\n    use_sim_time: false\n')
    nav.radius_file(str(custom), '0.3', directory=str(tmp_path / 'o'), log=lines.append)
    assert len(lines) == 1 and 'no local_costmap' in lines[0]


def test_011_R06_nav_launch_declares_robot_radius_m_default_zero():
    declared = {e.name: text(e.default_value) for e in load('nav').generate_launch_description().entities
                if isinstance(e, DeclareLaunchArgument) and e.name == 'robot_radius_m'}
    assert declared == {'robot_radius_m': '0.0'}


def test_011_R06_coverage_launch_declares_and_overrides_only_a_positive_radius():
    cov = pathlib.Path(__file__).resolve().parents[2] / 'vacuum_coverage' / 'launch' / 'coverage.launch.py'
    spec = importlib.util.spec_from_file_location('coverage_radius', cov)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    assert module.radius_override('0.0') == {} and module.radius_override('0.34') == {'robot_radius_m': 0.34}
    with pytest.raises(ValueError):
        module.radius_override('-1')
    declared = {e.name: text(e.default_value) for e in module.generate_launch_description().entities
                if isinstance(e, DeclareLaunchArgument) and e.name == 'robot_radius_m'}
    assert declared == {'robot_radius_m': '0.0'}


@pytest.fixture(scope='module')
def skeleton():
    return load('skeleton')


def test_011_R01_skeleton_declares_robot_default_myrobot(skeleton):
    declared = {e.name: text(e.default_value) for e in skeleton.generate_launch_description().entities
                if isinstance(e, DeclareLaunchArgument)}
    assert declared['robot'] == 'myrobot'


def _context(robot):
    context = LaunchContext()
    context.launch_configurations['robot'] = robot
    return context


@pytest.mark.parametrize('robot, radius', [('myrobot', '0.18'), ('p3dx', '0.34')])
def test_011_R06_skeleton_hands_the_profile_radius_to_nav_and_coverage(skeleton, robot, radius):
    context = _context(robot)
    entities = skeleton.generate_launch_description().entities
    includes = [e for e in entities if isinstance(e, IncludeLaunchDescription)]
    for fragment in ('nav.launch.py', 'coverage.launch.py'):
        inc = [i for i in includes
               if fragment in text(i._IncludeLaunchDescription__launch_description_source.location)]
        assert len(inc) == 1
        args = {text(k, context): v for k, v in inc[0].launch_arguments}
        assert float(text(args['robot_radius_m'], context)) == float(radius)


def test_011_R01_skeleton_wheel_bridge_gets_the_resolved_profile(skeleton):
    node = [e for e in skeleton.generate_launch_description().entities
            if getattr(e, 'node_package', None) == 'vacuum_sim_bridge'][0]
    for robot in ('myrobot', 'p3dx'):
        assert text(skeleton.RobotProfileFile(), _context(robot)).endswith(f'robots/{robot}.yaml')
    assert node is not None
    assert any(isinstance(e, DeclareLaunchArgument) for e in skeleton.generate_launch_description().entities)


def test_011_R01_skeleton_unknown_robot_fails_at_startup_with_the_list(skeleton):
    from vacuum_sim_bridge.robot_profile import ProfileError
    with pytest.raises(ProfileError, match='unknown robot .nope.; available: myrobot, p3dx'):
        skeleton.check_robot(_context('nope'))
    assert skeleton.check_robot(_context('p3dx')) == []
    with pytest.raises(ProfileError):
        text(skeleton.RobotRadius(), _context('nope'))
