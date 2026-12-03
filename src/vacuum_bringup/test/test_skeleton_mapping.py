"""Structure of skeleton.launch.py with the mapping arguments (spec 003): built, never launched."""
import importlib.util
import pathlib

import pytest
import yaml
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions

PKG = pathlib.Path(__file__).resolve().parent.parent
CORE = ['stop_guard', 'coverage_server', 'escape_server', 'stuck_detector', 'supervisor']


@pytest.fixture(scope='module')
def skeleton():
    spec = importlib.util.spec_from_file_location('skeleton_launch', PKG / 'launch' / 'skeleton.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def context_with(**arguments):
    context = LaunchContext()
    context.launch_configurations.update({'mapping': 'false', 'map_file': '', 'map_tf': 'false',
                                        'dock_strategy': 'ia368ii', 'beacon': 'ia368ii', 'nav': 'false',
                                        'with_sequencer': 'false', 'slam_params_file': '', **arguments})
    return context


def text(value, context):
    return perform_substitutions(context, normalize_to_list_of_substitutions(value))


def mapping_include(skeleton, context):
    return next(e for e in skeleton.generate_launch_description().entities
                if isinstance(e, IncludeLaunchDescription)
                and 'mapping.launch.py' in text(e._IncludeLaunchDescription__launch_description_source.location,
                                                context))


def test_003_R26_mapping_is_off_by_default(skeleton):
    declared = {e.name: e for e in skeleton.generate_launch_description().entities
                if isinstance(e, DeclareLaunchArgument)}
    assert text(declared['mapping'].default_value, LaunchContext()) == 'false'
    assert text(declared['map_file'].default_value, LaunchContext()) == ''
    assert mapping_include(skeleton, context_with()).condition.evaluate(context_with()) is False


def test_003_R26_the_include_leaves_the_manager_to_the_skeleton(skeleton):
    context = context_with(mapping='true', map_name='', maps_dir='', sim_slowdown='5.0')
    include = mapping_include(skeleton, context)
    assert include.condition.evaluate(context) is True
    arguments = {text(k, context): text(v, context) for k, v in include.launch_arguments}
    assert arguments['with_manager'] == 'false' and arguments['sim_slowdown'] == '5.0'


def test_003_R05_slam_params_file_is_declared_empty_and_forwarded(skeleton):
    declared = {e.name: e for e in skeleton.generate_launch_description().entities
                if isinstance(e, DeclareLaunchArgument)}
    assert text(declared['slam_params_file'].default_value, LaunchContext()) == ''
    context = context_with(mapping='true', map_name='', maps_dir='', sim_slowdown='5.0', slam_params_file='/p/x.yaml')
    include = mapping_include(skeleton, context)
    arguments = {text(k, context): text(v, context) for k, v in include.launch_arguments}
    assert arguments['slam_params_file'] == '/p/x.yaml'


@pytest.mark.parametrize('mapping,map_file,added', [
    ('false', '', []),
    ('true', '', ['slam_toolbox', 'map_saver', 'room_segmenter']),
    ('true', '/m/house.yaml', ['map_server', 'room_segmenter'])])
def test_003_R26_core_manager_lists_the_nodes_of_the_mode_before_the_supervisor(skeleton, mapping, map_file, added):
    names = yaml.safe_load(skeleton.CoreNodeNames().perform(context_with(mapping=mapping, map_file=map_file)))
    assert names == CORE[:-1] + added + CORE[-1:]


@pytest.mark.parametrize('map_tf', ['true', 'True', '1'])   # every spelling IfCondition includes map_tf for
def test_003_R05_a_second_broadcaster_of_map_to_odom_is_refused(skeleton, map_tf):
    with pytest.raises(RuntimeError, match='drop map_tf'):
        skeleton.check_mapping(context_with(mapping='true', map_tf=map_tf))


@pytest.mark.parametrize('map_tf', ['false', 'False', '0'])
def test_003_R05_mapping_without_map_tf_is_accepted(skeleton, map_tf):
    assert skeleton.check_mapping(context_with(mapping='true', map_tf=map_tf)) == []


def test_003_R06_map_file_without_mapping_is_refused(skeleton):
    with pytest.raises(RuntimeError, match='needs mapping'):
        skeleton.check_mapping(context_with(map_file='/m/house.yaml'))
