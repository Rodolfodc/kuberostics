"""Actions mapping.launch.py builds per mode (built, never launched): one owner of /map and of map -> odom."""
import importlib.util
import pathlib

import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node

LAUNCH = pathlib.Path(__file__).resolve().parent.parent / 'launch' / 'mapping.launch.py'


@pytest.fixture(scope='module')
def mapping():
    spec = importlib.util.spec_from_file_location('mapping_launch', LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def names(mapping, **arguments):
    context = LaunchContext()
    for entity in mapping.generate_launch_description().entities:
        if isinstance(entity, DeclareLaunchArgument):
            context.launch_configurations[entity.name] = perform_substitutions(context, entity.default_value)
    context.launch_configurations.update(arguments)
    return {perform_substitutions(context, normalize_to_list_of_substitutions(getattr(a, '_Node__node_name')))
            for a in mapping._setup(context) if isinstance(a, Node)}


def test_003_R05_slam_mode_has_no_map_server_and_no_static_transform(mapping):
    assert names(mapping) == {'slam_toolbox', 'map_saver', 'room_segmenter', 'lifecycle_manager_core'}


def test_003_R06_map_file_mode_has_no_slam_toolbox(mapping, tmp_path):
    map_file = tmp_path / 'house.yaml'
    map_file.write_text('image: house.pgm\n')
    assert names(mapping, map_file=str(map_file)) == {
        'map_server', 'map_tf_static', 'room_segmenter', 'lifecycle_manager_core'}


def test_003_R26_without_manager_the_caller_manages_the_nodes(mapping):
    assert 'lifecycle_manager_core' not in names(mapping, with_manager='false')


def test_003_R06_a_missing_map_file_fails_the_launch(mapping):
    with pytest.raises(RuntimeError, match='does not exist'):
        names(mapping, map_file='/nonexistent/house.yaml')


def test_003_R01_laser_odometry_is_refused(mapping):
    with pytest.raises(RuntimeError, match='not implemented'):
        names(mapping, odom_source='laser')


def test_003_R35_exploration_server_runs_only_with_the_flag(mapping, tmp_path):
    assert 'exploration_server' not in names(mapping)
    assert names(mapping, with_exploration='true') == {
        'slam_toolbox', 'map_saver', 'room_segmenter', 'exploration_server', 'lifecycle_manager_core'}
    map_file = tmp_path / 'house.yaml'
    map_file.write_text('image: house.pgm\n')
    assert 'exploration_server' in names(mapping, map_file=str(map_file), with_exploration='true')
