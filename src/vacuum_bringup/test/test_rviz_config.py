"""Tests of the RViz2 integration (display only; no contract change).

The config must parse, use fixed frame map, and reference only topics of the contract plus the stock Nav2
outputs (third-party topics that are not ours); the launch file and the skeleton `rviz` argument must load.
"""
import importlib.util
import pathlib

import pytest
import yaml
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions

PKG = pathlib.Path(__file__).resolve().parent.parent
CONFIG = PKG / 'rviz' / 'vacuum.rviz'
CONTRACT = PKG.parent.parent / 'specs' / '000-system' / 'contracts' / 'topics.yaml'
# stock Nav2 outputs of planner_server / controller_server (frozen third-party names, not ours)
NAV2_STOCK = {'/global_costmap/costmap', '/local_costmap/costmap', '/plan'}


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def displays():
    return yaml.safe_load(CONFIG.read_text())['Visualization Manager']['Displays']


def test_config_parses_with_fixed_frame_map():
    """RVIZ-R01: the file is valid YAML and the fixed frame is map."""
    assert yaml.safe_load(CONFIG.read_text())['Visualization Manager']['Global Options']['Fixed Frame'] == 'map'


def test_config_topics_are_contract_or_nav2_stock():
    """RVIZ-R02: no invented topic (Art. I)."""
    contract = {t['name'] for t in yaml.safe_load(CONTRACT.read_text())['topics']}
    topics = {d['Topic']['Value'] for d in displays() if 'Topic' in d}
    assert topics
    assert not topics - NAV2_STOCK - contract


def test_qos_map_transient_local_scan_best_effort():
    """RVIZ-R03: /map is latched, /scan best effort."""
    by_topic = {d['Topic']['Value']: d['Topic'] for d in displays() if 'Topic' in d}
    assert by_topic['/map']['Durability Policy'] == 'Transient Local'
    assert by_topic['/scan']['Reliability Policy'] == 'Best Effort'


def test_launch_file_loads_with_arguments():
    """RVIZ-R04: rviz.launch.py declares rviz_config and use_sim_time (true) and starts rviz2."""
    desc = load(PKG / 'launch' / 'rviz.launch.py', 'rviz_launch').generate_launch_description()
    args = {a.name: a for a in desc.entities if isinstance(a, DeclareLaunchArgument)}
    assert set(args) == {'rviz_config', 'use_sim_time'}
    assert perform_substitutions(LaunchContext(), normalize_to_list_of_substitutions(
        args['use_sim_time'].default_value)) == 'true'
    assert any(getattr(e, 'node_package', None) == 'rviz2' for e in desc.entities)


def test_skeleton_rviz_argument_defaults_false():
    """RVIZ-R05: headless runs are unaffected."""
    desc = load(PKG / 'launch' / 'skeleton.launch.py', 'skeleton_rviz').generate_launch_description()
    arg = next(a for a in desc.entities if isinstance(a, DeclareLaunchArgument) and a.name == 'rviz')
    assert perform_substitutions(LaunchContext(), normalize_to_list_of_substitutions(arg.default_value)) == 'false'
