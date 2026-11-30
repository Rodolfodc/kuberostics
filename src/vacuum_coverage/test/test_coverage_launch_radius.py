"""coverage.launch.py robot_radius_m hand-off (spec 011-R06): only a positive radius overrides the node default."""
import importlib.util
import pathlib

import pytest
from launch.actions import DeclareLaunchArgument
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch import LaunchContext

LAUNCH = pathlib.Path(__file__).resolve().parents[1] / 'launch' / 'coverage.launch.py'


def load():
    spec = importlib.util.spec_from_file_location('coverage_launch_radius', LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_011_R06_only_a_positive_radius_overrides():
    module = load()
    assert module.radius_override('0.0') == {} and module.radius_override('0.34') == {'robot_radius_m': 0.34}
    with pytest.raises(ValueError):
        module.radius_override('-1')


def test_011_R06_coverage_launch_declares_robot_radius_m_default_zero():
    declared = {e.name: perform_substitutions(LaunchContext(), normalize_to_list_of_substitutions(e.default_value))
                for e in load().generate_launch_description().entities
                if isinstance(e, DeclareLaunchArgument) and e.name == 'robot_radius_m'}
    assert declared == {'robot_radius_m': '0.0'}
