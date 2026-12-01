"""Dock strategy manifests, discovery and the launch decision (spec 012, D-44, D-45). Pure Python, no ROS imports.

A strategy is one small YAML file in `strategies/` (the way `robots/<name>.yaml` serves the robot profile): the
nodes the launch starts, the Nav2 lifecycle manager that owns `docking_server` (`nav` or `core`), the timeout
parameters `sim_slowdown` scales. Errors say the file and the field (012-R70, R76).
"""
import os
from dataclasses import dataclass
from typing import Callable, Dict, List, Optional, Tuple

import yaml

MANAGERS = ('nav', 'core')
BEACONS = ('sim', 'ia368ii')
DEFAULT_STRATEGY = 'opennav'
FALLBACK_STRATEGY = 'ia368ii'
SERVER_NAME = 'docking_server'
_KEYS = {'name', 'manager', 'nodes', 'timeout_params', 'profile_adapter'}
_NODE_KEYS = {'package', 'executable', 'name', 'params', 'manager', 'uses_profile', 'timeouts'}


class StrategyError(ValueError):
    """Unknown strategy, invalid manifest or a combination that cannot start."""


@dataclass(frozen=True)
class NodeSpec:
    package: str
    executable: str
    name: str
    params: Tuple[str, ...] = ()
    manager: str = 'core'
    uses_profile: bool = False
    timeouts: Tuple[Tuple[str, float], ...] = ()    # (parameter, value at real time), scaled by sim_slowdown


@dataclass(frozen=True)
class Manifest:
    name: str
    manager: str                       # the manager that owns docking_server
    nodes: Tuple[NodeSpec, ...]
    timeout_params: Tuple[str, ...] = ()
    profile_adapter: str = ''
    path: str = ''

    @property
    def dock_goal_enabled(self) -> bool:
        return bool(self.nodes)

    def docking_server(self) -> Optional[NodeSpec]:
        return next((n for n in self.nodes if n.name == SERVER_NAME), None)

    def node_manager(self, node_name: str) -> str:
        return next(n.manager for n in self.nodes if n.name == node_name)

    def node_names_for(self, manager: str) -> List[str]:
        """Names the launch appends to the `node_names` of `manager` (012-R71)."""
        return [n.name for n in self.nodes if n.manager == manager]

    def packages(self) -> List[str]:
        return sorted({n.package for n in self.nodes})


@dataclass(frozen=True)
class LaunchDecision:
    strategy: Manifest
    beacon: str
    fallback_reason: str = ''          # not empty when the implicit default could not start (D-45)


def default_strategies_dir() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('vacuum_dock'), 'strategies')
    except Exception:
        return os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'strategies')


def available_strategies(directory: Optional[str] = None) -> List[str]:
    directory = directory or default_strategies_dir()
    if not os.path.isdir(directory):
        return []
    return sorted(f[:-5] for f in os.listdir(directory) if f.endswith('.yaml'))


def resolve_strategy(name: str, directory: Optional[str] = None) -> Manifest:
    directory = directory or default_strategies_dir()
    path = os.path.join(directory, f'{name}.yaml')
    if not name or os.sep in name or not os.path.isfile(path):
        raise StrategyError(f'unknown dock strategy {name!r}; available: '
                            f'{", ".join(available_strategies(directory)) or "none"}')
    return load_manifest(path, name)


def load_manifest(path: str, expected_name: str) -> Manifest:
    try:
        with open(path) as handle:
            doc = yaml.safe_load(handle)
    except (OSError, yaml.YAMLError) as exc:
        raise StrategyError(f'{path}: cannot read ({exc})') from exc
    if not isinstance(doc, dict):
        raise StrategyError(f'{path}: expected a mapping')
    missing = sorted({'name', 'manager', 'nodes'} - set(doc))
    if missing:
        raise StrategyError(f'{path}: missing key {missing}')
    extra = sorted(set(doc) - _KEYS)
    if extra:
        raise StrategyError(f'{path}: unknown key {extra}')
    if doc['name'] != expected_name:
        raise StrategyError(f"{path}: name {doc['name']!r} differs from the file name {expected_name!r}")
    if doc['manager'] not in MANAGERS:
        raise StrategyError(f"{path}: manager must be 'nav' or 'core', got {doc['manager']!r}")
    timeouts = doc.get('timeout_params', [])
    if not isinstance(timeouts, list) or not all(isinstance(t, str) for t in timeouts):
        raise StrategyError(f'{path}: timeout_params must be a list of parameter names, got {timeouts!r}')
    nodes = _nodes(path, doc['nodes'], doc['manager'])
    servers = [n for n in nodes if n.name == SERVER_NAME]
    if nodes and len(servers) != 1:
        raise StrategyError(f'{path}: a strategy with nodes needs exactly one node named {SERVER_NAME}, '
                            f'found {len(servers)}')
    return Manifest(doc['name'], doc['manager'], nodes, tuple(timeouts), str(doc.get('profile_adapter', '')), path)


def _nodes(path: str, raw, default_manager: str) -> Tuple[NodeSpec, ...]:
    if not isinstance(raw, list):
        raise StrategyError(f'{path}: nodes must be a list')
    nodes = []
    for i, entry in enumerate(raw):
        where = f'{path}: nodes.{i}'
        if not isinstance(entry, dict):
            raise StrategyError(f'{where}: expected a mapping')
        for key in ('package', 'executable', 'name'):
            if not isinstance(entry.get(key), str) or not entry[key]:
                raise StrategyError(f'{where}: missing or invalid {key}')
        extra = sorted(set(entry) - _NODE_KEYS)
        if extra:
            raise StrategyError(f'{where}: unknown key {extra}')
        manager = entry.get('manager', default_manager)
        if manager not in MANAGERS:
            raise StrategyError(f"{where}: manager must be 'nav' or 'core', got {manager!r}")
        nodes.append(NodeSpec(entry['package'], entry['executable'], entry['name'],
                              tuple(entry.get('params', [])), manager, bool(entry.get('uses_profile', False)),
                              _timeouts(where, entry.get('timeouts', {}))))
    return tuple(nodes)


def _timeouts(where: str, raw) -> Tuple[Tuple[str, float], ...]:
    if not (isinstance(raw, dict) and all(isinstance(k, str) and isinstance(v, (int, float)) and v > 0.0
                                          for k, v in raw.items())):
        raise StrategyError(f'{where}: timeouts must map parameter names to seconds > 0, got {raw!r}')
    return tuple((name, float(value)) for name, value in raw.items())


def decide_launch(strategy: str, beacon: str, nav: bool, directory: Optional[str],
                  package_exists: Callable[[str], bool]) -> LaunchDecision:
    """What the launch starts (012-R20 to R22, D-45).

    `strategy` and `beacon` are empty for the implicit default (`opennav`, `sim`). An explicitly named strategy that
    cannot start raises StrategyError (the launch fails with the reason); the implicit default falls back to
    `ia368ii` with `beacon:=ia368ii`, and the reason goes in `fallback_reason` for an ERROR log, so the robot still
    runs (Art. IV).
    """
    if beacon and beacon not in BEACONS:
        raise StrategyError(f"beacon must be 'sim' or 'ia368ii', got {beacon!r}")
    implicit = not strategy
    name = strategy or DEFAULT_STRATEGY
    try:
        manifest = resolve_strategy(name, directory)
        _check_can_start(manifest, beacon, nav, package_exists)
    except StrategyError as exc:
        if not implicit:
            raise
        legacy = resolve_strategy(FALLBACK_STRATEGY, directory)
        return LaunchDecision(legacy, 'ia368ii', f'default strategy {name!r} cannot start ({exc}); '
                                                  f'falling back to {FALLBACK_STRATEGY!r} with beacon:=ia368ii')
    return LaunchDecision(manifest, beacon or 'sim')


def _check_can_start(manifest: Manifest, beacon: str, nav: bool, package_exists: Callable[[str], bool]) -> None:
    if not manifest.dock_goal_enabled:
        return
    if beacon == 'ia368ii':
        raise StrategyError(f"strategy {manifest.name!r} needs the real beam: use beacon:=sim, "
                            f"beacon:=ia368ii publishes random values")
    if manifest.manager == 'nav' and not nav:
        raise StrategyError(f"strategy {manifest.name!r} runs under lifecycle_manager_nav: it needs nav:=true "
                            f"(with_sequencer:=true)")
    for package in manifest.packages():
        if not package_exists(package):
            raise StrategyError(f"package {package!r} of strategy {manifest.name!r} is not installed "
                                f"(rosdep install --from-paths src)")
