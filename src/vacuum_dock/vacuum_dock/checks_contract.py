"""Conformance row C26: every topic the strategy's nodes use is declared in `topics.yaml` (012-R73, Art. I)."""
from pathlib import Path
from typing import List, Optional

from vacuum_dock.check_result import CheckResult

NAV2_PREFIXES = ('/navigate_to_pose', '/local_costmap', '/tf', '/dock_pose', '/filtered_dock_pose', '/staging_pose',
                 '/docking_trajectory', '/docking_server')
INFRASTRUCTURE = ('/rosout', '/parameter_events', '/bond', '/clock', '/diagnostics')


def declaration_results(topics: List[str], contract: dict) -> List[CheckResult]:
    declared = {e['name'] for section in ('topics', 'actions', 'services') for e in contract.get(section) or []}
    unknown = sorted(t for t in topics if t not in declared and not t.startswith(NAV2_PREFIXES))
    return [CheckResult('C26', '012-R73, Art. I', 'every topic the strategy uses is declared in topics.yaml',
                        'none undeclared', f'undeclared {unknown}' if unknown else 'none undeclared', not unknown)]


def strategy_topics(node, names: List[str]) -> List[str]:
    """Topics published or subscribed by the named nodes, without the ROS infrastructure and action internals."""
    topics = set()
    for name in names:
        for query in (node.get_publisher_names_and_types_by_node, node.get_subscriber_names_and_types_by_node):
            topics.update(topic for topic, _ in query(name, '/'))
    return sorted(t for t in topics if t not in INFRASTRUCTURE and '/_action/' not in t
                  and not t.endswith('/transition_event'))


def load_declared_contract() -> Optional[dict]:
    """The contract when it is reachable (`VACUUM_TOPICS_YAML`, or above the working directory or this package)."""
    try:
        from vacuum_contract_tests.contract import find_contract, load_contract
    except ImportError:
        return None
    for start in (Path.cwd() / 'here', None):
        try:
            return load_contract(find_contract(start))
        except FileNotFoundError:
            pass
    return None


def declared_topics(node, names: List[str]) -> List[CheckResult]:
    """The C26 result, or nothing (listed as not run) when the contract file is not reachable."""
    contract = load_declared_contract()
    return declaration_results(strategy_topics(node, names), contract) if contract is not None else []
