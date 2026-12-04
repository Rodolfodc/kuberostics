"""Pure tests of the QoS verdict of explore_action_probe.py; no ROS or simulator needed (pytest tools/sim_bench/test_explore_action_probe.py)."""
from explore_action_probe import combine, diff_verdicts, parse_topic_info, qos_compatible, verdict, verdict_line

INFO = """Type: action_msgs/msg/GoalStatusArray

Publisher count: 1

Node name: exploration_server
Node namespace: /
Topic type: action_msgs/msg/GoalStatusArray
Endpoint type: PUBLISHER
GID: 01.0f
QoS profile:
  Reliability: RELIABLE
  History (Depth): UNKNOWN
  Durability: TRANSIENT_LOCAL
  Lifespan: 2147483651294967295 nanoseconds

Subscription count: 1

Node name: supervisor
Node namespace: /
Topic type: action_msgs/msg/GoalStatusArray
Endpoint type: SUBSCRIPTION
QoS profile:
  Reliability: RELIABLE
  History (Depth): 10
  Durability: TRANSIENT_LOCAL
"""


def ep(kind, node, rel='RELIABLE', dur='VOLATILE'):
    return {'node': node, 'namespace': '/', 'kind': kind, 'reliability': rel, 'durability': dur, 'depth': '10'}


def test_parse_topic_info():
    eps = parse_topic_info(INFO)
    assert [(e['node'], e['kind'], e['durability']) for e in eps] == [
        ('exploration_server', 'PUBLISHER', 'TRANSIENT_LOCAL'), ('supervisor', 'SUBSCRIPTION', 'TRANSIENT_LOCAL')]
    assert eps[1]['depth'] == '10'


def test_reliable_transient_local_publisher_matches_anything():
    pub = ep('PUBLISHER', 's', 'RELIABLE', 'TRANSIENT_LOCAL')
    for rel in ('RELIABLE', 'BEST_EFFORT'):
        for dur in ('VOLATILE', 'TRANSIENT_LOCAL'):
            assert qos_compatible(pub, ep('SUBSCRIPTION', 'c', rel, dur)) == 'Y'


def test_volatile_publisher_does_not_match_transient_local_subscriber():
    assert qos_compatible(ep('PUBLISHER', 's', 'RELIABLE', 'VOLATILE'), ep('SUBSCRIPTION', 'c', 'RELIABLE', 'TRANSIENT_LOCAL')) == 'N'
    assert qos_compatible(ep('PUBLISHER', 's', 'RELIABLE', 'VOLATILE'), ep('SUBSCRIPTION', 'c', 'RELIABLE', 'VOLATILE')) == 'Y'


def test_best_effort_publisher_does_not_match_reliable_subscriber():
    assert qos_compatible(ep('PUBLISHER', 's', 'BEST_EFFORT', 'TRANSIENT_LOCAL'), ep('SUBSCRIPTION', 'c', 'RELIABLE', 'VOLATILE')) == 'N'
    assert qos_compatible(ep('PUBLISHER', 's', 'BEST_EFFORT', 'VOLATILE'), ep('SUBSCRIPTION', 'c', 'BEST_EFFORT', 'VOLATILE')) == 'Y'


def test_unknown_qos_is_unknown_but_a_certain_mismatch_wins():
    assert qos_compatible(ep('PUBLISHER', 's', 'UNKNOWN'), ep('SUBSCRIPTION', 'c')) == 'unknown'
    assert qos_compatible(ep('PUBLISHER', 's', 'UNKNOWN', 'VOLATILE'), ep('SUBSCRIPTION', 'c', 'RELIABLE', 'TRANSIENT_LOCAL')) == 'N'


def test_combine():
    assert combine([]) == 'unknown'
    assert combine(['Y', 'unknown']) == 'unknown'
    assert combine(['Y', 'N', 'unknown']) == 'N'
    assert combine(['Y', 'Y']) == 'Y'


def test_verdict_healthy_and_missing_pieces():
    eps = parse_topic_info(INFO)
    assert verdict_line(verdict(eps, eps)) == 'VERDICT server_pub=Y supervisor_sub=Y qos_compatible=Y'
    only_server = [e for e in eps if e['node'] == 'exploration_server']
    v = verdict(only_server, only_server)
    assert (v['server_pub'], v['supervisor_sub'], v['qos_compatible']) == ('Y', 'N', 'unknown')
    assert verdict(None, None) == {'server_pub': 'N', 'supervisor_sub': 'N', 'qos_compatible': 'unknown'}


def test_verdict_flags_mismatch_on_feedback_only():
    status = parse_topic_info(INFO)
    feedback = [ep('PUBLISHER', 'exploration_server', 'BEST_EFFORT', 'VOLATILE'), ep('SUBSCRIPTION', 'supervisor', 'RELIABLE', 'VOLATILE')]
    assert verdict(status, feedback)['qos_compatible'] == 'N'


def test_diff_verdicts():
    assert diff_verdicts(None, {'a': 1}) == []
    assert diff_verdicts({'a': 1, 'b': 2}, {'a': 1, 'b': 2}) == []
    assert diff_verdicts({'a': 1, 'b': 2}, {'a': 1, 'b': 3}) == ['b: 2 -> 3']
