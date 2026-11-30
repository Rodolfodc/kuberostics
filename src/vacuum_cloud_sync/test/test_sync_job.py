"""009b-R05, R06, R20: the sequence of one sync attempt (publish spool, then weights), with fakes."""
import json
import threading

from vacuum_cloud_sync.spool import Spool
from vacuum_cloud_sync.sync_job import FAILED, OK, PARTIAL, CANCELLED, run_attempt
from vacuum_cloud_sync.weights import DOWNLOADED, FAILED as W_FAILED, NOT_MODIFIED, WeightsResult


class FakePublisher:
    def __init__(self, connect=True, fail_after=None, log=None, on_publish=None):
        self.connect_ok, self.fail_after, self.sent, self.closed, self.connects = connect, fail_after, [], False, 0
        self.on_publish, self.log = on_publish, log if log is not None else []

    def connect(self):
        self.connects += 1
        self.log.append('connect')
        return self.connect_ok

    def publish(self, payload):
        self.log.append('publish')
        if self.on_publish:
            self.on_publish(len(self.sent))
        if self.fail_after is not None and len(self.sent) >= self.fail_after:
            return False
        self.sent.append(json.loads(payload.decode('utf-8')))
        return True

    def close(self):
        self.closed = True


class FakeFetcher:
    def __init__(self, status=NOT_MODIFIED, log=None):
        self.status, self.urls, self.log = status, [], log if log is not None else []

    def fetch(self, url):
        self.log.append('fetch')
        self.urls.append(url)
        return WeightsResult(self.status, '"e"' if self.status == DOWNLOADED else None, '')


def spool_with(tmp_path, n):
    spool = Spool(str(tmp_path / 's.jsonl'), 100)
    for i in range(n):
        spool.append({'event_id': f'{i:032x}', 'n': i})
    return spool


def attempt(spool, publisher, fetcher, url='http://x/w', cancel=None, ack_batch=2):
    return run_attempt(spool, publisher, fetcher, url, cancel or threading.Event(), ack_batch=ack_batch)


def test_009b_R05_all_records_are_published_in_order_acked_and_then_weights_are_fetched(tmp_path):
    log = []
    spool, pub, fetcher = spool_with(tmp_path, 5), FakePublisher(log=log), FakeFetcher(log=log)
    out = attempt(spool, pub, fetcher)
    assert [r['n'] for r in pub.sent] == [0, 1, 2, 3, 4]
    assert spool.size == 0
    assert out.result == OK and out.sent == 5 and out.weights == NOT_MODIFIED
    assert log == ['connect'] + ['publish'] * 5 + ['fetch']             # records first, weights last
    assert pub.closed and fetcher.urls == ['http://x/w']


def test_009b_R05_first_failure_stops_publishing_keeps_the_rest_and_still_fetches_weights(tmp_path):
    spool, pub, fetcher = spool_with(tmp_path, 5), FakePublisher(fail_after=2), FakeFetcher(status=DOWNLOADED)
    out = attempt(spool, pub, fetcher)
    assert [r['n'] for r in spool.peek_all()] == [2, 3, 4]               # 0 and 1 acknowledged, 2 had no PUBACK
    assert out.result == PARTIAL and out.sent == 2 and out.publish_error
    assert len(pub.sent) == 2 and fetcher.urls                            # went on to the weights step
    assert out.weights == DOWNLOADED


def test_009b_R05_connect_failure_publishes_nothing_keeps_the_spool_and_goes_to_weights(tmp_path):
    spool, pub, fetcher = spool_with(tmp_path, 3), FakePublisher(connect=False), FakeFetcher(status=W_FAILED)
    out = attempt(spool, pub, fetcher)
    assert spool.size == 3 and pub.sent == []
    assert out.result == FAILED and out.sent == 0
    assert fetcher.urls == ['http://x/w']


def test_009b_R05_a_failing_publisher_keeps_a_record_until_its_ack_in_the_same_run(tmp_path):
    seen = []
    spool = spool_with(tmp_path, 3)

    def check(n_sent):
        seen.append((n_sent, spool.size))
    pub = FakePublisher(on_publish=check)
    attempt(spool, pub, FakeFetcher(), ack_batch=1)
    assert seen == [(0, 3), (1, 2), (2, 1)]            # at the moment of publishing record k, k are gone


def test_009b_R05_nothing_to_send_makes_no_connection_and_only_fetches_weights(tmp_path):
    spool, pub, fetcher = spool_with(tmp_path, 0), FakePublisher(), FakeFetcher()
    out = attempt(spool, pub, fetcher)
    assert pub.connects == 0 and out.result == OK and out.sent == 0


def test_009b_R06_weights_failure_with_everything_published_is_partial(tmp_path):
    out = attempt(spool_with(tmp_path, 2), FakePublisher(), FakeFetcher(status=W_FAILED))
    assert out.result == PARTIAL and out.sent == 2 and out.weights == W_FAILED


def test_009b_R06_empty_weights_url_skips_the_download(tmp_path):
    fetcher = FakeFetcher()
    out = attempt(spool_with(tmp_path, 1), FakePublisher(), fetcher, url='')
    assert fetcher.urls == [] and out.weights is None and out.result == OK
    out = attempt(spool_with(tmp_path, 1), FakePublisher(), None, url='http://x')
    assert out.weights is None


def test_009b_R04_cancel_during_publishing_stops_without_a_further_call_and_keeps_unacked_records(tmp_path):
    cancel = threading.Event()
    log = []
    spool = spool_with(tmp_path, 5)
    pub = FakePublisher(log=log, on_publish=lambda n: cancel.set() if n == 1 else None)
    fetcher = FakeFetcher(log=log)
    out = attempt(spool, pub, fetcher, cancel=cancel, ack_batch=10)
    assert out.result == CANCELLED
    assert log.count('publish') == 2 and 'fetch' not in log             # no network call after the cancel
    assert [r['n'] for r in spool.peek_all()] == [2, 3, 4]               # the two PUBACKed records were acked
    assert pub.closed


def test_009b_R04_cancel_before_start_makes_no_network_call(tmp_path):
    cancel = threading.Event()
    cancel.set()
    pub, fetcher = FakePublisher(), FakeFetcher()
    out = attempt(spool_with(tmp_path, 2), pub, fetcher, cancel=cancel)
    assert out.result == CANCELLED and pub.connects == 0 and fetcher.urls == []


def test_009b_R05_publisher_exception_is_a_failure_not_a_crash_and_is_closed(tmp_path):
    class Boom(FakePublisher):
        def publish(self, payload):
            raise RuntimeError('broker exploded')
    spool, pub = spool_with(tmp_path, 2), Boom()
    out = attempt(spool, pub, FakeFetcher(status=W_FAILED))
    assert out.result == FAILED and 'broker exploded' in out.publish_error and spool.size == 2 and pub.closed


def test_009b_R05_payload_is_utf8_json_without_non_finite_numbers(tmp_path):
    spool = Spool(str(tmp_path / 's.jsonl'), 10)
    spool.append({'event_id': 'a' * 32, 'scan': {'ranges': [None, 1.0]}, 'note': 'ç'})
    payloads = []

    class Pub(FakePublisher):
        def publish(self, payload):
            payloads.append(payload)
            return True
    attempt(spool, Pub(), FakeFetcher())
    assert isinstance(payloads[0], bytes) and json.loads(payloads[0].decode('utf-8'))['scan']['ranges'] == [None, 1.0]
