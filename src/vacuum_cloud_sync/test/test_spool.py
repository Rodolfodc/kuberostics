"""009b-R02, R05: the JSONL spool (bound, drop-oldest, atomic ack, restart, torn line, threads)."""
import json
import os
import threading

from vacuum_cloud_sync.spool import Spool


def rec(i):
    return {'event_id': f'{i:032x}', 'n': i}


def make(tmp_path, max_events=5, logs=None):
    return Spool(str(tmp_path / 'sub' / 'stuck_spool.jsonl'), max_events, logger=(logs.append if logs is not None else None))


def test_009b_R02_append_flushes_one_json_line_per_record(tmp_path):
    spool = make(tmp_path)
    spool.append(rec(1))
    spool.append(rec(2))
    lines = (tmp_path / 'sub' / 'stuck_spool.jsonl').read_text().splitlines()      # without closing the spool
    assert [json.loads(line)['n'] for line in lines] == [1, 2]
    assert spool.size == 2 and spool.dropped == 0


def test_009b_R02_full_spool_drops_the_oldest_and_counts_it(tmp_path):
    spool = make(tmp_path, max_events=3)
    for i in range(1, 6):
        spool.append(rec(i))
    assert [r['n'] for r in spool.peek_all()] == [3, 4, 5]
    assert spool.dropped == 2
    lines = (tmp_path / 'sub' / 'stuck_spool.jsonl').read_text().splitlines()
    assert [json.loads(line)['n'] for line in lines] == [3, 4, 5]        # the file honours the bound too


def test_009b_R05_ack_removes_by_event_id_and_keeps_the_rest_in_order(tmp_path):
    spool = make(tmp_path)
    for i in range(1, 5):
        spool.append(rec(i))
    spool.ack([rec(1)['event_id'], rec(3)['event_id']])
    assert [r['n'] for r in spool.peek_all()] == [2, 4]
    assert [json.loads(l)['n'] for l in (tmp_path / 'sub' / 'stuck_spool.jsonl').read_text().splitlines()] == [2, 4]


def test_009b_R05_ack_of_a_record_dropped_meanwhile_is_harmless(tmp_path):
    spool = make(tmp_path, max_events=2)
    for i in range(1, 4):
        spool.append(rec(i))              # record 1 was dropped while a worker was publishing it
    spool.ack([rec(1)['event_id']])
    assert [r['n'] for r in spool.peek_all()] == [2, 3]


def test_009b_R05_records_appended_during_an_attempt_survive_the_ack(tmp_path):
    spool = make(tmp_path, max_events=10)
    spool.append(rec(1))
    batch = spool.peek_all()
    spool.append(rec(2))                  # arrives while the worker publishes `batch`
    spool.ack([r['event_id'] for r in batch])
    assert [r['n'] for r in spool.peek_all()] == [2]


def test_009b_R05_ack_rewrites_atomically_with_a_temporary_file_in_the_spool_dir(tmp_path, monkeypatch):
    spool = make(tmp_path)
    spool.append(rec(1))
    spool.append(rec(2))
    calls = []
    real = os.replace
    monkeypatch.setattr(os, 'replace', lambda a, b: (calls.append((a, b)), real(a, b))[1])
    spool.ack([rec(1)['event_id']])
    (src, dst), = calls
    assert os.path.dirname(src) == os.path.dirname(dst) == str(tmp_path / 'sub')
    assert dst.endswith('stuck_spool.jsonl') and src != dst
    assert os.listdir(tmp_path / 'sub') == ['stuck_spool.jsonl']          # no temporary file left


def test_009b_R05_a_failed_rewrite_leaves_the_old_file_and_state(tmp_path, monkeypatch):
    spool = make(tmp_path)
    spool.append(rec(1))
    spool.append(rec(2))

    def boom(a, b):
        raise OSError('disk full')
    monkeypatch.setattr(os, 'replace', boom)
    try:
        spool.ack([rec(1)['event_id']])
    except OSError:
        pass
    assert [r['n'] for r in spool.peek_all()] == [1, 2]
    assert os.listdir(tmp_path / 'sub') == ['stuck_spool.jsonl']


def test_009b_R02_records_survive_a_restart(tmp_path):
    first = make(tmp_path)
    first.append(rec(1))
    first.append(rec(2))
    again = make(tmp_path)
    assert [r['n'] for r in again.peek_all()] == [1, 2]
    again.append(rec(3))
    assert [r['n'] for r in make(tmp_path).peek_all()] == [1, 2, 3]


def test_009b_R02_a_torn_last_line_is_skipped_counted_and_repaired(tmp_path):
    path = tmp_path / 'sub'
    path.mkdir()
    (path / 'stuck_spool.jsonl').write_text(json.dumps(rec(1)) + '\n' + '{"event_id": "abc", "n"')
    logs = []
    spool = make(tmp_path, logs=logs)
    assert [r['n'] for r in spool.peek_all()] == [1]
    assert spool.corrupt == 1 and logs
    spool.append(rec(2))                                          # must not be glued to the torn line
    assert [r['n'] for r in make(tmp_path).peek_all()] == [1, 2]


def test_009b_R02_lines_without_event_id_are_not_loaded(tmp_path):
    path = tmp_path / 'sub'
    path.mkdir()
    (path / 'stuck_spool.jsonl').write_text('{"n": 1}\n[1,2]\n' + json.dumps(rec(2)) + '\n')
    spool = make(tmp_path)
    assert [r['n'] for r in spool.peek_all()] == [2] and spool.corrupt == 2


def test_009b_R02_a_file_over_the_bound_is_trimmed_on_load(tmp_path):
    big = make(tmp_path, max_events=10)
    for i in range(1, 8):
        big.append(rec(i))
    small = make(tmp_path, max_events=3)
    assert [r['n'] for r in small.peek_all()] == [5, 6, 7] and small.dropped == 4


def test_009b_R02_appending_from_two_threads_loses_nothing(tmp_path):
    spool = make(tmp_path, max_events=1000)

    def work(base):
        for i in range(100):
            spool.append(rec(base + i))
    threads = [threading.Thread(target=work, args=(b,)) for b in (0, 1000)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    assert spool.size == 200
    assert len(make(tmp_path, max_events=1000).peek_all()) == 200


def test_009b_R02_peek_all_returns_copies(tmp_path):
    spool = make(tmp_path)
    spool.append(rec(1))
    spool.peek_all()[0]['n'] = 99
    assert spool.peek_all()[0]['n'] == 1
