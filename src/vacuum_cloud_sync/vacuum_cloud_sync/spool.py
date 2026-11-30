"""JSONL spool of the events waiting for the next dock sync (spec 009b-R02, R05). Pure stdlib.

One JSON object per line, each with an `event_id`. Thread-safe: the executor thread appends while a sync worker
publishes and acknowledges. Acknowledging removes records BY `event_id` (not by count), so a record dropped or
added meanwhile never shifts what is removed. Every rewrite goes through a temporary file in the same directory
and `os.replace`, so a crash leaves the old file or the new one. The file is reloaded on construction, which is
what makes the delivery at-least-once across restarts; a torn last line (crash during an append) is skipped,
counted and repaired.
"""
import json
import os
import tempfile
import threading
from typing import Callable, Iterable, List, Optional


class Spool:
    def __init__(self, path: str, max_events: int, logger: Optional[Callable[[str], None]] = None):
        if max_events < 1:
            raise ValueError('max_events must be >= 1')
        self._path = path
        self._max = int(max_events)
        self._log = logger or (lambda message: None)
        self._lock = threading.Lock()
        self._records: List[dict] = []
        self.dropped = 0
        self.corrupt = 0
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        self._load()

    @property
    def size(self) -> int:
        with self._lock:
            return len(self._records)

    def peek_all(self) -> List[dict]:
        """Copies of the records in spool order."""
        with self._lock:
            return [json.loads(json.dumps(r)) for r in self._records]

    def append(self, record: dict) -> int:
        """Append one record and flush it; drops the oldest ones over the bound. Returns how many were dropped."""
        line = json.dumps(record, allow_nan=False, separators=(',', ':'))
        with self._lock:
            self._records.append(json.loads(line))
            dropped = 0
            while len(self._records) > self._max:
                self._records.pop(0)
                dropped += 1
            if dropped:
                self.dropped += dropped
                self._log(f'spool full ({self._max}): dropped {dropped} oldest record(s)')
                self._rewrite_locked()
            else:
                with open(self._path, 'a', encoding='utf-8') as handle:
                    handle.write(line + '\n')
                    handle.flush()          # no fsync here: this runs on the executor thread (009b-R08)
            return dropped

    def ack(self, event_ids: Iterable[str]) -> int:
        """Remove the records with these ids (atomic rewrite). Unknown ids are ignored. Returns the removed count.
        If the rewrite fails, the in-memory state and the file keep the old content and OSError propagates."""
        ids = set(event_ids)
        with self._lock:
            keep = [r for r in self._records if r.get('event_id') not in ids]
            removed = len(self._records) - len(keep)
            if not removed:
                return 0
            old, self._records = self._records, keep
            try:
                self._rewrite_locked()
            except OSError:
                self._records = old
                raise
            return removed

    def _load(self) -> None:
        try:
            with open(self._path, encoding='utf-8') as handle:
                raw = handle.read()
        except FileNotFoundError:
            return
        dirty = bool(raw) and not raw.endswith('\n')
        for line in raw.splitlines():
            if not line.strip():
                continue
            try:
                record = json.loads(line)
                if not isinstance(record, dict) or not isinstance(record.get('event_id'), str):
                    raise ValueError('not a record')
            except ValueError:
                self.corrupt += 1
                dirty = True
                self._log(f'spool: skipped an unreadable line ({len(line)} bytes)')
                continue
            self._records.append(record)
        if len(self._records) > self._max:
            over = len(self._records) - self._max
            self._records = self._records[over:]
            self.dropped += over
            dirty = True
        if dirty:
            self._rewrite_locked()

    def _rewrite_locked(self) -> None:
        directory = os.path.dirname(os.path.abspath(self._path))
        fd, tmp = tempfile.mkstemp(prefix='.stuck_spool.', suffix='.tmp', dir=directory)
        try:
            with os.fdopen(fd, 'w', encoding='utf-8') as handle:
                for record in self._records:
                    handle.write(json.dumps(record, allow_nan=False, separators=(',', ':')) + '\n')
                handle.flush()
                os.fsync(handle.fileno())
            os.replace(tmp, self._path)
        except BaseException:
            try:
                os.unlink(tmp)
            except OSError:
                pass
            raise
