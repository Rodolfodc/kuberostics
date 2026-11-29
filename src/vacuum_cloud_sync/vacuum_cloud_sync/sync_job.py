"""One sync attempt (spec 009b-R05 then R06): publish the spool, then fetch the weights. Pure: the publisher and
the fetcher are injected. It runs on a worker thread; `cancel` is checked before every network call."""
import json
import threading
from dataclasses import dataclass
from typing import Optional

from vacuum_cloud_sync.weights import CANCELLED as W_CANCELLED

OK, PARTIAL, FAILED, CANCELLED = 'ok', 'partial', 'failed', 'cancelled'


@dataclass
class AttemptResult:
    result: str
    sent: int = 0
    publish_error: str = ''
    weights: Optional[str] = None            # a weights.py status, or None when the step was skipped
    weights_reason: str = ''
    etag: Optional[str] = None


def run_attempt(spool, publisher, fetcher, weights_url: str, cancel: threading.Event,
                ack_batch: int = 20) -> AttemptResult:
    """`publisher`: connect() -> bool, publish(bytes) -> bool (True only after the PUBACK), close().
    `fetcher`: fetch(url) -> WeightsResult, or None for no download. Records are acknowledged to the spool in
    batches (and at the end), never before their PUBACK; a crash in between only means a duplicate, which the cloud
    drops by event_id."""
    out = AttemptResult(CANCELLED)
    publish_failed = False
    records = spool.peek_all()
    pending = []
    if cancel.is_set():
        return out
    if records:
        try:
            if not publisher.connect():
                publish_failed, out.publish_error = True, 'connect failed'
            else:
                for record in records:
                    if cancel.is_set():
                        break
                    if not publisher.publish(json.dumps(record, allow_nan=False).encode('utf-8')):
                        publish_failed, out.publish_error = True, 'no PUBACK'
                        break
                    pending.append(record['event_id'])
                    out.sent += 1
                    if len(pending) >= ack_batch:
                        spool.ack(pending)
                        pending = []
        except Exception as error:                          # a broken client must not kill the worker
            publish_failed, out.publish_error = True, f'{type(error).__name__}: {error}'
        finally:
            try:
                if pending:
                    spool.ack(pending)
            except OSError as error:
                publish_failed, out.publish_error = True, f'spool ack failed: {error}'
            try:
                publisher.close()
            except Exception:
                pass
    if cancel.is_set():
        return out
    weights_failed = False
    if fetcher is not None and weights_url:
        weights = fetcher.fetch(weights_url)
        if weights.status == W_CANCELLED:
            return out
        out.weights, out.weights_reason, out.etag = weights.status, weights.reason, weights.etag
        weights_failed = weights.status in ('failed', 'rejected')
    if not publish_failed and not weights_failed:
        out.result = OK
    elif out.sent > 0 or out.weights in ('downloaded', 'not_modified'):
        out.result = PARTIAL
    else:
        out.result = FAILED
    return out
