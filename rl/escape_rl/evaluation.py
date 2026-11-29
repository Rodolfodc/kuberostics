"""Aggregation of episode summaries for the report (008-R20): success rate with a confidence interval, time to success,
truncation rate, contacts and `free_after`, per class and in total.

Toolbox (D-19): numbers in, numbers out.
"""
import math
from typing import Dict, Iterable, List

import numpy as np

CLASS_ORDER = ('corner', 'leg', 'gap', 'wall')


def wilson(k: int, n: int, z: float = 1.96):
    """95 % Wilson interval of a proportion."""
    if n == 0:
        return math.nan, math.nan
    p = k / n
    d = 1.0 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return max(0.0, c - h), min(1.0, c + h)


def summarize(rows: List[dict]) -> dict:
    """One group of episodes (all rows share the agent and the class selection)."""
    n = len(rows)
    succ = [r for r in rows if r['success']]
    times = [r['time_to_success_s'] for r in succ]
    lo, hi = wilson(len(succ), n)
    return {
        'n': n, 'success_rate': len(succ) / n if n else math.nan, 'success_lo': lo, 'success_hi': hi,
        'time_median_s': float(np.median(times)) if times else math.nan,
        'time_p90_s': float(np.percentile(times, 90)) if times else math.nan,
        'truncation_rate': sum(1 for r in rows if r['truncated']) / n if n else math.nan,
        'contacts_mean': float(np.mean([r['contacts'] for r in rows])) if n else math.nan,
        'free_after_rate': sum(1 for r in rows if r['free_after']) / n if n else math.nan,
        'free_ahead_median_m': float(np.median([r['free_ahead_m'] for r in rows])) if n else math.nan,
        'policy_errors': sum(1 for r in rows if r.get('policy_error')),
    }


def by_class(rows: Iterable[dict]) -> Dict[str, dict]:
    rows = list(rows)
    out = {c: summarize([r for r in rows if r['cls'] == c]) for c in CLASS_ORDER if any(r['cls'] == c for r in rows)}
    out['all'] = summarize(rows)
    return out
