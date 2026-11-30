#!/usr/bin/env python3
"""Decides whether a colcon test run really executed tests (used by scripts/container-test.sh, repeat mode).

Usage: test_count.py <colcon-test-result-output> [<colcon-test-log>]
Prints the number of executed tests (the `Summary: N tests` of `colcon test-result`, minus skipped) and exits 0 when it is at least 1,
exits 1 when it is 0 or cannot be read. A `-k` expression that selects nothing, a wrong package name or a test file that was not
collected must never look like a pass. If a test log is given, pytest's own "no tests ran" / "0 selected" lines also count as zero.
"""
import re
import sys

SUMMARY = re.compile(r'^Summary:\s+(\d+)\s+tests?,\s+(\d+)\s+errors?,\s+(\d+)\s+failures?,\s+(\d+)\s+skipped', re.M)
PYTEST_NONE = re.compile(r'no tests ran|collected 0 items|\b0 selected\b|deselected.*\b0 passed', re.I)


def executed(result_text, log_text=''):
    """Number of executed tests, or 0. Pure function (tested without Docker)."""
    found = SUMMARY.findall(result_text)
    if not found:
        return 0
    total, _errors, _failures, skipped = (int(x) for x in found[-1])
    n = total - skipped
    if log_text and PYTEST_NONE.search(log_text) and not re.search(r'\b[1-9]\d* (passed|failed)', log_text):
        return 0
    return max(n, 0)


def main(argv):
    if len(argv) not in (2, 3):
        print(__doc__, file=sys.stderr)
        return 2
    result = open(argv[1], errors='replace').read()
    log = open(argv[2], errors='replace').read() if len(argv) == 3 else ''
    n = executed(result, log)
    print(n)
    return 0 if n >= 1 else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv))
