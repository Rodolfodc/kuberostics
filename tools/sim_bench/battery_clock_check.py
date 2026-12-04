#!/usr/bin/env python3
"""Checks battery_clock.log: the IA368II battery follows simulation time only if the LAST line is "Boolean value is: True".
Pure file parsing (no ROS, no simulator). CLI: battery_clock_check.py LOGS_DIR [--wait SECONDS]; exit 0 = True, 1 = not True / missing / FAIL."""
import os
import sys
import time

OK_LINE = 'Boolean value is: True'


def clock_ok(text):
    """True when the last non-empty line of the log is the True line."""
    lines = [ln.strip() for ln in (text or '').splitlines() if ln.strip()]
    return bool(lines) and lines[-1] == OK_LINE


def describe(text):
    lines = [ln.strip() for ln in (text or '').splitlines() if ln.strip()]
    last = lines[-1] if lines else 'n/a'
    return last if clock_ok(text) else f'WARNING battery on WALL time (last line: {last})'


def read(logs):
    try:
        with open(os.path.join(logs, 'battery_clock.log'), errors='replace') as f:
            return f.read()
    except OSError:
        return ''


def main(argv):
    logs = argv[1]
    wait = float(argv[argv.index('--wait') + 1]) if '--wait' in argv else 0.0
    end = time.time() + wait
    while not clock_ok(read(logs)) and time.time() < end and 'FAIL:' not in read(logs):
        time.sleep(2)
    text = read(logs)
    print(describe(text))
    return 0 if clock_ok(text) else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv))
