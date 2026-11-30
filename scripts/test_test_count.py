"""Tests of scripts/test_count.py: a repeat run that executes 0 tests must be a failure, not a pass. Pure logic, no Docker."""
import pathlib
import subprocess
import sys

sys.path.insert(0, str(pathlib.Path(__file__).parent))
import test_count  # noqa: E402

SCRIPT = pathlib.Path(__file__).parent / 'test_count.py'
OK = 'Summary: 12 tests, 0 errors, 0 failures, 1 skipped\n'
ZERO = 'Summary: 0 tests, 0 errors, 0 failures, 0 skipped\n'
ALL_SKIPPED = 'Summary: 3 tests, 0 errors, 0 failures, 3 skipped\n'


def test_normal_run_counts_executed_tests():
    assert test_count.executed(OK) == 11


def test_zero_tests_is_zero():
    assert test_count.executed(ZERO) == 0


def test_all_skipped_is_zero():
    assert test_count.executed(ALL_SKIPPED) == 0


def test_unreadable_summary_is_zero():
    assert test_count.executed('') == 0
    assert test_count.executed('colcon crashed\n') == 0


def test_stale_summary_with_pytest_selecting_nothing_is_zero():
    log = '============ 12 deselected in 0.4s ============\nno tests ran in 0.4s\n'
    assert test_count.executed(OK, log) == 0


def test_pytest_that_ran_tests_is_not_zeroed():
    assert test_count.executed(OK, '=== 11 passed, 1 skipped in 3s ===\n') == 11


def _run(tmp_path, text):
    f = tmp_path / 'result.txt'
    f.write_text(text)
    return subprocess.run([sys.executable, '-I', str(SCRIPT), str(f)], capture_output=True, text=True)


def test_cli_exit_codes(tmp_path):
    assert _run(tmp_path, OK).returncode == 0
    r = _run(tmp_path, ZERO)
    assert r.returncode == 1 and r.stdout.strip() == '0'


def _repeat(tmp_path, env_extra, *args):
    """Runs scripts/repeat-test-docker.sh with a fake `docker` that records its arguments (no Docker needed)."""
    import os
    shim = tmp_path / 'bin'
    shim.mkdir(exist_ok=True)
    rec = tmp_path / 'docker-args.txt'
    (shim / 'docker').write_text(f'#!/bin/sh\necho "$@" > {rec}\nexit 0\n')
    (shim / 'docker').chmod(0o755)
    env = dict(os.environ, PATH=f'{shim}:{os.environ["PATH"]}', **env_extra)
    script = pathlib.Path(__file__).parent / 'repeat-test-docker.sh'
    r = subprocess.run(['bash', str(script), *args], capture_output=True, text=True, env=env, cwd=tmp_path)
    return r, (rec.read_text() if rec.exists() else '')


def test_repeat_script_passes_launch_test_env_into_the_container(tmp_path):
    r, docker_args = _repeat(tmp_path, {'REPEAT_ENV': 'VACUUM_CONTRACT_LIVE=1'}, 'jazzy', 'vacuum_contract_tests', 'test_live', '2')
    assert r.returncode == 0, r.stderr
    assert '-e VACUUM_CONTRACT_LIVE=1' in docker_args and '-e TEST_K=test_live' in docker_args


def test_repeat_script_rejects_a_bad_env_entry(tmp_path):
    r, docker_args = _repeat(tmp_path, {'REPEAT_ENV': 'lower=1'}, 'jazzy', 'vacuum_contract_tests', 'x', '1')
    assert r.returncode == 2 and docker_args == ''
    r, docker_args = _repeat(tmp_path, {'REPEAT_ENV': 'A=$(id)'}, 'jazzy', 'vacuum_contract_tests', 'x', '1')
    assert r.returncode == 2 and docker_args == ''
