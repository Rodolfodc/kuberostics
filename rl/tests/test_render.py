"""Optional GUI: drawn headless (rgb_array), explicit errors when it cannot run, and no effect on training results."""
import csv
import json
import os
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

from escape_rl import render, viewer
from escape_rl.env2d import EscapeEnv2D, load_env_config

RL = Path(__file__).resolve().parents[1]


def make_env(**kw):
    return EscapeEnv2D('train', render_mode='rgb_array', **kw)


# ---------------------------------------------------------------- pure helpers
def test_outcome_of():
    assert render.outcome_of(True, False) == 'escaped'
    assert render.outcome_of(False, True) == 'timeout'
    assert render.outcome_of(False, False) == 'running'


def test_view_bounds_square_and_contains_everything():
    segs = np.array([[0.0, 0.0, 4.0, 0.0], [0.0, 0.0, 0.0, 2.0]])
    discs = np.array([[5.0, 3.0, 0.2]])
    x0, y0, x1, y1 = render.view_bounds(segs, discs, (1.0, 1.0))
    assert x1 - x0 == pytest.approx(y1 - y0)
    assert x0 < 0.0 and x1 > 5.2 and y0 < 0.0 and y1 > 3.2


def test_view_bounds_with_nothing_has_a_minimum_size():
    x0, y0, x1, y1 = render.view_bounds(np.zeros((0, 4)), np.zeros((0, 3)), (0.0, 0.0))
    assert x1 - x0 == pytest.approx(3.0) and y1 - y0 == pytest.approx(3.0)


def test_check_display_rules():
    with pytest.raises(render.RenderUnavailable, match='DISPLAY'):
        render.check_display({}, 'linux')
    render.check_display({'DISPLAY': ':0'}, 'linux')
    render.check_display({'WAYLAND_DISPLAY': 'wayland-0'}, 'linux')
    render.check_display({'SDL_VIDEODRIVER': 'dummy'}, 'linux')
    render.check_display({}, 'darwin')


# ---------------------------------------------------------------- missing library and no display
def test_missing_library_message_says_how_to_enable(monkeypatch):
    monkeypatch.setitem(sys.modules, 'pygame', None)          # makes "import pygame" raise ImportError
    with pytest.raises(render.RenderUnavailable) as err:
        make_env()
    assert 'pip install -r rl/requirements.txt' in str(err.value) and 'rl/run.sh' in str(err.value)


def test_human_mode_without_display_message(monkeypatch):
    for k in ('DISPLAY', 'WAYLAND_DISPLAY', 'SDL_VIDEODRIVER'):
        monkeypatch.delenv(k, raising=False)
    monkeypatch.setattr(sys, 'platform', 'linux')
    with pytest.raises(render.RenderUnavailable) as err:
        EscapeEnv2D('train', render_mode='human')
    assert 'RL_GUI=1' in str(err.value)


def test_entry_point_exits_with_the_message(monkeypatch):
    monkeypatch.setitem(sys.modules, 'pygame', None)
    with pytest.raises(SystemExit) as err:
        render.require_window()
    assert 'pygame' in str(err.value)


def test_display_open_failure_is_explained(monkeypatch):
    import pygame
    monkeypatch.setenv('DISPLAY', ':99')
    monkeypatch.setenv('SDL_VIDEODRIVER', 'no-such-driver')
    with pytest.raises(render.RenderUnavailable) as err:
        render.load_pygame(window=True)
    assert 'could not open the display' in str(err.value)
    assert pygame.error is not None


def test_unknown_mode_is_rejected():
    with pytest.raises(ValueError):
        EscapeEnv2D('train', render_mode='ansi')
    with pytest.raises(ValueError):
        render.Renderer('ansi')


# ---------------------------------------------------------------- rgb_array, no display
@pytest.fixture
def no_display(monkeypatch):
    for k in ('DISPLAY', 'WAYLAND_DISPLAY', 'SDL_VIDEODRIVER'):
        monkeypatch.delenv(k, raising=False)


def test_rgb_array_frame_without_display(no_display):
    env = make_env(render_size=240)
    env.reset(options={'episode_seed': 1})
    frame = env.render()
    assert frame.shape == (240, 240, 3) and frame.dtype == np.uint8
    assert len(np.unique(frame.reshape(-1, 3), axis=0)) > 5      # walls, body, rays and text, not a blank picture
    env.close()


def test_frames_follow_the_episode_and_are_repeatable(no_display):
    def run():
        env = make_env(render_size=200)
        env.reset(options={'episode_seed': 3})
        first = env.render()
        for _ in range(5):
            env.step(2)
        last = env.render()
        env.close()
        return first, last
    a, b = run(), run()
    assert not np.array_equal(a[0], a[1])
    assert np.array_equal(a[0], b[0]) and np.array_equal(a[1], b[1])


def test_banners_for_escape_and_timeout(no_display):
    env = make_env(render_size=200)
    env.reset(options={'episode_seed': 3, 'horizon_steps': 2})
    running = env.render()
    env.step(2)
    env.step(2)
    assert env.truncated or env.success
    ended = env.render()
    assert not np.array_equal(running, ended)
    env.close()


def test_render_errors_and_close(no_display):
    plain = EscapeEnv2D('train')
    plain.reset(options={'episode_seed': 1})
    with pytest.raises(ValueError, match='render_mode'):
        plain.render()
    plain.render_pause(1.0)                  # nothing to hold, no error
    env = make_env(render_size=100)
    with pytest.raises(RuntimeError, match='before reset'):
        env.render()
    assert env.render_closed is False
    env.close()
    env.close()
    assert env.render_closed is False


def test_rgb_array_is_not_drawn_on_step(no_display, monkeypatch):
    env = make_env(render_size=100)
    calls = []
    monkeypatch.setattr(env._renderer, 'draw', lambda f: calls.append(f))
    env.reset(options={'episode_seed': 1})
    env.step(0)
    assert calls == []


def test_episode_return_matches_rewards():
    env = EscapeEnv2D('train')
    env.reset(options={'episode_seed': 2})
    total = 0.0
    for _ in range(10):
        _, r, term, trunc, _ = env.step(1)
        total += r
        if term or trunc:
            break
    assert env.episode_return == pytest.approx(total)


def test_headless_modules_do_not_import_the_gui(tmp_path):
    code = ('import sys; sys.path[:0] = [%r, %r]; import escape_rl.env2d, escape_rl.viewer, escape_rl.agents; '
            'e = escape_rl.env2d.EscapeEnv2D("train"); e.reset(options={"episode_seed": 1}); e.step(0); '
            'assert "pygame" not in sys.modules and "escape_rl.render" not in sys.modules') % (
        str(RL), str(RL.parent / 'src' / 'vacuum_coverage'))
    out = subprocess.run([sys.executable, '-c', code], capture_output=True, text=True)
    assert out.returncode == 0, out.stderr


# ---------------------------------------------------------------- window mode with an invisible window
def test_human_mode_with_dummy_driver_caps_frame_rate(monkeypatch):
    monkeypatch.setenv('SDL_VIDEODRIVER', 'dummy')
    env = EscapeEnv2D('train', render_mode='human', render_fps=0, render_size=160)
    ticks = []
    monkeypatch.setattr(env._renderer, '_tick', lambda: ticks.append(1))
    env.reset(options={'episode_seed': 1})
    env.step(0)
    assert len(ticks) == 2                                  # one picture per reset and per step
    env.render_enabled = False
    env.step(0)
    assert len(ticks) == 2                                  # episodes the caller did not ask to see are not drawn
    env.render_pause(0.3)
    env.close()


def test_window_close_button_and_escape(monkeypatch):
    import pygame
    monkeypatch.setenv('SDL_VIDEODRIVER', 'dummy')
    env = EscapeEnv2D('train', render_mode='human', render_fps=0, render_size=160)
    env.reset(options={'episode_seed': 1})
    assert not env.render_closed
    pygame.event.post(pygame.event.Event(pygame.KEYDOWN, key=pygame.K_ESCAPE))
    env.step(0)
    assert env.render_closed
    env.step(0)                                             # still runs after the window is gone
    env.render_pause(0.2)
    env.close()
    env = EscapeEnv2D('train', render_mode='human', render_fps=0, render_size=160)
    env.reset(options={'episode_seed': 1})
    pygame.event.post(pygame.event.Event(pygame.QUIT))
    env.step(0)
    assert env.render_closed
    env.close()


def test_pause_is_capped_by_the_frame_rate(monkeypatch):
    monkeypatch.setenv('SDL_VIDEODRIVER', 'dummy')
    r = render.Renderer('human', fps=50, size=64)
    import time
    t0 = time.time()
    r.pause(0.2)
    assert 0.1 < time.time() - t0 < 1.0
    r.close()


# ---------------------------------------------------------------- viewer helpers
def test_episode_gate_counts_across_batches():
    g = viewer.EpisodeGate(3)
    fired = [g.update(n) for n in (1, 1, 1, 2, 0, 4)]
    assert fired == [False, False, True, False, False, True]
    with pytest.raises(ValueError):
        viewer.EpisodeGate(0)


def test_watch_seeds_selection():
    cfg = load_env_config()
    lo, hi = cfg['seeds']['test']
    assert viewer.watch_seeds(cfg, 'test', 0, 3) == [lo, lo + 1, lo + 2]
    assert viewer.watch_seeds(cfg, 'test', 2, 2) == [lo + 2, lo + 3]
    corner = viewer.watch_seeds(cfg, 'test', 0, 5, 'corner')
    assert all(cfg['classes'][s % 4] == 'corner' for s in corner) and len(corner) == 5
    assert len(viewer.watch_seeds(cfg, 'test', 0, 0)) == hi - lo + 1
    with pytest.raises(ValueError):
        viewer.watch_seeds(cfg, 'test', 0, 1, 'kitchen')


@pytest.fixture(scope='module')
def weights_file(tmp_path_factory):
    """A tiny valid weights file: random actor of the right shape, written through the real exporter."""
    import torch
    from stable_baselines3 import PPO
    from escape_rl.export import export_weights
    env = EscapeEnv2D('train')
    model = PPO('MlpPolicy', env, seed=0, device='cpu', policy_kwargs=dict(net_arch=dict(pi=[16], vf=[16])))
    d = tmp_path_factory.mktemp('w')
    export_weights(model, d / 'weights.json', 'unit_run', 'sha', 'hash')
    return d / 'weights.json'


def test_watch_replays_a_policy_file_in_a_window(monkeypatch, weights_file):
    monkeypatch.setenv('SDL_VIDEODRIVER', 'dummy')
    logs = []
    rows = viewer.watch(weights_file, 'test', 0, 2, fps=0, log=logs.append)
    assert len(rows) == 2 and len(logs) == 2 and logs[0].startswith('episode 1: seed ')


def test_watch_stops_when_the_window_is_closed(monkeypatch, weights_file):
    import pygame
    monkeypatch.setenv('SDL_VIDEODRIVER', 'dummy')
    real_play = viewer.play_episode

    def play_then_close(env, *a, **k):
        pygame.event.post(pygame.event.Event(pygame.QUIT))
        return real_play(env, *a, **k)
    monkeypatch.setattr(viewer, 'play_episode', play_then_close)
    logs = []
    rows = viewer.watch(weights_file, 'test', 0, 0, fps=0, log=logs.append)       # 0 = until the window closes
    assert len(rows) == 1 and logs[-1] == 'window closed, stopping'


def test_watch_rejects_bad_weights_and_empty_selection(monkeypatch, tmp_path, weights_file):
    monkeypatch.setenv('SDL_VIDEODRIVER', 'dummy')
    bad = tmp_path / 'weights.json'
    bad.write_text('{}')
    with pytest.raises(ValueError, match='rejected'):
        viewer.watch(bad, 'test', 0, 1, fps=0)
    with pytest.raises(ValueError, match='no episode seeds'):
        viewer.watch(weights_file, 'test', 10 ** 6, 1, fps=0)


def test_trained_with_overrides(tmp_path):
    assert viewer.trained_with_overrides(tmp_path / 'weights.json') == {}
    (tmp_path / 'record.json').write_text(json.dumps({'robot_overrides': {'footprint_offset_x_m': 0.0}}))
    assert viewer.trained_with_overrides(tmp_path / 'weights.json') == {'footprint_offset_x_m': 0.0}


# ---------------------------------------------------------------- the entry points
def run_script(args, env_extra, runs):
    env = dict(os.environ, RL_RUNS_DIR=str(runs), RL_GIT_SHA='0123456789abcdef', RL_GIT_DIRTY_FILES='0', **env_extra)
    return subprocess.run([sys.executable] + args, env=env, capture_output=True, text=True, timeout=900)


def test_entry_points_fail_fast_without_display(tmp_path):
    clean = {'SDL_VIDEODRIVER': ''}
    env = {k: v for k, v in os.environ.items() if k not in ('DISPLAY', 'WAYLAND_DISPLAY', 'SDL_VIDEODRIVER')}
    for script, extra in (('train.py', ['--render']), ('evaluate.py', ['--watch', 'x'])):
        out = subprocess.run([sys.executable, str(RL / 'scripts' / script)] + extra, env=env, capture_output=True, text=True)
        assert out.returncode != 0 and 'DISPLAY' in out.stderr, out.stderr
        assert 'Traceback' not in out.stderr
    assert not list((tmp_path).iterdir())
    del clean


def test_watch_entry_point_end_to_end(tmp_path, weights_file):
    out = run_script([str(RL / 'scripts' / 'evaluate.py'), '--watch', str(weights_file), '--episodes', '2', '--fps', '0'],
                     {'SDL_VIDEODRIVER': 'dummy'}, tmp_path)
    assert out.returncode == 0, out.stderr[-1500:]
    assert 'of 2 episodes escaped' in out.stdout
    missing = run_script([str(RL / 'scripts' / 'evaluate.py'), '--watch', 'no-such-run'], {'SDL_VIDEODRIVER': 'dummy'}, tmp_path)
    assert missing.returncode != 0 and 'matches 0 runs' in missing.stderr


def test_evaluate_with_window_gives_the_same_rows_as_the_pool(tmp_path, weights_file):
    base = ['--weights', str(weights_file), '--per-class', '2', '--workers', '2']
    plain = run_script([str(RL / 'scripts' / 'evaluate.py')] + base + ['--tag', 'plain'], {}, tmp_path)
    shown = run_script([str(RL / 'scripts' / 'evaluate.py')] + base + ['--tag', 'shown', '--render', '--render-every', '3', '--fps', '0'],
                       {'SDL_VIDEODRIVER': 'dummy'}, tmp_path)
    assert plain.returncode == 0 and shown.returncode == 0, plain.stderr[-800:] + shown.stderr[-800:]
    (a,), (b,) = [list((tmp_path / 'eval').glob('*_%s' % t)) for t in ('plain', 'shown')]
    assert (a / 'episodes.csv').read_text() == (b / 'episodes.csv').read_text()


# ---------------------------------------------------------------- training must not change
def _train(tmp_path, name, extra, env_extra):
    cfg = yaml.safe_load((RL / 'configs' / 'ppo_short.yaml').read_text())
    cfg.update({'total_timesteps': 768, 'n_envs': 2, 'name': name})
    cfg['ppo'].update({'n_steps': 128, 'batch_size': 64})
    cfg['evaluation'].update({'every_steps': 384, 'episodes': 6})
    cfg['golden_rows'] = 30
    cfg['checkpoint_every_steps'] = 384
    d = tmp_path / name
    (d / 'runs').mkdir(parents=True)
    for n in ('env_v1.yaml', 'robot.yaml'):
        (d / n).write_text((RL / 'configs' / n).read_text())
    (d / 'ppo.yaml').write_text(yaml.safe_dump(cfg))
    out = run_script([str(RL / 'scripts' / 'train.py'), '--config', str(d / 'ppo.yaml')] + extra, env_extra, d / 'runs')
    assert out.returncode == 0, out.stdout[-1500:] + out.stderr[-1500:]
    (run,) = [p for p in (d / 'runs').iterdir() if p.is_dir() and p.name != 'eval']
    return run, out


def _rows(path, drop=('wall_s',)):
    with open(path, newline='') as f:
        return [{k: v for k, v in r.items() if k not in drop} for r in csv.DictReader(f)]


def test_training_with_the_window_gives_the_same_numbers(tmp_path):
    plain, _ = _train(tmp_path, 'plain', [], {})
    shown, out = _train(tmp_path, 'shown', ['--render', '--render-every', '2', '--fps', '0'], {'SDL_VIDEODRIVER': 'dummy'})
    assert _rows(plain / 'episodes.csv') == _rows(shown / 'episodes.csv')
    assert _rows(plain / 'eval.csv') == _rows(shown / 'eval.csv')
    a, b = [json.loads((r / 'weights.json').read_text()) for r in (plain, shown)]
    assert a['layers'] == b['layers']                       # same trained weights (the ids in the file differ by run)
    assert '--render' in json.loads((shown / 'record.json').read_text())['command']
