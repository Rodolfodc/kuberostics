"""Agents that drive `EscapeEnv2D` for evaluation: `EscapeScript` (008-R10) and a policy, with or without the scripted fallback.

Toolbox (D-19): each function resets the env on one episode seed, runs it to its end and returns the env's episode
summary plus the name of the agent and, for the script, its own result. The caller chooses seeds and aggregates.

Configurations (008-R20 and the plan):
- `script_primary`: `EscapeScript` for the first 5 s (50 steps); what is left after that is not counted.
- `script_full`: `EscapeScript` primary then fallback, up to 16.5 s (165 steps).
- `policy`: the policy for 5 s (50 steps).
- `policy_fallback`: the policy for 5 s, then the scripted fallback sweep for up to 11.5 s, as the node runs it.
The success rule is the env's (front clearance at least 0.40 m, 008-R07) for every agent; the script's own verdict
is kept in `script_success` for reference.
"""
from typing import Callable, Dict, Optional

from escape_rl.env2d import EscapeEnv2D
from vacuum_coverage.core.escape_policy import PolicyError
from vacuum_coverage.core.escape_script import Command, EscapeConfig, EscapeScript, Result

ACT = Callable[[list], int]


def _steps(seconds: float, env: EscapeEnv2D) -> int:
    return int(round(seconds / env.robot.dt))


def _script_config(env: EscapeEnv2D) -> EscapeConfig:
    r = env.robot
    return EscapeConfig(front_clearance_m=r.front_clearance_m, reverse_speed_m_s=r.action_v_m_s,
                        turn_speed_rad_s=r.action_w_rad_s, primary_budget_s=r.primary_budget_s,
                        fallback_budget_s=r.fallback_budget_s)


def _drive_script(env: EscapeEnv2D, script: EscapeScript) -> Optional[Result]:
    """Runs the script until the env ends the episode or the script finishes. Returns the script's own result, if any."""
    while True:
        res = script.step(env.steps * env.robot.dt, env.odom_pose, env.front_clearance(env.ranges), None)
        if isinstance(res, Result):
            return res
        assert isinstance(res, Command)
        _, _, terminated, truncated, _ = env.step_command(res.linear, res.angular)
        if terminated or truncated:
            return None


def _start_script(env: EscapeEnv2D, script: EscapeScript, event_ranges) -> None:
    script.start(event_ranges, env.odom_pose, env.robot.angle_min_rad, env.robot.angle_increment_rad)


def _finish(env: EscapeEnv2D, agent: str, res: Optional[Result], extra: Optional[dict] = None) -> Dict:
    d = env.episode_summary()
    d['agent'] = agent
    d['script_success'] = None if res is None else bool(res.success)
    d['script_phase'] = '' if res is None else res.phase
    d.update(extra or {})
    return d


def run_script(env: EscapeEnv2D, episode_seed: int, full: bool, cls: Optional[str] = None) -> Dict:
    """`EscapeScript` as the agent. `full=False`: primary phase only (5 s). `full=True`: primary + fallback (16.5 s)."""
    cfg = _script_config(env)
    seconds = cfg.primary_budget_s + (cfg.fallback_budget_s if full else 0.0)
    opts = {'episode_seed': episode_seed, 'horizon_steps': _steps(seconds, env)}
    if cls:
        opts['cls'] = cls
    env.reset(options=opts)
    script = EscapeScript(cfg)
    _start_script(env, script, list(env.ranges))
    res = _drive_script(env, script)
    return _finish(env, 'script_full' if full else 'script_primary', res)


def run_policy(env: EscapeEnv2D, episode_seed: int, act: ACT, fallback: bool, cls: Optional[str] = None) -> Dict:
    """The policy for `primary_budget_s`; when `fallback` is true, then the scripted fallback sweep (what the node runs).
    A `PolicyError` (bad logits) abandons the policy phase at once, as 008-R17 requires."""
    cfg = _script_config(env)
    n_policy = _steps(cfg.primary_budget_s, env)
    seconds = cfg.primary_budget_s + (cfg.fallback_budget_s if fallback else 0.0)
    opts = {'episode_seed': episode_seed, 'horizon_steps': _steps(seconds, env)}
    if cls:
        opts['cls'] = cls
    obs, _ = env.reset(options=opts)
    event_ranges = list(env.ranges)
    done, errored = False, False
    for _ in range(n_policy):
        try:
            a = act(obs)
        except PolicyError:
            errored = True
            break
        obs, _, terminated, truncated, _ = env.step(a)
        if terminated or truncated:
            done = True
            break
    res = None
    if fallback and not done:
        script = EscapeScript(cfg)
        _start_script(env, script, event_ranges)
        # TODO(ros-dev, T801): EscapeScript has no public start_fallback yet; the private entry is the stop-gap.
        script._start_fallback(env.steps * env.robot.dt, env.odom_pose)
        res = _drive_script(env, script)
    return _finish(env, 'policy_fallback' if fallback else 'policy', res, {'policy_error': errored})
