"""PolicyStats: what the telemetry of `escape_server` reports about the learned policy (spec 008-R18). No ROS
imports (D-18).

Toolbox class (D-19): the caller notes each finished goal and asks for the values; it publishes nothing and owns no
lock. `last_strategy` and `last_phase` are `none` until a goal ran.
"""
from vacuum_coverage.core.escape_session import EscapeSession
from vacuum_coverage.core.policy_loader import PolicyHolder

SHA_CHARS = 12


class PolicyStats:
    def __init__(self):
        self.goals = 0                  # goals in which the policy produced the result strategy `rl`
        self.fallbacks = 0              # goals in which the policy phase was handed over to the fallback sweep
        self.last_strategy = 'none'
        self.last_phase = 'none'
        self.steps_last_goal = 0

    def note(self, session: EscapeSession) -> None:
        self.goals += session.strategy == 'rl'
        self.fallbacks += session.fell_back
        self.last_strategy = session.strategy
        self.last_phase = session.last_phase
        self.steps_last_goal = session.policy_steps

    def values(self, holder: PolicyHolder) -> dict:
        return {'policy_loaded': str(holder.loaded).lower(), 'policy_sha256': holder.sha[:SHA_CHARS],
                'policy_run_id': holder.run_id, 'policy_loads': holder.loads, 'policy_rejects': holder.rejects,
                'policy_reason': holder.last_reason, 'policy_goals': self.goals,
                'policy_fallbacks': self.fallbacks, 'last_strategy': self.last_strategy,
                'last_phase': self.last_phase, 'policy_steps_last_goal': self.steps_last_goal}
