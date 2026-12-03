"""Resume after a battery-initiated dock (spec 005-R40). Pure Python, no ROS imports (D-18).

The battery rule asks for docking with `stop`, which latches `stop_requested` in the IA368II `behaviour_server`: after the
charge the mode ends in CHARGED and the mission would never go on. This rule remembers that the dock was the supervisor's
own battery request and, when the mode reaches CHARGED, asks for one `start` (an effect for the node). The submode rows then
do the rest: `cleaning_row_effects` undocks and resumes exploring when the map is not explored, else covering.

States (a log line on every transition)::

    IDLE -> WAITING   `arm()`: the battery rule requested docking
    WAITING -> IDLE   mode CHARGED: `request_resume` (once), or the mission is not this rule's any more
                      (mode IDLE; mode CLEANING after the docking modes was seen: someone else started it)
"""
from typing import Callable, List

IDLE, WAITING = 'IDLE', 'WAITING'
DOCKING_MODES = ('AUTODOCKING', 'CHARGING', 'CHARGED')


def _noop(*_args) -> None:
    return None


class ResumeAfterBatteryDock:
    def __init__(self, enabled: bool = True, logger: Callable[[str], None] = _noop):
        self.enabled = bool(enabled)
        self.state = IDLE
        self._seen_docking = False
        self._log = logger

    def arm(self, why: str = '') -> None:
        if self.enabled and self.state == IDLE:
            self._go(WAITING, f'battery dock requested{": " + why if why else ""}')
            self._seen_docking = False

    def disarm(self, why: str) -> None:
        if self.state == WAITING:
            self._go(IDLE, why)

    def on_mode(self, mode: str, locked: bool) -> List[str]:
        """Returns `['request_resume']` when the resume must be requested now, else an empty list."""
        if self.state != WAITING:
            return []
        if mode in DOCKING_MODES:
            self._seen_docking = True
        match mode:
            case 'CHARGED':
                self._go(IDLE, 'mode CHARGED' + (', stop lock is on: no resume' if locked else ': resuming'))
                return [] if locked else ['request_resume']
            case 'IDLE':
                self.disarm('mode IDLE (the user stopped the mission)')
            case 'CLEANING' if self._seen_docking:
                self.disarm('mode CLEANING after the docking modes (started by someone else)')
        return []

    def _go(self, new: str, why: str) -> None:
        self._log(f'resume rule {self.state} -> {new} ({why})')
        self.state = new
