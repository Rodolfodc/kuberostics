"""Beacon bridge core (spec 012, D-41): the float signals of the scene dock script as strength and angle.

Pure Python, no ROS. The beacon child script of the course dock model (`/chargingBase/beacon`, added to a working
copy of the scene) answers while the Int32 signal `Beacon` holds the robot handle, and sets
`<handle>StrengthSignal` and `<handle>RelativeAngle` in the same simulation step while the beam hits the robot;
outside the beam it sets nothing. Each Remote API call here can wait one simulation step, so the script may run
between any two of them. Only the strength is cleared: a strength that is present was therefore written together
with an angle of the same step or a newer one, and the pair cannot be torn by our own clears. The reading is
`(strength, angle)` with `(0.0, 0.0)` for no beam. The sign of the angle is the scene script's: positive = the
dock is on the left of the sensor. `Beacon` is set only while there is no reading, to save calls (3 per reading in
the beam, 2 outside).

The script writes once per simulation step and the bridge may poll more than once per step (a slow simulator), so one
missing strength does not mean no beam: it finds the signal we cleared ourselves. The last valid pair is therefore
repeated, strength and angle together, until `hold_s` after the reading it came from; only then is the beam lost. A
strength that is present but not valid is a real "no beam" and drops the held pair, as does a simulator error.
Toolbox only (D-19): publishing is the node's job, and the caller chooses `hold_s` and the clock.
"""
import math
import time
from typing import Callable, Optional, Tuple

from vacuum_sim_bridge.dock_profile import DockProfile, wrap_angle

BEACON_SIGNAL = 'Beacon'
# Wall seconds at sim_slowdown 1: a few polls and simulation steps, below the 0.6 s signal timeout of the estimator
# (012-R30). The simulation step grows with the slowdown, and so do both.
BEAM_HOLD_S = 0.5


def beam_hold_for(sim_slowdown: float) -> float:
    """`beam_hold_s` for a simulator `sim_slowdown` times slower than real time (>= 1.0, finite)."""
    if not (math.isfinite(sim_slowdown) and sim_slowdown >= 1.0):
        raise ValueError(f'sim_slowdown must be a finite number >= 1.0, got {sim_slowdown!r}')
    return BEAM_HOLD_S * sim_slowdown


class BeaconBridge:
    def __init__(self, client, dock: DockProfile, robot_path: str, logger: Optional[Callable[[str], None]] = None,
                 hold_s: float = 0.0, clock: Callable[[], float] = time.monotonic):
        if not (math.isfinite(hold_s) and hold_s >= 0.0):
            raise ValueError(f'hold_s must be finite and not negative, got {hold_s!r}')
        self._hold_s = float(hold_s)
        self._clock = clock
        self._last: Optional[Tuple[Tuple[float, float], float]] = None    # (valid pair, when it was read)
        self._client = client
        self._dock = dock
        self._robot_path = robot_path
        self._log = logger if logger is not None else (lambda msg: None)
        self._handle: Optional[int] = None
        self._beam = False
        self.torn = 0                              # readings skipped because the angle was missing
        self.held = 0                              # missing readings answered with the last valid pair

    def poll(self) -> Optional[Tuple[float, float]]:
        """One reading, or None for a torn one (strength without angle: publish nothing). A simulator error
        propagates (and the handle is looked up again next time)."""
        try:
            return self._read()
        except Exception:
            self._handle = None
            self._last = None                      # a restarted simulator: the held pair means nothing
            raise

    def _read(self) -> Optional[Tuple[float, float]]:
        if self._handle is None:
            self._handle = self._client.get_object(self._robot_path)
        strength_name = f'{self._handle}{self._dock.strength_signal}'
        raw = self._client.read_float_signal(strength_name)
        if raw is None:
            self._client.set_int_signal(BEACON_SIGNAL, self._handle)
            return self._missing()
        raw_angle = self._client.read_float_signal(f'{self._handle}{self._dock.angle_signal}')
        self._client.clear_signal(strength_name)
        if raw_angle is None:
            self.torn += 1
            self._log(f'torn reading {self.torn}: strength {raw!r} without an angle, skipped')
            return None
        strength = self._limit_strength(raw)
        angle = self._limit_angle(raw_angle) if strength > 0.0 else 0.0
        self._note_beam(strength > 0.0, strength, angle)
        self._last = ((strength, angle), self._clock()) if strength > 0.0 else None
        return strength, angle

    def _missing(self) -> Tuple[float, float]:
        """No strength signal: the last valid pair while it is young enough, else no beam."""
        if self._last is not None and self._clock() - self._last[1] < self._hold_s:
            self.held += 1
            return self._last[0]
        self._last = None
        self._note_beam(False, 0.0, 0.0)
        return 0.0, 0.0

    def _limit_strength(self, value: float) -> float:
        if not math.isfinite(value) or value < 0.0:
            self._log(f'strength {value!r} is not a valid reading: no beam')
            return 0.0
        if value > 1.0:
            self._log(f'strength {value!r} above 1.0 limited to 1.0')
            return 1.0
        return value

    def _limit_angle(self, value: float) -> float:
        if not math.isfinite(value):
            self._log(f'angle {value!r} is not finite: taken as 0.0')
            return 0.0
        if abs(value) > math.pi:
            self._log(f'angle {value!r} outside [-pi, pi]: wrapped')
            return wrap_angle(value)
        return value

    def _note_beam(self, beam: bool, strength: float, angle: float) -> None:
        if beam and not self._beam:
            self._log(f'beam found: strength {strength:.3f}, angle {angle:.3f}')
        elif self._beam and not beam:
            self._log('beam lost: strength and angle are 0.0')
        self._beam = beam
