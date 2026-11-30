"""Beacon bridge core (spec 012, D-41): the float signals of the scene dock script as strength and angle.

Pure Python, no ROS. The beacon child script of the course dock model (`/chargingBase/beacon`, added to a working
copy of the scene) answers only while the Int32 signal `Beacon`
holds the robot handle, and sets `<handle>StrengthSignal` and `<handle>RelativeAngle` while the beam hits the robot;
outside the beam the signals are absent. This class sets `Beacon`, reads both signals, clears them, and returns the
continuous reading `(strength, angle)` with `(0.0, 0.0)` meaning no beam. The sign of the angle is the scene
script's: positive = the dock is on the left of the sensor. Toolbox only (D-19): publishing is the node's job.
"""
import math
from typing import Callable, Optional, Tuple

from vacuum_sim_bridge.dock_profile import DockProfile, wrap_angle

BEACON_SIGNAL = 'Beacon'


class BeaconBridge:
    def __init__(self, client, dock: DockProfile, robot_path: str, logger: Optional[Callable[[str], None]] = None):
        self._client = client
        self._dock = dock
        self._robot_path = robot_path
        self._log = logger if logger is not None else (lambda msg: None)
        self._handle: Optional[int] = None
        self._beam = False

    def poll(self) -> Tuple[float, float]:
        """One reading. A simulator error propagates (and the handle is looked up again next time)."""
        try:
            return self._read()
        except Exception:
            self._handle = None
            raise

    def _read(self) -> Tuple[float, float]:
        if self._handle is None:
            self._handle = self._client.get_object(self._robot_path)
        self._client.set_int_signal(BEACON_SIGNAL, self._handle)
        names = (f'{self._handle}{self._dock.strength_signal}', f'{self._handle}{self._dock.angle_signal}')
        strength, angle = self._client.read_float_signal(names[0]), self._client.read_float_signal(names[1])
        for name, value in zip(names, (strength, angle)):
            if value is not None:
                self._client.clear_signal(name)
        strength = self._limit_strength(strength)
        angle = self._limit_angle(angle) if strength > 0.0 else 0.0
        self._note_beam(strength > 0.0, strength, angle)
        return strength, angle

    def _limit_strength(self, value: Optional[float]) -> float:
        if value is None:
            return 0.0
        if not math.isfinite(value) or value < 0.0:
            self._log(f'strength {value!r} is not a valid reading: no beam')
            return 0.0
        if value > 1.0:
            self._log(f'strength {value!r} above 1.0 limited to 1.0')
            return 1.0
        return value

    def _limit_angle(self, value: Optional[float]) -> float:
        if value is None:
            return 0.0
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
