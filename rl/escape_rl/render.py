"""Drawing of the 2D escape world (optional GUI, off unless asked).

Toolbox (D-19): turns a `Frame` (a plain snapshot of the world) into pixels. It reads nothing from the environment and
never touches its random generators, so drawing cannot change a result. The GUI library (`pygame`) is imported only
when a `Renderer` is built, so headless runs, CI and the Docker tests never need it. Two modes:

- `rgb_array`: draws on an off-screen surface and returns a `(size, size, 3)` uint8 array. Needs no display.
- `human`: opens a window, caps the frame rate, closes on the window button or Escape. Needs a display.

If the library is missing or there is no display, `RenderUnavailable` carries a message that says how to enable it.
"""
import math
import os
import sys
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import numpy as np

MODES = ('human', 'rgb_array')

MSG_MISSING = ('the GUI needs the "pygame" package, which is not installed. It is pinned in rl/requirements.txt: on the '
               'host run "pip install -r rl/requirements.txt" in the training Python environment; in Docker run '
               '"rl/run.sh" again (the image is rebuilt when rl/requirements.txt or rl/Dockerfile change). '
               'Without --render the GUI is never needed.')
MSG_NO_DISPLAY = ('the window needs a graphical display, and neither DISPLAY nor WAYLAND_DISPLAY is set. Run on a desktop '
                  'session, or in Docker with RL_GUI=1 rl/run.sh ... (see rl/README.md, "Watching the robot"). For a check '
                  'without any window use render_mode="rgb_array", or set SDL_VIDEODRIVER=dummy to run with an invisible window.')
MSG_DISPLAY_FAILED = ('pygame could not open the display (%s). Check DISPLAY, the X11 permissions (xhost / XAUTHORITY) and, '
                      'in Docker, the RL_GUI=1 setup in rl/README.md, "Watching the robot".')

HEADLESS_DRIVERS = ('dummy', 'offscreen')

BG = (246, 246, 242)
WALL = (40, 40, 48)
LEG = (120, 84, 52)
BODY_FILL = (186, 214, 240)
BODY_EDGE = (36, 96, 168)
HEADING = (200, 40, 40)
RAY_FRONT = (240, 150, 30)
RAY_SIDE = (110, 190, 120)
TEXT = (20, 20, 20)
WIN = (20, 130, 60)
LOSE = (190, 40, 40)


class RenderUnavailable(RuntimeError):
    """The GUI cannot be used here; the message says what to do."""


@dataclass
class Frame:
    """Everything one picture needs, in world metres and radians."""
    segs: np.ndarray                       # (S, 4) wall segments x1, y1, x2, y2
    discs: np.ndarray                      # (D, 3) legs x, y, r
    body_xy: Tuple[float, float]           # centre of the footprint disc
    body_radius: float
    yaw: float
    laser_xy: Tuple[float, float]          # `base_link`, the origin of the beams
    beam_angles: np.ndarray                # world angle of every beam (rad)
    ranges: np.ndarray                     # measured ranges, inf for a miss
    front_mask: np.ndarray                 # beams of the success sector
    bounds: Tuple[float, float, float, float]   # xmin, ymin, xmax, ymax shown on screen
    lines: List[str] = field(default_factory=list)   # text of the heads-up display
    outcome: str = 'running'               # running, escaped or timeout


def view_bounds(obstacles_segs: np.ndarray, obstacles_discs: np.ndarray, centre, margin: float = 0.6, min_side: float = 3.0):
    """A square window (xmin, ymin, xmax, ymax) that holds every obstacle and the robot start, plus a margin."""
    xs, ys = [centre[0]], [centre[1]]
    if len(obstacles_segs):
        xs += list(obstacles_segs[:, [0, 2]].ravel())
        ys += list(obstacles_segs[:, [1, 3]].ravel())
    if len(obstacles_discs):
        xs += list(obstacles_discs[:, 0] + obstacles_discs[:, 2]) + list(obstacles_discs[:, 0] - obstacles_discs[:, 2])
        ys += list(obstacles_discs[:, 1] + obstacles_discs[:, 2]) + list(obstacles_discs[:, 1] - obstacles_discs[:, 2])
    cx, cy = (min(xs) + max(xs)) / 2.0, (min(ys) + max(ys)) / 2.0
    side = max(max(xs) - min(xs), max(ys) - min(ys)) + 2.0 * margin
    half = max(side, min_side) / 2.0
    return cx - half, cy - half, cx + half, cy + half


def outcome_of(success: bool, truncated: bool) -> str:
    match (success, truncated):
        case (True, _):
            return 'escaped'
        case (_, True):
            return 'timeout'
        case _:
            return 'running'


def check_display(environ, platform: str) -> None:
    """Raises `RenderUnavailable` when a window cannot open here. Windows and macOS always have a session."""
    if not platform.startswith('linux'):
        return
    if environ.get('SDL_VIDEODRIVER', '') in HEADLESS_DRIVERS:
        return
    if environ.get('DISPLAY') or environ.get('WAYLAND_DISPLAY'):
        return
    raise RenderUnavailable(MSG_NO_DISPLAY)


def load_pygame(window: bool):
    """Imports pygame (and checks the display when a window is wanted). The only place the GUI library is imported."""
    os.environ.setdefault('PYGAME_HIDE_SUPPORT_PROMPT', '1')
    try:
        import pygame
    except ImportError as exc:
        raise RenderUnavailable(MSG_MISSING) from exc
    if window:
        check_display(os.environ, sys.platform)
        try:
            pygame.display.init()
        except pygame.error as exc:
            raise RenderUnavailable(MSG_DISPLAY_FAILED % exc) from exc
    return pygame


def require_window() -> None:
    """For entry points: stops with the explanatory message (exit text, no traceback) if a window cannot be opened here."""
    try:
        load_pygame(window=True)
    except RenderUnavailable as exc:
        raise SystemExit('error: %s' % exc)


class Renderer:
    def __init__(self, mode: str, fps: float = 10.0, size: int = 720, ray_stride: int = 4):
        if mode not in MODES:
            raise ValueError('render mode must be one of %s, got %r' % (MODES, mode))
        self.mode, self.fps, self.size, self.ray_stride = mode, float(fps), int(size), int(ray_stride)
        self.closed = False
        self._pg = load_pygame(window=(mode == 'human'))
        self._pg.font.init()
        self._font = self._pg.font.Font(None, 24)
        self._big = self._pg.font.Font(None, 40)
        self._surface = self._pg.Surface((self.size, self.size))
        self._window = None
        self._clock = None
        if mode == 'human':
            self._window = self._pg.display.set_mode((self.size, self.size))
            self._pg.display.set_caption('escape_rl: 2D escape (Esc closes)')
            self._clock = self._pg.time.Clock()

    # ---- drawing ----
    def _to_px(self, bounds):
        x0, y0, x1, _ = bounds
        scale = self.size / (x1 - x0)
        return lambda x, y: (int(round((x - x0) * scale)), int(round(self.size - (y - y0) * scale))), scale

    def _draw_world(self, frame: Frame, px, scale: float) -> None:
        pg, s = self._pg, self._surface
        s.fill(BG)
        for x1, y1, x2, y2 in frame.segs:
            pg.draw.line(s, WALL, px(x1, y1), px(x2, y2), 4)
        for x, y, r in frame.discs:
            pg.draw.circle(s, LEG, px(x, y), max(2, int(r * scale)))
        lx, ly = frame.laser_xy
        for i in range(0, len(frame.ranges), self.ray_stride):
            r = frame.ranges[i]
            reach = 1.0 if not math.isfinite(r) else min(float(r), 4.0)
            colour = RAY_FRONT if frame.front_mask[i] else RAY_SIDE
            a = frame.beam_angles[i]
            pg.draw.line(s, colour, px(lx, ly), px(lx + reach * math.cos(a), ly + reach * math.sin(a)), 1)

    def _draw_robot(self, frame: Frame, px, scale: float) -> None:
        pg, s = self._pg, self._surface
        c = px(*frame.body_xy)
        pg.draw.circle(s, BODY_FILL, c, max(3, int(frame.body_radius * scale)))
        pg.draw.circle(s, BODY_EDGE, c, max(3, int(frame.body_radius * scale)), 2)
        tip = px(frame.body_xy[0] + frame.body_radius * math.cos(frame.yaw), frame.body_xy[1] + frame.body_radius * math.sin(frame.yaw))
        pg.draw.line(s, HEADING, c, tip, 4)
        pg.draw.circle(s, HEADING, px(*frame.laser_xy), 4)

    def _draw_text(self, frame: Frame) -> None:
        for i, line in enumerate(frame.lines):
            self._surface.blit(self._font.render(line, True, TEXT), (10, 8 + 22 * i))
        banner = {'escaped': ('ESCAPED', WIN), 'timeout': ('TIMEOUT', LOSE)}.get(frame.outcome)
        if banner:
            self._surface.blit(self._big.render(banner[0], True, banner[1]), (10, self.size - 44))

    def draw(self, frame: Frame) -> Optional[np.ndarray]:
        """Draws one frame. `rgb_array` returns the picture; `human` shows it (capped at `fps`) and returns None."""
        px, scale = self._to_px(frame.bounds)
        self._draw_world(frame, px, scale)
        self._draw_robot(frame, px, scale)
        self._draw_text(frame)
        if self.mode == 'rgb_array':
            return np.transpose(self._pg.surfarray.array3d(self._surface), (1, 0, 2)).copy()
        if not self.closed:
            self._window.blit(self._surface, (0, 0))
            self._pg.display.flip()
            self._pump()
            self._tick()
        return None

    # ---- window ----
    def _pump(self) -> None:
        for event in self._pg.event.get():
            if event.type == self._pg.QUIT:
                self.closed = True
            elif event.type == self._pg.KEYDOWN and event.key == self._pg.K_ESCAPE:
                self.closed = True

    def _tick(self) -> None:
        if self.fps > 0.0:
            self._clock.tick(self.fps)

    def pause(self, seconds: float) -> None:
        """Keeps the last picture on screen for `seconds`, still answering the window button."""
        if self.mode != 'human' or self.closed:
            return
        for _ in range(int(seconds * max(self.fps, 1.0))):
            self._pump()
            self._tick()
            if self.closed:
                break

    def close(self) -> None:
        if self._pg is None:
            return
        if self.mode == 'human':
            self._pg.display.quit()
        self._pg.font.quit()
        self._pg = None
        self.closed = True
