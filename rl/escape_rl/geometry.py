"""2D geometry of the training world: obstacles made of segments and discs, ray casting, disc overlap tests.

Toolbox (D-19): pure numpy, no state besides the obstacle arrays, no policy. A wall is a segment, a box is four
segments, a furniture leg is a disc. A pose here is a point; frames are handled by the callers (`env2d`).
"""
import math
from dataclasses import dataclass, field
from typing import List, Tuple

import numpy as np

EPS = 1e-12


def rot(theta: float) -> np.ndarray:
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, -s], [s, c]])


def box_segments(cx: float, cy: float, half_x: float, half_y: float, yaw: float = 0.0) -> List[Tuple[float, float, float, float]]:
    """Four wall segments (x1, y1, x2, y2) of a rotated box."""
    r = rot(yaw)
    corners = [r @ np.array(p) + np.array([cx, cy]) for p in
               ((-half_x, -half_y), (half_x, -half_y), (half_x, half_y), (-half_x, half_y))]
    return [(*corners[i], *corners[(i + 1) % 4]) for i in range(4)]


@dataclass
class Obstacles:
    """Segments `(S, 4)` and discs `(D, 3)` (x, y, radius). Immutable by convention after construction."""
    segs: np.ndarray = field(default_factory=lambda: np.zeros((0, 4)))
    discs: np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))

    @classmethod
    def from_lists(cls, segs, discs) -> 'Obstacles':
        return cls(np.asarray(segs, dtype=np.float64).reshape(-1, 4), np.asarray(discs, dtype=np.float64).reshape(-1, 3))

    def transformed(self, theta: float, tx: float, ty: float) -> 'Obstacles':
        """Rotate by `theta` about the origin, then translate."""
        r, t = rot(theta), np.array([tx, ty])
        segs = self.segs.copy()
        if len(segs):
            segs[:, 0:2] = segs[:, 0:2] @ r.T + t
            segs[:, 2:4] = segs[:, 2:4] @ r.T + t
        discs = self.discs.copy()
        if len(discs):
            discs[:, 0:2] = discs[:, 0:2] @ r.T + t
        return Obstacles(segs, discs)

    def merged(self, other: 'Obstacles') -> 'Obstacles':
        return Obstacles(np.vstack([self.segs, other.segs]), np.vstack([self.discs, other.discs]))

    def __len__(self) -> int:
        return len(self.segs) + len(self.discs)

    # ---- distances ----
    def clearance(self, cx: float, cy: float, radius: float) -> float:
        """Smallest gap between the disc (centre, radius) and any obstacle; negative when they overlap; inf if empty."""
        best = math.inf
        if len(self.segs):
            best = min(best, float(point_segment_distance(cx, cy, self.segs).min()) - radius)
        if len(self.discs):
            d = np.hypot(self.discs[:, 0] - cx, self.discs[:, 1] - cy) - self.discs[:, 2]
            best = min(best, float(d.min()) - radius)
        return best

    def swept_clearance(self, c0, c1, radius: float) -> float:
        """Smallest gap between a disc moving in a straight line from `c0` to `c1` and any obstacle."""
        best = math.inf
        if len(self.segs):
            best = min(best, float(segment_segment_distance(c0, c1, self.segs).min()) - radius)
        if len(self.discs):
            d = point_segment_distance_to_segment(self.discs[:, 0], self.discs[:, 1], c0, c1) - self.discs[:, 2]
            best = min(best, float(d.min()) - radius)
        return best

    # ---- ray casting ----
    def raycast(self, ox: float, oy: float, angles: np.ndarray, max_range: float) -> np.ndarray:
        """Distance along each ray (world angle in radians) to the nearest obstacle; inf for a miss or beyond `max_range`."""
        d = np.stack([np.cos(angles), np.sin(angles)], axis=1)            # (N, 2)
        best = np.full(len(angles), np.inf)
        if len(self.segs):
            p, q = self.segs[:, 0:2], self.segs[:, 2:4]
            e = q - p                                                       # (S, 2)
            w = p - np.array([ox, oy])                                      # (S, 2)
            denom = d[:, 0:1] * e[None, :, 1] - d[:, 1:2] * e[None, :, 0]   # (N, S)
            wxe = w[:, 0] * e[:, 1] - w[:, 1] * e[:, 0]                     # (S,)
            wxd = w[None, :, 0] * d[:, 1:2] - w[None, :, 1] * d[:, 0:1]     # (N, S)
            with np.errstate(divide='ignore', invalid='ignore'):
                t = wxe[None, :] / denom
                u = wxd / denom
            ok = (np.abs(denom) > EPS) & (t > 0.0) & (u >= 0.0) & (u <= 1.0)
            best = np.minimum(best, np.where(ok, t, np.inf).min(axis=1))
        if len(self.discs):
            oc = np.array([ox, oy]) - self.discs[:, 0:2]                    # (D, 2)
            b = d @ oc.T                                                    # (N, D)
            c0 = (oc ** 2).sum(axis=1) - self.discs[:, 2] ** 2              # (D,)
            disc = b * b - c0[None, :]
            sq = np.sqrt(np.maximum(disc, 0.0))
            t1, t2 = -b - sq, -b + sq
            t = np.where(t1 > 0.0, t1, t2)
            ok = (disc >= 0.0) & (t > 0.0)
            best = np.minimum(best, np.where(ok, t, np.inf).min(axis=1))
        best[best > max_range] = np.inf
        return best


def point_segment_distance(px: float, py: float, segs: np.ndarray) -> np.ndarray:
    """Distance from one point to each segment of `segs` (S, 4)."""
    a, b = segs[:, 0:2], segs[:, 2:4]
    ab = b - a
    ap = np.array([px, py]) - a
    denom = np.maximum((ab * ab).sum(axis=1), EPS)
    s = np.clip((ap * ab).sum(axis=1) / denom, 0.0, 1.0)
    closest = a + s[:, None] * ab
    return np.hypot(px - closest[:, 0], py - closest[:, 1])


def point_segment_distance_to_segment(px: np.ndarray, py: np.ndarray, a, b) -> np.ndarray:
    """Distance from each point (arrays) to the single segment a-b."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    ab = b - a
    denom = max(float(ab @ ab), EPS)
    s = np.clip(((px - a[0]) * ab[0] + (py - a[1]) * ab[1]) / denom, 0.0, 1.0)
    return np.hypot(px - (a[0] + s * ab[0]), py - (a[1] + s * ab[1]))


def segment_segment_distance(a, b, segs: np.ndarray) -> np.ndarray:
    """Distance between the segment a-b and each segment of `segs`."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    p, q = segs[:, 0:2], segs[:, 2:4]
    d = np.minimum.reduce([
        point_segment_distance_to_segment(p[:, 0], p[:, 1], a, b),
        point_segment_distance_to_segment(q[:, 0], q[:, 1], a, b),
        point_segment_distance(a[0], a[1], segs),
        point_segment_distance(b[0], b[1], segs)])
    r = b - a
    s = q - p
    rxs = r[0] * s[:, 1] - r[1] * s[:, 0]
    qp = p - a
    with np.errstate(divide='ignore', invalid='ignore'):
        t = (qp[:, 0] * s[:, 1] - qp[:, 1] * s[:, 0]) / rxs
        u = (qp[:, 0] * r[1] - qp[:, 1] * r[0]) / rxs
    cross = (np.abs(rxs) > EPS) & (t >= 0) & (t <= 1) & (u >= 0) & (u <= 1)
    return np.where(cross, 0.0, d)
