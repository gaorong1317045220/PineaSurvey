"""Bounded XY scan hints. Angles describe viewed headings, not room completeness.

Input poses and validated hit positions must share the same metric VIO frame.
A gap is a request for inspection between supported collinear runs. It could
also be an opening. Never turn this heuristic into a dimension or a wall.
"""
from collections import deque
from math import atan2, cos, floor, hypot, isfinite, pi, sin

STEP = pi / 6


def _finite(*values):
    return all(isinstance(v, (float, int)) and isfinite(v) for v in values)


def _wrap(angle):
    return atan2(sin(angle), cos(angle))


def _axis(run):
    n = len(run)
    x = sum(p[0] for p in run) / n
    y = sum(p[1] for p in run) / n
    a = sum((p[0] - x)**2 - (p[1] - y)**2 for p in run)
    b = sum((p[0] - x) * (p[1] - y) for p in run)
    theta = 0.5 * atan2(2 * b, a)
    return x, y, cos(theta), sin(theta)


def _support(run):
    if len(run) < 4:
        return None
    x, y, u, v = _axis(run)
    along = [(p[0] - x) * u + (p[1] - y) * v for p in run]
    lo, hi = min(along), max(along)
    if hi - lo < 0.35:
        return None
    if max(abs((p[1] - y) * u - (p[0] - x) * v) for p in run) > 0.065:
        return None
    # Orient the tangent so that the observer is on its left.
    side = sum((p[3] - y) * u - (p[2] - x) * v for p in run) / len(run)
    if abs(side) < 0.25:
        return None
    if side < 0:
        u, v, lo, hi = -u, -v, -hi, -lo
    return (x + u * lo, y + v * lo, x + u * hi, y + v * hi, u, v)


def _gaps(segments):
    # Project nearby, like-facing supports onto each seed. Only an internal
    # hole between two measured stretches is eligible. Do not extrapolate.
    for x, y, ex, ey, u, v in segments:
        end = hypot(ex - x, ey - y)
        intervals = []
        for ax, ay, bx, by, du, dv in segments:
            if u * du + v * dv < 0.985:
                continue
            left = (ax - x) * u + (ay - y) * v
            right = (bx - x) * u + (by - y) * v
            if right <= end or left > end + 2.8:
                continue
            if max(abs((ay - y) * u - (ax - x) * v),
                   abs((by - y) * u - (bx - x) * v)) > 0.10:
                continue
            intervals.append((left, right))
        for left, right in sorted(intervals):
            if left - end > 0.32:
                if 0.65 <= left - end <= 2.8:
                    mid = (left + end) / 2
                    yield left - end, x + u * mid, y + v * mid, u, v
                break
            end = max(end, right)


class Coverage:
    """One instance per take. Call add and snapshot from the same thread."""

    def __init__(self):
        self._seen = set()
        self._hits = 0
        self._xy = deque(maxlen=100)
        self._runs = deque(maxlen=32)
        self._active = []
        self._t = self._last_hit = None
        self._x = self._y = self._yaw = 0.0

    def _close(self):
        segment = _support(self._active)
        if segment is not None:
            self._runs.append(segment)
        self._active = []

    def add(self, t_s, x, y, yaw_rad, hit_x=None, hit_y=None):
        if not _finite(t_s, x, y, yaw_rad) or (self._t is not None and t_s <= self._t):
            return
        if self._t is not None and hypot(x-self._x, y-self._y) > 0.6 + 3.0 * (t_s - self._t):
            # Discontinuous world frame. Never infer a wall across a VIO jump.
            self.__init__()
        self._t, self._x, self._y, self._yaw = t_s, float(x), float(y), _wrap(yaw_rad)
        self._seen.add(floor(self._yaw / STEP + 0.5) % 12)
        if not _finite(hit_x, hit_y):
            return
        hx, hy = float(hit_x), float(hit_y)
        if not 0.20 <= hypot(hx - x, hy - y) <= 15:
            return
        self._hits += 1
        if self._last_hit is not None and t_s - self._last_hit > 0.85:
            self._close()
        self._last_hit = t_s
        if self._active:
            px, py = self._active[-1][:2]
            step = hypot(hx - px, hy - py)
            if step < 0.04:
                return
            if step > 0.43 or len(self._active) >= 32:
                self._close()
            elif len(self._active) >= 4:
                cx, cy, u, v = _axis(self._active)
                if abs((hy - cy) * u - (hx - cx) * v) > 0.105:
                    self._close()
        self._xy.append([round(hx, 3), round(hy, 3)])
        self._active.append((hx, hy, float(x), float(y)))

    def _unseen(self):
        if not self._seen or len(self._seen) == 12:
            return None
        bins = sorted(self._seen)
        gaps = []
        for start, stop in zip(bins, bins[1:] + [bins[0] + 12]):
            mid = _wrap((start + stop) * STEP / 2)
            gaps.append((stop - start, -abs(_wrap(mid - self._yaw)), mid))
        return max(gaps)[2]

    def snapshot(self, t_s):
        segments = list(self._runs)
        active = _support(self._active)
        if active is not None:
            segments.append(active)
        fresh = self._t is not None and _finite(t_s) and 0 <= t_s - self._t <= 2
        gap = target = anchor = None
        if fresh:
            for width, mx, my, u, v in _gaps(segments):
                if (self._y - my) * u - (self._x - mx) * v < 0.25:
                    continue
                if gap is None or width > gap:
                    gap = width
                    anchor=[mx,my,u,v,width]
                    target = atan2(my - self._y, mx - self._x)
        return dict(sectors=len(self._seen), hits=self._hits,anchor=anchor,
                    gap_m=None if gap is None else round(gap, 3), target_yaw=target,
                    unseen_yaw=self._unseen() if fresh else None,
                    points=[p[:] for p in self._xy], segments=len(segments))
