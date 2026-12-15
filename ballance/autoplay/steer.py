"""Points for `nmo behavior run --steer`: "X,Z[,Y[,F[,NAME,WX,WZ,R]]]"
joined by ";".

A point with a height Y is passed only once the ball is that high there; one
with frames F only after it has pushed toward it that long; one with an
object NAME only once that object is within R of WX,WZ (a swing's seat come
round); at any of them, the autopilot stops the ball.  One whose F is "rush"
is run at flat out, never braking (a jump's run-up). "precision" follows
narrow beams slowly with a smaller tracking tolerance; "push:N" is headed
for N frames, reached or not, and passed then. A found path becomes the fewest points
that stay
within TOLERANCE of it (Ramer-Douglas-Peucker, on X and Z).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from .terrain import Point3

TOLERANCE = 0.4


@dataclass
class SteerPoint:
    x: float
    z: float
    y: float | None = None  # the height to wait for
    hold: int = 0  # the frames to keep pushing there; -1: rush to it
    wait: tuple[str, float, float, float] | None = None  # an object, where, within
    precision: bool = False
    push: int = 0  # frames to head for it, reached or not

    def __str__(self) -> str:
        text = f'{self.x:g},{self.z:g}'
        if self.y is not None or self.hold or self.wait or self.precision or self.push:
            text += ',' + (f'{self.y:g}' if self.y is not None else '')
        if self.hold or self.wait or self.precision or self.push:
            text += ',' + (
                'precision'
                if self.precision
                else f'push:{self.push}'
                if self.push
                else 'rush'
                if self.hold < 0
                else f'{self.hold}'
                if self.hold
                else ''
            )
        if self.wait:
            name, x, z, reach = self.wait
            text += f',{name},{x:g},{z:g},{reach:g}'
        return text


def parse(text: str) -> list[SteerPoint]:
    """Points as --steer takes them, without the "@FRAME"."""
    points = []
    for part in text.split(';'):
        fields = part.split(',')
        y = float(fields[2]) if len(fields) > 2 and fields[2] else None
        wait = (
            (fields[4], float(fields[5]), float(fields[6]), float(fields[7]))
            if len(fields) > 7
            else None
        )
        precision = len(fields) > 3 and fields[3] == 'precision'
        push = (
            int(fields[3][5:]) if len(fields) > 3 and fields[3].startswith('push:') else 0
        )
        hold = (
            0
            if precision or push
            else -1
            if len(fields) > 3 and fields[3] == 'rush'
            else int(fields[3])
            if len(fields) > 3 and fields[3]
            else 0
        )
        points.append(
            SteerPoint(float(fields[0]), float(fields[1]), y, hold, wait, precision, push)
        )
    return points


def path_length(points: list[SteerPoint]) -> float:
    """How far it is along points, on X and Z."""
    return sum(math.hypot(q.x - p.x, q.z - p.z) for p, q in zip(points, points[1:]))


def format_points(points: list[SteerPoint]) -> str:
    return ';'.join(str(p) for p in points)


def simplify(path: list[Point3], tolerance: float = TOLERANCE) -> list[SteerPoint]:
    """The path's points that keep it within tolerance, and where its height
    turns (more than 1.5 off the straight between)."""
    return [SteerPoint(p[0], p[2]) for p in _simplified(path, tolerance)]


def _simplified(path: list[Point3], tolerance: float = TOLERANCE) -> list[Point3]:
    n = len(path)
    if n < 3:
        return path
    out: list[Point3] = [path[0]]
    stack: list[tuple[int, int]] = [(0, n - 1)]
    hypot = math.hypot
    tol2 = tolerance * 2.0
    while stack:
        lo, hi = stack.pop()
        if hi - lo <= 1:
            out.append(path[hi])
            continue
        a, b = path[lo], path[hi]
        ax, ay, az = a
        bx, by, bz = b
        dx, dy, dz = bx - ax, by - ay, bz - az
        length = hypot(dx, dz) or 1e-9
        inv_len = 1.0 / length
        inv_span = 1.0 / (hi - lo)
        worst = 0.0
        at = lo
        for k in range(lo + 1, hi):
            px, py, pz = path[k]
            off = abs(dx * (az - pz) - (ax - px) * dz) * inv_len
            if abs(py - (ay + dy * ((k - lo) * inv_span))) > 1.5 and tol2 > off:
                off = tol2
            if off > worst:
                worst, at = off, k
        if worst <= tolerance:
            out.append(b)
        else:
            stack.append((at, hi))
            stack.append((lo, at))
    return out


def fix(
    points: list[SteerPoint],
    box: tuple[float, float, float, float],
    replacement: list[SteerPoint],
    run: int = 0,
) -> list[SteerPoint]:
    """The points with a run of those in box (x0, x1, z0, z1) replaced: the
    first run, or the one run picks (-1 the last)."""
    x0, x1, z0, z1 = box
    inside = [k for k, p in enumerate(points) if x0 <= p.x <= x1 and z0 <= p.z <= z1]
    if not inside:
        raise ValueError(f'no points in {box}')
    runs = [[inside[0]]]
    for k in inside[1:]:
        if k == runs[-1][-1] + 1:
            runs[-1].append(k)
        else:
            runs.append([k])
    chosen = runs[run]
    return points[: chosen[0]] + replacement + points[chosen[-1] + 1 :]
