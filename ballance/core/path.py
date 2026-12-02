"""Sample authored 3D paths in local (forward, right, up) coordinates.

The path owns sampling and tangents; rail and floor builders consume the
same samples. Segment families (`line`, `bezier`, `arc`, and registered
analytic formulas from `core.formula`) are dispatched through `SEGMENTS`.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Callable

from . import formula as _formula
from .geometry import number, vector
from .registry import Registry
from .types import Vec3, v_lerp

Vec = Vec3
RawSample = tuple[Vec, tuple[float, float], float | None]


def mix(a: Vec, b: Vec, t: float) -> Vec:
    return v_lerp(a, b, t)


def heading(v: Vec) -> tuple[float, float]:
    length = math.hypot(v[0], v[1])
    if length < 1e-8:
        raise ValueError('a path cannot have a vertical or zero horizontal tangent')
    return v[0] / length, v[1] / length


@dataclass(frozen=True)
class Sample:
    point: Vec
    direction: tuple[float, float]
    distance: float
    slope: float | None = None


@dataclass(frozen=True)
class _SegmentOutput:
    initial: tuple[float, float]
    initial_slope: float | None
    end: Vec
    final: tuple[float, float]
    samples: list[RawSample]


SegmentSampler = Callable[
    [str, Any, Vec, tuple[float, float], float, float, int],
    _SegmentOutput,
]

SEGMENTS: Registry[SegmentSampler] = Registry('path_segment')


def _sample_line(
    _kind: str,
    value: Any,
    current: Vec,
    _direction: tuple[float, float],
    step: float,
    _tolerance: float,
    max_samples: int,
) -> _SegmentOutput:
    end = vector(value)
    delta = (end[0] - current[0], end[1] - current[1], end[2] - current[2])
    initial = final = heading(delta)
    slope = delta[2] / math.hypot(delta[0], delta[1])
    count = math.ceil(math.dist(current, end) / step)
    if count > max_samples:
        raise ValueError('path exceeds 20000 samples')
    pts: list[RawSample] = [(mix(current, end, k / count), initial, slope) for k in range(1, count + 1)]
    return _SegmentOutput(initial, slope, end, final, pts)


def _sample_bezier(
    _kind: str,
    value: Any,
    current: Vec,
    _direction: tuple[float, float],
    step: float,
    tolerance: float,
    max_samples: int,
) -> _SegmentOutput:
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError('bezier needs two control points and an endpoint')
    b, c, end = [vector(v) for v in value]
    initial = heading((b[0] - current[0], b[1] - current[1], b[2] - current[2]))
    slope = (b[2] - current[2]) / math.hypot(b[0] - current[0], b[1] - current[1])
    final = heading((end[0] - c[0], end[1] - c[1], end[2] - c[2]))
    pts: list[RawSample] = []

    def cubic(points: tuple[Vec, Vec, Vec, Vec], depth: int = 0) -> None:
        a, p1, p2, d = points
        chord = math.dist(a, d)
        polygon = math.dist(a, p1) + math.dist(p1, p2) + math.dist(p2, d)

        def off_chord(p: Vec) -> float:
            t = (
                sum((p[i] - a[i]) * (d[i] - a[i]) for i in range(3)) / chord**2
                if chord > 1e-12
                else 0.0
            )
            return math.dist(p, mix(a, d, min(1.0, max(0.0, t))))

        if polygon <= step and max(off_chord(p1), off_chord(p2)) <= tolerance:
            if len(pts) >= max_samples:
                raise ValueError('path exceeds 20000 samples; use a coarser step')
            delta = (d[0] - p2[0], d[1] - p2[1], d[2] - p2[2])
            pts.append((d, heading(delta), delta[2] / math.hypot(delta[0], delta[1])))
            return
        if depth >= 20:
            raise ValueError('Bezier cannot be sampled: degenerate controls or excessive scale')
        ab, bc, cd = mix(a, p1, 0.5), mix(p1, p2, 0.5), mix(p2, d, 0.5)
        abc, bcd = mix(ab, bc, 0.5), mix(bc, cd, 0.5)
        mid = mix(abc, bcd, 0.5)
        cubic((a, ab, abc, mid), depth + 1)
        cubic((mid, bcd, cd, d), depth + 1)

    cubic((current, b, c, end))
    return _SegmentOutput(initial, slope, end, final, pts)


def _sample_arc(
    _kind: str,
    value: Any,
    current: Vec,
    direction: tuple[float, float],
    step: float,
    tolerance: float,
    max_samples: int,
) -> _SegmentOutput:
    if not isinstance(value, dict) or set(value) - {'radius', 'angle', 'rise'}:
        raise ValueError('arc needs radius, angle and optional rise')
    radius = number(value.get('radius'), 'arc radius')
    angle = math.radians(number(value.get('angle'), 'arc angle'))
    rise = number(value.get('rise', 0), 'arc rise')
    if radius <= 0 or not 0 < abs(angle) <= 8 * math.pi:
        raise ValueError('arc radius must be positive and angle within +/-1440 degrees')
    initial = direction
    slope = rise / (radius * abs(angle))
    sign = 1 if angle > 0 else -1
    right = (-direction[1], direction[0])
    centre = (current[0] + sign * radius * right[0], current[1] + sign * radius * right[1])
    limit = 2 * math.acos(max(-1.0, 1.0 - tolerance / radius))
    count = max(
        1,
        math.ceil(math.hypot(radius * angle, rise) / step),
        math.ceil(abs(angle) / max(limit, 1e-6)),
    )
    if count > max_samples:
        raise ValueError('path exceeds 20000 samples')

    def arc_point(t: float) -> tuple[Vec, tuple[float, float]]:
        a = angle * t
        p = (
            centre[0] + sign * radius * (math.sin(a) * direction[0] - math.cos(a) * right[0]),
            centre[1] + sign * radius * (math.sin(a) * direction[1] - math.cos(a) * right[1]),
            current[2] + rise * t,
        )
        d = (
            math.cos(a) * direction[0] + math.sin(a) * right[0],
            math.cos(a) * direction[1] + math.sin(a) * right[1],
        )
        return p, d

    end, final = arc_point(1.0)
    pts: list[RawSample] = [(*arc_point(k / count), slope) for k in range(1, count + 1)]
    return _SegmentOutput(initial, slope, end, final, pts)


def _sample_formula(
    kind: str,
    value: Any,
    current: Vec,
    direction: tuple[float, float],
    step: float,
    tolerance: float,
    _max_samples: int,
) -> _SegmentOutput:
    sampled_pts = _formula.sampled(kind, value, step, tolerance)
    right = (-direction[1], direction[0])
    transformed = [
        (
            (
                current[0] + p[0] * direction[0] + p[1] * right[0],
                current[1] + p[0] * direction[1] + p[1] * right[1],
                current[2] + p[2],
            ),
            (d[0] * direction[0] + d[1] * right[0], d[0] * direction[1] + d[1] * right[1]),
        )
        for p, d in sampled_pts
    ]
    end, final = transformed[-1]
    pts: list[RawSample] = [(p, d, None) for p, d in transformed[1:]]
    return _SegmentOutput(direction, None, end, final, pts)


SEGMENTS.register('line', _sample_line)
SEGMENTS.register('bezier', _sample_bezier)
SEGMENTS.register('arc', _sample_arc)
for _formula_kind in _formula.FORMULAS:
    SEGMENTS.register(_formula_kind, _sample_formula)


def sample_path(spec: dict) -> list[Sample]:
    """Sample lines, cubics, arcs, and registered analytic formulas into `Sample`s."""
    if not isinstance(spec, dict):
        raise ValueError('a path must be an object with segments')
    segments = spec.get('segments')
    if not isinstance(segments, list) or not segments or len(segments) > 512:
        raise ValueError('a path needs 1 to 512 segments')
    step = number(spec.get('step', 2.0), 'path step')
    tolerance = number(spec.get('tolerance', 0.025), 'path tolerance')
    if not 0.1 <= step <= 10 or not 0.001 <= tolerance <= 0.5:
        raise ValueError('path step must be 0.1..10 and tolerance 0.001..0.5')

    raw: list[RawSample] = []
    current: Vec = (0.0, 0.0, 0.0)
    direction = (1.0, 0.0)
    max_samples = 20000

    for segment in segments:
        if not isinstance(segment, dict) or len(segment) != 1:
            raise ValueError('each path segment must contain exactly one of line, bezier, arc')
        kind, value = next(iter(segment.items()))
        sampler = SEGMENTS.get(kind)
        if sampler is None:
            raise ValueError(f'unknown path segment {kind}')
        out = sampler(kind, value, current, direction, step, tolerance, max_samples)
        if out.initial[0] * direction[0] + out.initial[1] * direction[1] < 1 - 1e-5:
            raise ValueError('path segments must meet tangentially; use a Bezier or arc to turn')
        if not raw:
            raw.append((current, out.initial, out.initial_slope))
        if len(raw) + len(out.samples) > max_samples:
            raise ValueError('path exceeds 20000 samples; use a coarser step')
        raw.extend(out.samples)
        current, direction = out.end, out.final

    result: list[Sample] = []
    distance = 0.0
    for i, (point, seg_dir, slope) in enumerate(raw):
        if i:
            distance += math.dist(point, raw[i - 1][0])
        result.append(Sample(point, seg_dir, distance, slope))
    if distance < 1e-6:
        raise ValueError('path must have positive length')
    return result


def include_stations(samples: list[Sample], fractions) -> list[Sample]:
    """Include every style keyframe, even a narrow peak between curve samples."""
    total = samples[-1].distance
    candidates = sorted({s.distance for s in samples} | {t * total for t in fractions})
    distances = []
    for distance in candidates:
        if not distances or distance - distances[-1] > 1e-8:
            distances.append(distance)
    distances[-1] = total
    result, k = [], 1
    for distance in distances:
        while samples[k].distance < distance and k + 1 < len(samples):
            k += 1
        a, b = samples[k - 1], samples[k]
        t = (distance - a.distance) / (b.distance - a.distance)
        d = heading(
            (
                a.direction[0] + (b.direction[0] - a.direction[0]) * t,
                a.direction[1] + (b.direction[1] - a.direction[1]) * t,
                0,
            )
        )
        slope = a.slope if t == 0 else b.slope if t == 1 else None
        result.append(Sample(mix(a.point, b.point, t), d, distance, slope))
    return result


def stations(value, name: str, low: float, high: float) -> list[tuple[float, float]]:
    """A constant or sorted [fraction, value] stations, including 0 and 1."""
    if not isinstance(value, list):
        value = [[0, value], [1, value]]
    if not 2 <= len(value) <= 2048 or any(
        not isinstance(v, (list, tuple)) or len(v) != 2 for v in value
    ):
        raise ValueError(f'{name} needs [fraction, value] stations')
    result = [(number(t, name), number(v, name)) for t, v in value]
    if (
        result[0][0] != 0
        or result[-1][0] != 1
        or any(a[0] >= b[0] for a, b in zip(result, result[1:]))
    ):
        raise ValueError(f'{name} stations must increase from 0 to 1')
    if any(not low <= v <= high for _, v in result):
        raise ValueError(f'{name} must be within {low:g}..{high:g}')
    return result


def interpolate(keys: list[tuple[float, float]], t: float) -> float:
    for (a, va), (b, vb) in zip(keys, keys[1:]):
        if t <= b:
            return va + (vb - va) * (t - a) / (b - a)
    return keys[-1][1]
