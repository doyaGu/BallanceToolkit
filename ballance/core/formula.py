"""Bounded analytic route families; registry-driven with no expression evaluation."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Callable

from .geometry import number
from .registry import Registry

FormulaEval = Callable[[float], tuple[float, float, float]]


@dataclass(frozen=True)
class FormulaSpec:
    kind: str
    allowed_keys: frozenset[str]
    builder: Callable[[dict[str, float], float, float], FormulaEval]


FORMULAS: Registry[FormulaSpec] = Registry('formula')


def _smooth(u: float) -> float:
    return u * u * (3 - 2 * u)


def _build_wave(values: dict[str, float], length: float, rise: float) -> FormulaEval:
    amplitude = values.get('amplitude', 12)
    cycles = values.get('cycles', 1)
    crest = values.get('crest', 0)
    if (
        abs(amplitude) > 200
        or not 1 <= cycles <= 8
        or cycles != int(cycles)
        or abs(crest) > 100
    ):
        raise ValueError('wave needs integer cycles 1..8, amplitude +/-200 and crest +/-100')

    def evaluate(u: float) -> tuple[float, float, float]:
        t = 2 * math.pi * cycles * u
        return (
            length * u,
            amplitude * math.sin(t) ** 3,
            rise * _smooth(u) + crest * math.sin(math.pi * u) ** 2,
        )

    return evaluate


def _build_weave(values: dict[str, float], length: float, rise: float) -> FormulaEval:
    width = values.get('width', 45)
    lift = values.get('lift', 14)
    hand = values.get('hand', 1)
    if not 10 <= width <= 500 or abs(lift) > 100 or hand not in (-1, 1):
        raise ValueError('weave needs width 10..500, lift +/-100, hand +/-1')
    a, b = length / 2, hand * width / 2
    norm = math.hypot(a, 2 * b)
    c, s = a / norm, 2 * b / norm

    def evaluate(u: float) -> tuple[float, float, float]:
        t = 2 * math.pi * u
        x, y = a * math.sin(t), b * math.sin(2 * t)
        return (x * c + y * s, -x * s + y * c, lift * (1 - math.cos(t)) + rise * _smooth(u))

    return evaluate


def _build_eased_turn(values: dict[str, float], length: float, rise: float) -> FormulaEval:
    angle = math.radians(values.get('angle', 90))
    if not 0 < abs(angle) <= 2 * math.pi:
        raise ValueError('eased_turn angle must be nonzero and within +/-360')
    # Preintegrate theta(u)=angle*(3u^2-2u^3). Curvature starts and ends at zero.
    count = 4096
    xs, ys = [0.0], [0.0]

    def interval(a: float, b: float) -> tuple[float, float]:
        angles = [angle * _smooth(u) for u in (a, (a + b) / 2, b)]
        return tuple(
            length * (b - a) / 6 * (fn(angles[0]) + 4 * fn(angles[1]) + fn(angles[2]))
            for fn in (math.cos, math.sin)
        )

    for i in range(count):
        x, y = interval(i / count, (i + 1) / count)
        xs.append(xs[-1] + x)
        ys.append(ys[-1] + y)

    def evaluate(u: float) -> tuple[float, float, float]:
        i = min(int(u * count), count)
        x, y = interval(i / count, u)
        return xs[i] + x, ys[i] + y, rise * _smooth(u)

    return evaluate


FORMULAS.register(
    'wave',
    FormulaSpec('wave', frozenset({'length', 'amplitude', 'cycles', 'rise', 'crest'}), _build_wave),
)
FORMULAS.register(
    'weave',
    FormulaSpec('weave', frozenset({'length', 'width', 'lift', 'rise', 'hand'}), _build_weave),
)
FORMULAS.register(
    'eased_turn',
    FormulaSpec('eased_turn', frozenset({'length', 'angle', 'rise'}), _build_eased_turn),
)


def curve(kind: str, spec: dict) -> FormulaEval:
    formula_spec = FORMULAS.require(kind, context='formula')
    if not isinstance(spec, dict) or set(spec) - formula_spec.allowed_keys:
        raise ValueError(f'unknown {kind} formula options')
    values = {k: number(v, k) for k, v in spec.items()}
    length = values.get('length', 100)
    rise = values.get('rise', 0)
    if not 5 <= length <= 2000 or abs(rise) > 500:
        raise ValueError('formula length must be 5..2000 and rise within +/-500')
    return formula_spec.builder(values, length, rise)


def sampled(kind: str, spec: dict, step: float, tolerance: float):
    evaluate = curve(kind, spec)
    points = [(0.0, evaluate(0))]

    def split(a, pa, b, pb, depth=0):
        m = (a + b) / 2
        pm = evaluate(m)
        chord_mid = tuple((p + q) / 2 for p, q in zip(pa, pb))
        if math.dist(pa, pb) <= step and math.dist(pm, chord_mid) <= tolerance:
            points.append((b, pb))
            return
        if depth >= 20 or len(points) > 19900:
            raise ValueError('formula exceeds the sampling budget')
        split(a, pa, m, pm, depth + 1)
        split(m, pm, b, pb, depth + 1)

    # Seed at least sixteen samples per permitted period to prevent midpoint aliasing.
    for i in range(128):
        split(i / 128, evaluate(i / 128), (i + 1) / 128, evaluate((i + 1) / 128))
    result = []
    for u, p in points:
        lo, hi = max(0, u - 1e-6), min(1, u + 1e-6)
        a, b = evaluate(lo), evaluate(hi)
        dx, dy = b[0] - a[0], b[1] - a[1]
        norm = math.hypot(dx, dy)
        if norm < 1e-12:
            raise ValueError('formula has a stationary horizontal tangent')
        result.append((p, (dx / norm, dy / norm)))
    return result
