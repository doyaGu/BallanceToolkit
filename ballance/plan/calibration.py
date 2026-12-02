"""IVP empirically measured stable-traversal calibration loader and validator.

Every numeric bound is labeled as an empirically measured stable traversal
interval under stated entry speed, ball kind, surface, control policy, and
frame duration — never overstated as a theoretical zero-failure maximum.
Canonical calibration data lives in `ballance/specs/physics_calibration.json`.
"""

from __future__ import annotations

import hashlib
import json
from functools import lru_cache
from pathlib import Path
from typing import Any

from ..core.registry import spec_path
from ..core.types import BALL_KINDS

PLANNER_VERSION = '2c.1'
CALIBRATION_PATH = spec_path('physics_calibration.json')
VALID_BALLS = BALL_KINDS


@lru_cache(maxsize=4)
def load_calibration(path: Path | None = None) -> dict[str, Any]:
    target = CALIBRATION_PATH if path is None else Path(path)
    data = json.loads(target.read_text(encoding='utf-8'))
    if data.get('schema_version') != 1:
        raise ValueError(f'unsupported calibration schema_version: {data.get("schema_version")}')
    if data.get('classification') != 'empirically_measured_stable_range':
        raise ValueError('calibration table must be classified as empirically_measured_stable_range')
    balls = data.get('balls')
    if not isinstance(balls, dict) or set(balls) != set(VALID_BALLS):
        raise ValueError(f'calibration table must define exactly {VALID_BALLS}')
    return data


def calibration_sha256(path: Path | None = None) -> str:
    data = load_calibration(path)
    canonical = json.dumps(data, sort_keys=True, separators=(',', ':'), allow_nan=False).encode('utf-8')
    return hashlib.sha256(canonical).hexdigest()


def planner_identity(path: Path | None = None) -> dict[str, str]:
    return {
        'planner_version': PLANNER_VERSION,
        'calibration_sha256': calibration_sha256(path),
    }


def surface_limits(ball_kind: str, surface: str, path: Path | None = None) -> dict[str, float]:
    ball = ball_kind.capitalize()
    if ball not in VALID_BALLS:
        raise ValueError(f'unknown ball kind {ball_kind!r}; expected one of {VALID_BALLS}')
    cal = load_calibration(path)['balls'][ball]['surfaces']
    if surface not in cal:
        raise ValueError(f'unknown calibrated surface {surface!r}; known: {sorted(cal)}')
    return dict(cal[surface])


def vertical_limits(ball_kind: str, path: Path | None = None) -> dict[str, Any]:
    ball = ball_kind.capitalize()
    if ball not in VALID_BALLS:
        raise ValueError(f'unknown ball kind {ball_kind!r}; expected one of {VALID_BALLS}')
    return dict(load_calibration(path)['balls'][ball]['vertical_primitives'])


def validate_grade(
    ball_kind: str,
    surface: str,
    grade: float,
    *,
    path: Path | None = None,
) -> str | None:
    """Return None if `grade` (rise/run; >0 climb, <0 descend) lies inside the
    empirically measured stable range, else an actionable diagnostic message."""
    limits = surface_limits(ball_kind, surface, path)
    if grade > limits['max_climb_grade'] + 1e-9:
        return (
            f'{ball_kind} on {surface}: climb grade {grade:.3f} exceeds empirically measured '
            f'stable range <= {limits["max_climb_grade"]:.3f}'
        )
    if -grade > limits['max_descend_grade'] + 1e-9:
        return (
            f'{ball_kind} on {surface}: descend grade {abs(grade):.3f} exceeds empirically measured '
            f'stable range <= {limits["max_descend_grade"]:.3f}'
        )
    return None


def validate_vertical_primitive(
    ball_kind: str,
    kind: str,
    *,
    rise: float = 0.0,
    drop: float = 0.0,
    radius: float = 0.0,
    pitch: float = 0.0,
    pair_clearance: float | None = None,
    leg_rise: float | None = None,
    path: Path | None = None,
) -> str | None:
    vlim = vertical_limits(ball_kind, path)
    if kind == 'fan_shaft':
        lo, hi = vlim['fan_shaft_rise_range']
        if rise > hi + 1e-9 or rise < lo - 1e-9:
            return (
                f'{ball_kind} on fan_shaft: rise {rise:g}u outside empirically measured '
                f'stable range [{lo:g}, {hi:g}]u'
            )
    elif kind == 'drop_shaft':
        lo, hi = vlim['drop_shaft_range']
        if drop < lo - 1e-9 or drop > hi + 1e-9:
            return (
                f'{ball_kind} on drop_shaft: drop {drop:g}u outside empirically measured '
                f'stable range [{lo:g}, {hi:g}]u'
            )
    elif kind == 'helix':
        if radius < vlim['helix_min_radius'] - 1e-9:
            return (
                f'{ball_kind} on helix: radius {radius:g}u below empirically measured '
                f'stable minimum {vlim["helix_min_radius"]:g}u'
            )
        if abs(pitch) < vlim['helix_min_pitch_floor'] - 1e-9:
            return (
                f'{ball_kind} on helix: |pitch| {abs(pitch):g}u below required clearance '
                f'{vlim["helix_min_pitch_floor"]:g}u'
            )
    elif kind == 'switchback':
        clearance = (
            abs(float(pair_clearance))
            if pair_clearance is not None
            else (2.0 * abs(float(leg_rise)) if leg_rise is not None else 0.0)
        )
        min_pair = float(vlim['switchback_min_pair_clearance'])
        if clearance < min_pair - 1e-9:
            return (
                f'{ball_kind} on switchback: stacked pair clearance {clearance:g}u below '
                f'required minimum {min_pair:g}u'
            )
    return None
