"""Canonical foundational domain types, ball kinds, cardinal headings, and 3D vector math."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Literal

Vec3 = tuple[float, float, float]
Point2 = tuple[float, float]
Heading2 = tuple[float, float]

BallKind = Literal['Wood', 'Stone', 'Paper']
DirName = Literal['+x', '-x', '+z', '-z']

BALL_KINDS: tuple[BallKind, ...] = ('Wood', 'Stone', 'Paper')
BALL_ENTITY_NAMES: dict[BallKind, str] = {
    'Wood': 'Ball_Wood',
    'Stone': 'Ball_Stone',
    'Paper': 'Ball_Paper',
}
_BALL_ALIASES: dict[str, BallKind] = {
    'wood': 'Wood',
    'ball_wood': 'Wood',
    'stone': 'Stone',
    'ball_stone': 'Stone',
    'paper': 'Paper',
    'ball_paper': 'Paper',
}

CARDINAL_DIRS: tuple[DirName, ...] = ('+x', '-x', '+z', '-z')
DIR_VEC: dict[DirName, tuple[int, int]] = {
    '+x': (1, 0),
    '-x': (-1, 0),
    '+z': (0, 1),
    '-z': (0, -1),
}
OPP_DIR: dict[DirName, DirName] = {
    '+x': '-x',
    '-x': '+x',
    '+z': '-z',
    '-z': '+z',
}
VEC_DIR: dict[tuple[int, int], DirName] = {vec: name for name, vec in DIR_VEC.items()}


def normalize_ball_kind(value: str, *, allow_none: bool = False) -> BallKind | None:
    """Normalize `'Wood'` / `'wood'` / `'Ball_Wood'` to canonical `BallKind`."""
    if not isinstance(value, str):
        if allow_none:
            return None
        raise ValueError(f'ball kind must be a string, got {value!r}')
    normalized = _BALL_ALIASES.get(value.strip().lower())
    if normalized is None:
        if allow_none:
            return None
        raise ValueError(f'unknown ball kind {value!r}; expected one of {BALL_KINDS}')
    return normalized


def dir_name_of(dx: float, dz: float) -> DirName:
    """Return cardinal `DirName` for a cardinal XZ heading."""
    if dx > 0.5 and abs(dz) < 0.5:
        return '+x'
    if dx < -0.5 and abs(dz) < 0.5:
        return '-x'
    if dz > 0.5 and abs(dx) < 0.5:
        return '+z'
    if dz < -0.5 and abs(dx) < 0.5:
        return '-z'
    raise ValueError(f'non-cardinal heading ({dx}, {dz})')


def v_add(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def v_sub(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def v_scale(v: Vec3, s: float) -> Vec3:
    return (v[0] * s, v[1] * s, v[2] * s)


def v_dot(a: Vec3, b: Vec3) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def v_cross(a: Vec3, b: Vec3) -> Vec3:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def v_len(v: Vec3) -> float:
    return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])


def v_unit(v: Vec3) -> Vec3:
    length = v_len(v)
    if length < 1e-12:
        return (0.0, 0.0, 0.0)
    return (v[0] / length, v[1] / length, v[2] / length)


def v_lerp(a: Vec3, b: Vec3, t: float) -> Vec3:
    return (
        a[0] + (b[0] - a[0]) * t,
        a[1] + (b[1] - a[1]) * t,
        a[2] + (b[2] - a[2]) * t,
    )


def v_turn_y(v: Vec3, degrees: float) -> Vec3:
    """Rotate 3D vector around Y in Virtools' left-handed Y-up frame."""
    rad = math.radians(degrees)
    c, s = math.cos(rad), math.sin(rad)
    return (v[0] * c + v[2] * s, v[1], -v[0] * s + v[2] * c)


@dataclass(frozen=True)
class Pose3D:
    """Unified 3D position, horizontal unit heading, and longitudinal grade."""

    position: Vec3
    heading: Heading2
    grade: float = 0.0

    def to_dict(self) -> dict[str, object]:
        return {
            'position': [round(float(v), 4) for v in self.position],
            'heading': [round(float(v), 6) for v in self.heading],
            'grade': round(float(self.grade), 6),
        }
