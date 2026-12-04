"""Bind an authored box to one physical body in the current world."""

from __future__ import annotations

import math
import re

from .control import Point3, State


def bind_box(state: State, name: str, spawn: Point3 | None = None) -> int | None:
    bodies = state.bodies or {}
    matches = [body for body, (observed, _) in bodies.items() if observed == name]
    if not matches and spawn is not None and name.startswith('P_Box_'):
        matches = [
            body
            for body, (observed, pos) in bodies.items()
            if re.fullmatch(r'P_Box_MF(?:[0-9]{3,})?', observed) and math.dist(pos, spawn) < 1.5
        ]
    return matches[0] if len(matches) == 1 else None


def box_position(state: State, name: str, body: int | None) -> Point3 | None:
    if body is None:
        body = bind_box(state, name)
    entry = (state.bodies or {}).get(body) if body is not None else None
    return entry[1] if entry is not None else None
