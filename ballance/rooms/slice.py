"""Compatibility re-export of `ballance.route.room_slice`.

The route-connected grid room slice (`lay_room`, `compile_gameplay_semantics`,
`solve_room_semantics`) lives under `ballance.route.room_slice` so `route`
remains acyclic with respect to the higher-level `rooms` board compiler.
"""

from __future__ import annotations

from ..route.room_slice import (
    DEFAULT_TILE_SIZE,
    DIR_VEC,
    FLOOR_DEPTH,
    OPP_DIR,
    STOPPER_THICKNESS,
    STOPPER_Y_BOTTOM,
    STOPPER_Y_TOP,
    VEC_DIR,
    WALL_HEIGHT,
    WALL_THICKNESS,
    compile_gameplay_semantics,
    lay_room,
    room_box,
    solve_room_semantics,
)

__all__ = [
    'DEFAULT_TILE_SIZE',
    'DIR_VEC',
    'FLOOR_DEPTH',
    'OPP_DIR',
    'STOPPER_THICKNESS',
    'STOPPER_Y_BOTTOM',
    'STOPPER_Y_TOP',
    'VEC_DIR',
    'WALL_HEIGHT',
    'WALL_THICKNESS',
    'compile_gameplay_semantics',
    'lay_room',
    'room_box',
    'solve_room_semantics',
]
