"""Grid-room authoring and gameplay semantics compiler (Phase 1A vertical slice)."""

from .slice import (
    DEFAULT_TILE_SIZE,
    compile_gameplay_semantics,
    lay_room,
    room_box,
    solve_room_semantics,
)

__all__ = [
    'DEFAULT_TILE_SIZE',
    'compile_gameplay_semantics',
    'lay_room',
    'room_box',
    'solve_room_semantics',
]
