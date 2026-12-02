"""Grid-room & multi-sector room-board authoring and gameplay semantics compiler."""

from .board import (
    ChuteSpec,
    FreeBallSpec,
    LinkSpec,
    PushRule,
    RoomBoard,
    SwitchSpec,
    TileNode,
    check_board_runways,
    compile_board,
    derive_board_semantics,
)
from .slice import (
    DEFAULT_TILE_SIZE,
    compile_gameplay_semantics,
    lay_room,
    room_box,
    solve_room_semantics,
)

__all__ = [
    'ChuteSpec',
    'DEFAULT_TILE_SIZE',
    'FreeBallSpec',
    'LinkSpec',
    'PushRule',
    'RoomBoard',
    'SwitchSpec',
    'TileNode',
    'check_board_runways',
    'compile_board',
    'compile_gameplay_semantics',
    'derive_board_semantics',
    'lay_room',
    'room_box',
    'solve_room_semantics',
]
