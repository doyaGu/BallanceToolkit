"""Unified data-driven route piece registry and layout dispatcher.

Binds every piece kind declared in `ballance/specs/piece_catalog.json`
(`PIECE_CATALOG`) to its concrete adapter handler (`freeform`, `vertical`,
`room`, `grid`, `native`) inside one `PIECE_REGISTRY` with zero circular
dependencies.
"""

from __future__ import annotations

import difflib
from typing import Any, Callable

from ...core.registry import Registry
from ...kit.floors import NARROW
from ...kit.rails import ABOVE_V, Beam, Ring
from .. import freeform, placement, room_slice, vertical
from ..ir import ports
from ..ir.model import Sector, Track
from ..ir.specs import PIECE_CATALOG
from .primitives import PIECES as GRID_NATIVE_PIECES, dock_wide, place_element

PieceHandler = Callable[[Any, int, Sector, dict, Track], Any]

PIECE_REGISTRY: Registry[PieceHandler] = Registry('route_piece')


def _register_default_pieces() -> None:
    for kind in PIECE_CATALOG.kinds_in_category('freeform'):
        PIECE_REGISTRY.register(kind, freeform.lay)
    for kind in PIECE_CATALOG.kinds_in_category('vertical'):
        PIECE_REGISTRY.register(kind, vertical.VERTICAL_PIECES[kind])
    PIECE_REGISTRY.register('room', room_slice.lay_room)
    for kind, handler in GRID_NATIVE_PIECES.items():
        PIECE_REGISTRY.register(kind, handler)


_register_default_pieces()


def piece_kind_error(piece: dict, kinds: list[str]) -> str:
    """Why a piece names no kind, or several, with the kinds its keys may have meant."""
    known = sorted(PIECE_CATALOG.all_kinds())
    if kinds:
        return (
            f'a route piece is one kind, but this one names {len(kinds)}: {", ".join(kinds)}'
            ' (put each in a piece of its own)'
        )
    guesses = [
        f'{key!r} -> {match[0]!r}'
        for key in piece
        if isinstance(key, str)
        for match in [difflib.get_close_matches(key, known, n=1, cutoff=0.6)]
        if match
    ]
    if guesses:
        return f'a route piece names no known kind; did you mean {", ".join(guesses)}?'
    return f'a route piece names no known kind (one of: {", ".join(known)})'


def lay_piece(layout: Any, sector: int, part: Sector, piece: dict, track: Track) -> None:
    # warnings raised while it is laid belong to this piece (see Layout.warn)
    outer = getattr(layout, 'laying', None)
    origin = getattr(piece, 'origin', None)
    layout.laying = getattr(origin, 'pointer', None) or outer
    try:
        context = placement.begin(layout, part, piece, track)
        _lay_piece(layout, sector, part, piece, track)
        track.slope = ports.grid_slope(piece) if track.free_port is None else track.free_port.slope
        placement.finish(layout, piece, track, context)
    finally:
        layout.laying = outer


def _lay_piece(layout: Any, sector: int, part: Sector, piece: dict, track: Track) -> None:
    """Lay one route piece via `PIECE_CATALOG` + `PIECE_REGISTRY` and place its elements."""
    piece_deck = piece.get('deck')
    if piece_deck is not None:
        if type(piece_deck) is not int:
            raise ValueError(f'piece deck must be an integer, got {piece_deck!r}')
        if track.deck is not None and piece_deck != track.deck:
            layout.has_phase2b_vertical = True
            if (
                track.run is None
                and track.free_port is None
                and track.floor in ('road', 'wide', 'area', 'turn')
            ):
                layout.open(layout.floors, track.p, track.d, track.width)
                layout.floors = part.grid(track.p)
                layout.open(layout.floors, track.p, track.d, track.width)
        track.deck = piece_deck

    kinds = PIECE_CATALOG.piece_kinds(piece)
    if len(kinds) != 1:
        raise ValueError(piece_kind_error(piece, kinds))
    kind = kinds[0]
    spec = PIECE_CATALOG.require(kind)
    handler = PIECE_REGISTRY.require(kind, context='route piece')

    if spec.category == 'freeform':
        handler(layout, sector, part, piece, track)
        return
    if spec.category == 'vertical':
        layout.has_phase2b_vertical = True
        if kind != 'helix':
            ports.prepare_grid(layout, part, track, piece)
        start, heading = track.p, track.d
        ramp = handler(layout, sector, part, piece, track)
        if ramp is not None and kind != 'helix':
            element_floors = track.element_floors or layout.floors
            for element in piece.get('elements', []):
                place_element(layout, sector, element_floors, piece, element, start, heading, ramp)
        return
    if spec.category == 'room':
        handler(layout, sector, part, piece, track)
        return

    if track.free_port is None and not isinstance(track.run, Beam):
        # Standard measured rail/floor joins share the same port contract.
        if (
            track.run is not None
            or (track.width == NARROW and track.floor in ('road', 'turn', 'module', 'trafo'))
        ) and spec.port_connect is not None:
            before = ports.incoming(layout, track)
            after = ports.entry(piece, track, ports.Section(spec.port_connect))
            layout.connections.append(ports.connect(before, after, grid=True))

    ports.prepare_grid(layout, part, track, piece)
    track.element_floors = None
    floors = layout.floors
    start, heading = track.p, track.d
    rail = 'rail' in piece or 'rail_turn' in piece
    beam = 'beam' in piece or 'beam_turn' in piece
    if beam and track.run is None:
        raise ValueError('a beam goes on from a rail')
    if isinstance(track.run, Beam) and not ('rail' in piece or beam or 'fall' in piece):
        raise ValueError('a beam goes on to a beam, a beam_turn, a rail or a fall')
    if ('cradle' in piece or 'fan' in piece or 'tower' in piece) and track.run is None:
        raise ValueError(
            "the ball comes into the cradle, the fan's block or the fan's tower on a rail"
        )
    if track.railed:
        if 'rail' in piece or 'rail_turn' in piece:
            raise ValueError('a rail with railings goes straight on to a narrow road')
        if (
            'road' not in piece
            or piece.get('width', 'narrow') != 'narrow'
            or float(piece['road']) < track.railed
        ):
            raise ValueError(
                f'a rail with railings ends on a narrow road {track.railed:g} long at least'
            )
        track.railed = 0.0
    if 'fall' in piece and track.run is None and track.floor not in ('log', 'trough'):
        raise ValueError("the ball falls from a rail's, a log's or a trough's end")
    if track.floor == 'fall' and not (
        'area' in piece or 'log' in piece or 'trough' in piece or piece.get('node') == 'diamond'
    ):
        raise ValueError('a fall lands in an area, a diamond, on a log or in a trough')
    if track.floor == 'log' and 'log' not in piece and 'fall' not in piece:
        raise ValueError('a log goes on to another log or a fall')
    if track.floor == 'node' and ('road' not in piece or piece.get('width', 'narrow') != 'narrow'):
        raise ValueError('an octagon is left by a narrow road')
    if track.floor == 'trough' and not ('trough' in piece or 'log' in piece or 'fall' in piece):
        raise ValueError('a trough goes on to another trough, a log or a fall')
    if rail and track.run is None:
        if track.floor == 'wide':
            dock_wide(layout, sector, part, track)
        elif track.floor not in ('road', 'area'):
            raise ValueError('a rail starts from a narrow road, a wide one or an area')
        else:
            layout.dock(floors, track.p, track.d)
            track.run = [Ring(track.p[0], track.h + ABOVE_V, track.p[1], track.d[0], track.d[1])]
    elif (
        not rail
        and not beam
        and not ('fall' in piece or 'cradle' in piece or 'fan' in piece or 'tower' in piece)
        and track.run is not None
    ):
        layout.floors = floors = part.grid(track.p)
        if 'road' in piece and piece.get('width') == 'wide':
            dock_wide(layout, sector, part, track)
            floors = layout.floors
        elif not ('area' in piece or 'road' in piece):
            raise ValueError('a rail ends at a narrow road, a wide one or an area')
        else:
            layout.dock(floors, track.p, track.d)
            part.rails.runs.append(track.run)
            track.run = None
    if (rail or beam) and piece.get('elements'):
        raise ValueError('elements stand on floors, not on rails or beams')
    ramp = handler(layout, sector, part, piece, track)
    element_floors = track.element_floors or layout.floors
    for element in piece.get('elements', []):
        place_element(layout, sector, element_floors, piece, element, start, heading, ramp)
