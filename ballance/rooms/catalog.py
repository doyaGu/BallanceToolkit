"""Declarative room-board catalog loaded from `ballance/specs/room_catalog.json`.

Single source of truth for room geometry constants, all 9 `LinkKind` topology
and semantic traits, and chute specifications shared across `rooms.primitives`,
`rooms.semantics`, and `rooms.board`.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

from ..core.registry import load_spec


@dataclass(frozen=True)
class RoomGeometrySpec:
    tile: float
    wall_thickness: float
    wall_height: float
    floor_depth: float
    lintel_bottom: float
    lintel_top: float
    box_size: float
    pit_width: float
    pit_depth: float
    pit_well_len: float
    pit_slot_len: float
    deck_height: float
    stopper_thickness: float
    stopper_y_bottom: float
    stopper_y_top: float
    default_push_balls: tuple[str, ...]


@dataclass(frozen=True)
class LinkTypeSpec:
    kind: str
    directed: bool = False
    opens_u: bool = True
    opens_v: bool = True
    adds_lintel: bool = False
    creates_fan_hole: bool = False
    sets_can_fall: bool = False
    is_open_passage: bool = False
    is_latch_bridge: bool = False
    free_ball_passable: bool = False
    box_passable: bool = False
    requires_latch: bool = False
    requires_pit: bool = False
    edge_kind: str = ''
    module: str | None = None
    span: float | None = None
    corridor_width: float | None = None


@dataclass(frozen=True)
class ChuteTypeSpec:
    kind: str
    wall_thickness: float
    sh_along: float
    sh_far: float
    sh_cross: float
    top_height: float
    entity_kind: str


class RoomCatalog:
    """Immutable query facade over `ballance/specs/room_catalog.json`."""

    def __init__(self, raw: dict[str, Any]) -> None:
        g = raw['geometry']
        self.geometry = RoomGeometrySpec(
            tile=float(g['tile']),
            wall_thickness=float(g['wall_thickness']),
            wall_height=float(g['wall_height']),
            floor_depth=float(g['floor_depth']),
            lintel_bottom=float(g['lintel_bottom']),
            lintel_top=float(g['lintel_top']),
            box_size=float(g['box_size']),
            pit_width=float(g['pit_width']),
            pit_depth=float(g['pit_depth']),
            pit_well_len=float(g['pit_well_len']),
            pit_slot_len=float(g['pit_slot_len']),
            deck_height=float(g['deck_height']),
            stopper_thickness=float(g['stopper_thickness']),
            stopper_y_bottom=float(g['stopper_y_bottom']),
            stopper_y_top=float(g['stopper_y_top']),
            default_push_balls=tuple(g['default_push_balls']),
        )
        self._links: dict[str, LinkTypeSpec] = {}
        for kind, entry in raw['links'].items():
            self._links[kind] = LinkTypeSpec(
                kind=kind,
                directed=bool(entry.get('directed', False)),
                opens_u=bool(entry.get('opens_u', True)),
                opens_v=bool(entry.get('opens_v', True)),
                adds_lintel=bool(entry.get('adds_lintel', False)),
                creates_fan_hole=bool(entry.get('creates_fan_hole', False)),
                sets_can_fall=bool(entry.get('sets_can_fall', False)),
                is_open_passage=bool(entry.get('is_open_passage', False)),
                is_latch_bridge=bool(entry.get('is_latch_bridge', False)),
                free_ball_passable=bool(entry.get('free_ball_passable', False)),
                box_passable=bool(entry.get('box_passable', False)),
                requires_latch=bool(entry.get('requires_latch', False)),
                requires_pit=bool(entry.get('requires_pit', False)),
                edge_kind=str(entry.get('edge_kind', kind)),
                module=entry.get('module'),
                span=float(entry['span']) if entry.get('span') is not None else None,
                corridor_width=(
                    float(entry['corridor_width'])
                    if entry.get('corridor_width') is not None
                    else None
                ),
            )
        self._chutes: dict[str, ChuteTypeSpec] = {}
        for kind, entry in raw['chutes'].items():
            self._chutes[kind] = ChuteTypeSpec(
                kind=kind,
                wall_thickness=float(entry['wall_thickness']),
                sh_along=float(entry['sh_along']),
                sh_far=float(entry['sh_far']),
                sh_cross=float(entry['sh_cross']),
                top_height=float(entry['top_height']),
                entity_kind=str(entry['entity_kind']),
            )

    @property
    def links(self) -> dict[str, LinkTypeSpec]:
        return dict(self._links)

    @property
    def chutes(self) -> dict[str, ChuteTypeSpec]:
        return dict(self._chutes)

    def link_kinds(self) -> tuple[str, ...]:
        return tuple(self._links.keys())

    def require_link(self, kind: str) -> LinkTypeSpec:
        spec = self._links.get(kind)
        if spec is None:
            raise ValueError(
                f'unknown room link kind {kind!r}; supported: {", ".join(sorted(self._links))}'
            )
        return spec

    def require_chute(self, kind: str) -> ChuteTypeSpec:
        spec = self._chutes.get(kind)
        if spec is None:
            raise ValueError(
                f'unknown room chute kind {kind!r}; supported: {", ".join(sorted(self._chutes))}'
            )
        return spec

    def link_kinds_where(self, predicate) -> frozenset[str]:
        return frozenset(k for k, spec in self._links.items() if predicate(spec))

    @property
    def directed_link_kinds(self) -> frozenset[str]:
        return self.link_kinds_where(lambda s: s.directed)

    @property
    def open_passage_kinds(self) -> frozenset[str]:
        return self.link_kinds_where(lambda s: s.is_open_passage)

    @property
    def latch_bridge_kinds(self) -> frozenset[str]:
        return self.link_kinds_where(lambda s: s.is_latch_bridge)

    @property
    def free_ball_passable_kinds(self) -> frozenset[str]:
        return self.link_kinds_where(lambda s: s.free_ball_passable)


ROOM_CATALOG = RoomCatalog(load_spec('room_catalog'))
