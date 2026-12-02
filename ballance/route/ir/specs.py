"""Declarative route piece catalog loaded from `ballance/specs/piece_catalog.json`.

Single source of truth for piece categories, editable fields, heading/snapping
traits, port connection modes, mirroring policies, clash/corridor traits, and
witness heuristics.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

from ...core.registry import load_spec


@dataclass(frozen=True)
class PieceSpec:
    kind: str
    category: str
    geometry_editable: bool
    editable_fields: frozenset[str]
    disambiguate_when_absent: tuple[str, ...] = ()
    arbitrary_heading: bool = False
    snappable: bool = False
    rail_entry: bool = False
    flown: bool = False
    grid_slope: bool = False
    self_clash_curve: bool = False
    legal_drop_corridor: bool = False
    port_connect: str | None = None
    mirror: str = 'standard'
    witness_terminal_fraction: float = 0.75
    witness_is_gate: bool = False


class PieceCatalog:
    """Immutable query facade over `ballance/specs/piece_catalog.json`."""

    def __init__(self, raw: dict[str, Any]) -> None:
        self._specs: dict[str, PieceSpec] = {}
        for kind, entry in raw['pieces'].items():
            self._specs[kind] = PieceSpec(
                kind=kind,
                category=str(entry['category']),
                geometry_editable=bool(entry.get('geometry_editable', False)),
                editable_fields=frozenset(entry['editable_fields']),
                disambiguate_when_absent=tuple(entry.get('disambiguate_when_absent', ())),
                arbitrary_heading=bool(entry.get('arbitrary_heading', False)),
                snappable=bool(entry.get('snappable', False)),
                rail_entry=bool(entry.get('rail_entry', False)),
                flown=bool(entry.get('flown', False)),
                grid_slope=bool(entry.get('grid_slope', False)),
                self_clash_curve=bool(entry.get('self_clash_curve', False)),
                legal_drop_corridor=bool(entry.get('legal_drop_corridor', False)),
                port_connect=entry.get('port_connect'),
                mirror=str(entry.get('mirror', 'standard')),
                witness_terminal_fraction=float(entry.get('witness_terminal_fraction', 0.75)),
                witness_is_gate=bool(entry.get('witness_is_gate', False)),
            )
        self.extra_legal_drop_corridor_whats: frozenset[str] = frozenset(
            raw.get('extra_legal_drop_corridor_whats', ())
        )
        self.standard_mirror_side_fields: tuple[str, ...] = tuple(
            raw.get('standard_mirror_side_fields', ())
        )

    @property
    def specs(self) -> dict[str, PieceSpec]:
        return dict(self._specs)

    def get(self, kind: str) -> PieceSpec | None:
        return self._specs.get(kind)

    def require(self, kind: str) -> PieceSpec:
        spec = self._specs.get(kind)
        if spec is None:
            raise ValueError(f'unknown route piece kind {kind!r}')
        return spec

    def all_kinds(self) -> tuple[str, ...]:
        return tuple(self._specs.keys())

    def kinds_in_category(self, category: str) -> tuple[str, ...]:
        return tuple(k for k, spec in self._specs.items() if spec.category == category)

    def kinds_where(self, predicate) -> tuple[str, ...]:
        return tuple(k for k, spec in self._specs.items() if predicate(spec))

    @property
    def geometry_fields(self) -> dict[str, set[str]]:
        return {
            k: set(spec.editable_fields)
            for k, spec in self._specs.items()
            if spec.geometry_editable
        }

    @property
    def edit_fields(self) -> dict[str, set[str]]:
        return {k: set(spec.editable_fields) for k, spec in self._specs.items()}

    @property
    def arbitrary_heading_kinds(self) -> tuple[str, ...]:
        return self.kinds_where(lambda s: s.arbitrary_heading)

    @property
    def snappable_kinds(self) -> tuple[str, ...]:
        return self.kinds_where(lambda s: s.snappable)

    @property
    def rail_entry_kinds(self) -> tuple[str, ...]:
        return self.kinds_where(lambda s: s.rail_entry)

    @property
    def flown_kinds(self) -> tuple[str, ...]:
        return self.kinds_where(lambda s: s.flown)

    @property
    def grid_slope_kinds(self) -> tuple[str, ...]:
        return self.kinds_where(lambda s: s.grid_slope)

    @property
    def self_clash_curve_kinds(self) -> tuple[str, ...]:
        return self.kinds_where(lambda s: s.self_clash_curve)

    @property
    def legal_drop_corridor_whats(self) -> frozenset[str]:
        return (
            frozenset(self.kinds_where(lambda s: s.legal_drop_corridor))
            | self.extra_legal_drop_corridor_whats
        )

    @property
    def port_connect_kinds(self) -> tuple[str, ...]:
        return self.kinds_where(lambda s: s.port_connect is not None)

    @property
    def witness_gate_kinds(self) -> frozenset[str]:
        return frozenset(self.kinds_where(lambda s: s.witness_is_gate))

    def piece_kinds(self, piece: dict) -> list[str]:
        """Return all declared piece kinds present in `piece`, honoring disambiguation rules."""
        found: list[str] = []
        for key, spec in self._specs.items():
            if key not in piece:
                continue
            if spec.disambiguate_when_absent and any(
                other in piece for other in spec.disambiguate_when_absent
            ):
                continue
            found.append(key)
        return found

    def piece_kind(self, piece: dict) -> str | None:
        if 'resource' in piece:
            return 'resource'
        found = self.piece_kinds(piece)
        return found[0] if len(found) == 1 else None

    def is_witness_gate(self, what: str) -> bool:
        return what.startswith('P_Modul_') or what in self.witness_gate_kinds

    def witness_terminal_fraction(self, what: str) -> float:
        spec = self._specs.get(what)
        return spec.witness_terminal_fraction if spec is not None else 0.75


PIECE_CATALOG = PieceCatalog(load_spec('piece_catalog'))
