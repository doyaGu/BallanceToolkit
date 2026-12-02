"""Declarative planner archetypes and router profile loaded from `plan_archetypes.json`."""

from __future__ import annotations

import copy
from dataclasses import dataclass
from typing import Any

from ..core.registry import load_spec


@dataclass(frozen=True)
class NodeKindSpec:
    kind: str
    emits_piece: bool
    role: str | None = None
    default_area: tuple[float, float] | None = None
    default_railings: str | None = None
    default_ball: str | None = None


@dataclass(frozen=True)
class EdgeKindSpec:
    kind: str
    allowed_roles: frozenset[str]
    category: str


@dataclass(frozen=True)
class RouterProfile:
    grid_step: float = 5.0
    vertical_step: float = 2.5
    max_expansions: int = 4000
    max_local_undos: int = 1
    turn_penalty: float = 1.5
    vertical_heuristic_weight: float = 2.0
    detour_window: float = 60.0
    close_window: float = 35.0
    handle_scales: tuple[float, ...] = (1.0 / 3.0, 0.3905, 0.25, 0.5, 0.75, 0.2, 1.0)
    default_min_radius: float = 8.0
    default_max_grade: float = 0.35


class PlanCatalog:
    """Immutable query facade over `ballance/specs/plan_archetypes.json`."""

    def __init__(self, raw: dict[str, Any]) -> None:
        self._node_kinds: dict[str, NodeKindSpec] = {}
        for kind, entry in raw['node_kinds'].items():
            area = entry.get('default_area')
            self._node_kinds[kind] = NodeKindSpec(
                kind=kind,
                emits_piece=bool(entry.get('emits_piece', False)),
                role=entry.get('role'),
                default_area=(float(area[0]), float(area[1])) if area is not None else None,
                default_railings=entry.get('default_railings'),
                default_ball=entry.get('default_ball'),
            )
        self.edge_roles: tuple[str, ...] = tuple(raw['edge_roles'])
        self._edge_kinds: dict[str, EdgeKindSpec] = {
            kind: EdgeKindSpec(
                kind=kind,
                allowed_roles=frozenset(entry['allowed_roles']),
                category=str(entry['category']),
            )
            for kind, entry in raw['edge_kinds'].items()
        }
        self._branch_archetypes: dict[str, dict[str, Any]] = {
            name: copy.deepcopy(entry.get('defaults', {}))
            for name, entry in raw['branch_archetypes'].items()
        }
        rp = raw['router_profile']
        self.router_profile = RouterProfile(
            grid_step=float(rp['grid_step']),
            vertical_step=float(rp['vertical_step']),
            max_expansions=int(rp['max_expansions']),
            max_local_undos=int(rp['max_local_undos']),
            turn_penalty=float(rp['turn_penalty']),
            vertical_heuristic_weight=float(rp['vertical_heuristic_weight']),
            detour_window=float(rp['detour_window']),
            close_window=float(rp['close_window']),
            handle_scales=tuple(float(v) for v in rp['handle_scales']),
            default_min_radius=float(rp['default_min_radius']),
            default_max_grade=float(rp['default_max_grade']),
        )

    @property
    def node_kinds(self) -> tuple[str, ...]:
        return tuple(self._node_kinds.keys())

    @property
    def edge_kinds(self) -> tuple[str, ...]:
        return tuple(self._edge_kinds.keys())

    def require_node_kind(self, kind: str) -> NodeKindSpec:
        spec = self._node_kinds.get(kind)
        if spec is None:
            raise ValueError(f'unknown plan node kind {kind!r}')
        return spec

    def require_edge_kind(self, kind: str) -> EdgeKindSpec:
        spec = self._edge_kinds.get(kind)
        if spec is None:
            raise ValueError(f'unknown plan edge kind {kind!r}')
        return spec

    def branch_defaults(self, archetype: str) -> dict[str, Any]:
        if archetype not in self._branch_archetypes:
            raise ValueError(f'unknown branch archetype {archetype!r}')
        return copy.deepcopy(self._branch_archetypes[archetype])

    @property
    def branch_archetype_names(self) -> tuple[str, ...]:
        return tuple(self._branch_archetypes.keys())


PLAN_CATALOG = PlanCatalog(load_spec('plan_archetypes'))
