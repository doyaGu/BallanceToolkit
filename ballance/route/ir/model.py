"""Core mutable layout data models: `Track`, `Sector`, and `Part`.

Living in `route.ir.model` decouples piece adapters from `route.layout`'s
compilation engine, eliminating circular imports between layout and adapters.
"""

from __future__ import annotations

from dataclasses import dataclass, field

from ...core.geometry import Heading, Point
from ...core.obj import Mesh
from ...kit.floors import NARROW, Floors
from ...kit.rails import Rails, Ring
from .identity import Origin
from .ports import Port


@dataclass
class Track:
    """Cursor tracking the current head of a laid-out route or branch."""

    p: Point
    d: Heading
    h: float
    width: float = NARROW
    floor: str = 'road'
    run: list[Ring] | None = None
    trough: float = 0.0
    railed: float = 0.0
    off_floor: bool = False
    forks: list[tuple] = field(default_factory=list)
    step: int | None = None
    free_port: Port | None = None
    slope: float | None = None
    element_floors: Floors | None = None
    deck: int | None = None


@dataclass
class Sector:
    """Collected geometry and emitted mesh files for one level sector."""

    floors: list[Floors] = field(default_factory=list)
    extras: list[tuple] = field(default_factory=list)
    wall_extras: list[tuple] = field(default_factory=list)
    stopper_extras: list[tuple] = field(default_factory=list)
    rails: Rails = field(default_factory=Rails)
    decoration: Mesh = field(default_factory=Mesh)
    railings: list[list[tuple[float, float, float]]] = field(default_factory=list)
    floor_files: list[str] = field(default_factory=list)
    block_files: list[str] = field(default_factory=list)
    stopper_files: list[str] = field(default_factory=list)
    stopper_chunk_owners: dict[str, list[str]] = field(default_factory=dict)
    rail_files: list[str] = field(default_factory=list)
    railing_files: list[str] = field(default_factory=list)
    rib_files: list[str] = field(default_factory=list)

    def grid(self, origin: Point) -> Floors:
        """Create and register a new floor grid anchored at `origin`."""
        floors = Floors(origin=origin)
        self.floors.append(floors)
        return floors


@dataclass
class Part:
    """Recorded geometry, mechanisms, and provenance produced by one route step."""

    step: int
    sector: int
    what: str
    index: int = 0
    branch: int = 0
    after: int | None = None
    joins: int | None = None
    floors: list[tuple[Floors, object]] = field(default_factory=list)
    extras: list[tuple] = field(default_factory=list)
    wall_extras: list[tuple] = field(default_factory=list)
    stopper_extras: list[tuple] = field(default_factory=list)
    module_floors: list[tuple] = field(default_factory=list)
    elements: list[tuple] = field(default_factory=list)
    modules: list[tuple] = field(default_factory=list)
    pillars: list[list[float]] = field(default_factory=list)
    segments: list[tuple[Ring, Ring]] = field(default_factory=list)
    railings: list[list[tuple[float, float, float]]] = field(default_factory=list)
    marks: list[tuple[str, list[float], float]] = field(default_factory=list)
    end: tuple[Point, float, Heading] | None = None
    origin: Origin | None = None
    mechanism_entries: dict = field(default_factory=dict)
    deck: int | None = None
