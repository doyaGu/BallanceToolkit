"""A route laid out on the floors' grid: the track, sector by sector.

The Layout walks the route's pieces (ballance.route.pieces lays each one),
keeping where the track is (Track), and gathers what the level holds: each
sector's floors (one grid for each part off the others' grid), the funnels,
pads and roads off the grid, the rails, the elements and modules, the
checkpoints and the balloon, and the points along the middle of the track.
"""

from __future__ import annotations

from dataclasses import dataclass, field

from ..core.geometry import HEADINGS, Heading, Point, across, at, back_of, turn_of
from ..core.obj import Mesh
from ..game.measures import (
    BALLOON_BELOW_ROAD,
    BALLOON_REACH,
    CHECKPOINT_GAP,
    CHECKPOINT_OPENING,
    FUNNEL,
    ROAD_ABOVE_MARKER,
    START_GAP,
    START_OPENING,
    SWITCH_RAIL_ABOVE,
)
from ..kit.floors import NARROW, RISE, Floors
from ..kit.pieces import funnel
from ..kit.rails import Rails, Ring
from .pieces import lay_piece
from .templates import expand
from .identity import Origin
from .ports import Port
from .modules import MODULE_FLOORS


@dataclass
class Track:
    """Where the track is: its point and heading, the height of the floor's
    inside there (a narrow road's V bottom), the width of the road, what the
    last piece left the track on (road, wide, area, turn, trafo, rail,
    module), and the rail being laid."""

    p: Point
    d: Heading
    h: float
    width: float = NARROW
    floor: str = 'road'
    run: list[Ring] | None = None
    trough: float = 0.0  # the length of the trough it is in
    railed: float = 0.0  # how long a road the railings of the rail it is on reach onto
    off_floor: bool = False  # the fall it is in is off a log's or a trough's end
    # branches to lay from the last piece: point, heading, height, grid,
    # branch, and what the branch starts from ("area" or "node")
    forks: list[tuple] = field(default_factory=list)
    step: int | None = None  # the last Part laid on it
    free_port: Port | None = None
    slope: float | None = None
    element_floors: Floors | None = None
    deck: int | None = None


@dataclass
class Sector:
    """What one sector builds: its floors, one grid each; the pieces off the
    grid, as (function, (x, z), arguments...) for ballance.kit.pieces; its
    rails; and its railings, each the points (x, rim, z) its top runs over
    (ballance.kit.railings)."""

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
        """A new grid of floors, corner at origin."""
        floors = Floors(origin=origin)
        self.floors.append(floors)
        return floors


@dataclass
class Part:
    """What one piece of the route laid, or a sector's start or end: its
    step along the route, its sector, what it is, and the floors (each a
    grid's piece), pieces off the grid, cut floors, elements, modules, rail
    segments and railings it made, and the pads and balloon (kind, place,
    turn)."""

    step: int
    sector: int
    what: str  # the piece's kind ("road", "rail"...), or "start" or "end"
    index: int = 0  # the piece's number in its sector, from 1
    branch: int = 0  # in a branch off piece index, its number there, from 1
    after: int | None = None  # the step of the part it goes on from
    joins: int | None = None  # the step of the area a branch comes back to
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
    # where it left the track: point, height of the floor's inside, heading
    end: tuple[Point, float, Heading] | None = None
    origin: Origin | None = None
    mechanism_entries: dict = field(default_factory=dict)
    deck: int | None = None


_NON_KIND_KEYS = frozenset(
    {
        'id',
        'deck',
        'name',
        'exit',
        'branches',
        'elements',
        'blocks',
        'railings',
        'rise',
        'role',
        'end_mode',
    }
)


def _piece_kind(piece: dict) -> str:
    if 'module' in piece:
        return piece['module']
    for key in piece:
        if key not in _NON_KIND_KEYS:
            return key
    return next(key for key in piece if key != 'id')


class Layout:
    """A route laid out."""

    def __init__(self, route: dict) -> None:
        from .placement import validate

        self.placements = validate(route.get('placements', {}))
        self.entry_poses, self.edit_ports, self.open_connections = {}, {}, []
        self.mechanism_settings = route.get('mechanisms', {})
        start = route.get('start', {})
        self.start: Point = (float(start.get('x', 0.0)), float(start.get('z', 0.0)))
        self.heading: Heading = HEADINGS[start.get('heading', '-x')]
        self.marker_y = -ROAD_ABOVE_MARKER  # the start's road edges are at 0
        self.sectors: list[Sector] = []
        self.housings: list[tuple[int, list[float]]] = []  # fans' (sector, position)
        self.elements: list[tuple[str, int, list[float]]] = []  # kind, sector, position
        self.modules: list[tuple[str, int, list[float], float]] = []  # and their turns
        # where the floors cut for a module kind stand: kind, sector, place, turn
        self.module_floors: list[tuple[str, int, list[float], float]] = []
        self.pillars: list[list[float]] = []
        self.checkpoints: list[tuple[list[float], Heading]] = []
        self.balloon: tuple[list[float], Heading] | None = None
        self.trafos: set[str] = set()
        self.last_ball = 'Wood'  # the ball the track hands the player last
        # each sector's start: the ball the player has there, and the index of
        # its first point
        self.sector_starts: list[dict] = []
        self.points: list[list[float]] = [list(self.start)]
        self.warnings: list[str] = []
        self.floors: Floors | None = None  # the grid the track is on
        self.parts: list[Part] = []  # what each piece laid, in turn
        self.connections = []
        self.transitions = []
        self.scenery_bindings = []
        self.platforms = []
        self.polygon_nodes = {}
        self.rooms = []
        self.native_element_names = {}
        self.native_stopper_names = {}
        self.main_segments: list[dict] = []
        self.branch_records: list[dict] = []
        self.node_sectors: dict[str, int] = {}
        self.has_phase2a_routes: bool = False
        self.has_phase2b_vertical: bool = False
        self.vertical_corridors: list[dict] = []
        self.auto_passages: list[dict] = []
        self.scoped_grid_exemptions: set[tuple[int, int]] = set()
        self._fan_hovers: dict[int, list[float]] = {}
        self._claimed: dict[str, int] = {}
        # named areas, for branches to come back to: grid, height, step, the
        # sides no track leaves by (each its middle and the way out), and the
        # index of its first point; a switch's grid is None, its one side the
        # block beyond its target
        self.nodes: dict[
            str, tuple[Floors | None, float, int, list[tuple[Point, Heading]], int]
        ] = {}
        self.switches: list[str] = []  # the switches' names
        self._waiting: dict[str, list[tuple]] = {}  # branches to areas not yet laid
        self._named: dict[str, tuple] = {}  # areas named by the piece being laid
        self._lay(expand(route))
        if set(self.placements) - self.entry_poses.keys():
            raise ValueError(
                'placements reference missing route elements: '
                + str(sorted(set(self.placements) - self.entry_poses.keys()))
            )
        from .mechanism_placement import prepare

        prepare(self)
        from .passages import compile_passages

        self.passages = compile_passages(
            list(route.get('passages', [])) + list(self.auto_passages), self
        )
        # Module columns have their own placement, so a shaft can move
        # without moving the playable housing and its physics together.
        self.supports = [
            (floor.name, sector, list(position), turn)
            for kind, sector, position, turn in self.module_floors
            for floor in MODULE_FLOORS[kind]
            if floor.support
        ]

    def _lay(self, sectors: list[list[dict]]) -> None:
        if not sectors:
            raise ValueError('route must contain at least one sector')
        d = self.heading
        marker = self.start
        edge = self.marker_y + ROAD_ABOVE_MARKER
        for index, pieces in enumerate(sectors, start=1):
            opening, gap = (
                (START_OPENING, START_GAP) if index == 1 else (CHECKPOINT_OPENING, CHECKPOINT_GAP)
            )
            p = at(marker, d, opening + FUNNEL)
            sector = Sector()
            self.sectors.append(sector)
            self.sector_starts.append({'ball': self.last_ball, 'point': len(self.points) - 1})
            self.floors = sector.grid(p)
            sector.extras.append((funnel, at(marker, d, opening), d, edge, gap))
            self.open(self.floors, p, d)
            self.points.append(list(p))
            track = Track(p, d, edge - RISE)
            start = self._claim(index, 'start', sector, track)
            if index == 1:
                start.marks.append(
                    ('Floor_Start', [marker[0], self.marker_y, marker[1]], turn_of(d))
                )
            for number, piece in enumerate(pieces, start=1):
                start_p, start_h, start_d, start_w = track.p, track.h, track.d, track.width
                ball_in = self.last_ball
                try:
                    lay_piece(self, index, sector, piece, track)
                except ValueError as error:
                    raise ValueError(
                        f'sector {index}, piece {number} '
                        f'[{piece.origin.entity_id} at {piece.origin.pointer}]: {error}'
                    ) from error
                what = _piece_kind(piece)
                claimed = self._claim(index, what, sector, track)
                claimed.index, claimed.origin = number, piece.origin
                claimed.deck = track.deck
                self.main_segments.append(
                    {
                        'sector': index,
                        'index': number,
                        'step': claimed.step,
                        'what': what,
                        'entity_id': piece.origin.entity_id,
                        'name': piece.get('name'),
                        'deck': track.deck,
                        'start_pos': [start_p[0], start_h + RISE, start_p[1]],
                        'end_pos': [track.p[0], track.h + RISE, track.p[1]],
                        'start_heading': [start_d[0], start_d[1]],
                        'end_heading': [track.d[0], track.d[1]],
                        'width': max(float(start_w), float(track.width)),
                        'ball_in': ball_in,
                        'ball_out': self.last_ball,
                    }
                )
                self._branch(index, sector, track, number)
            if self._waiting:
                names = ', '.join(sorted(self._waiting))
                raise ValueError(f'sector {index} has branches to no area of its own named {names}')
            for name, entries in self.polygon_nodes.items():
                unused = [
                    key
                    for key, value in entries.items()
                    if value['sector'] == index and not value['used']
                ]
                if unused:
                    raise ValueError(f'platform {name} has unconnected ports: {unused}')
            for name in self.switches:
                if self.nodes[name][3]:
                    raise ValueError(f'no branch brings a stone ball to the switch {name}')
            if track.width != NARROW or track.run is not None:
                raise ValueError(f'sector {index} must end on a narrow road')
            from .freeform import prepare_grid

            prepare_grid(self, sector, track)
            p, d = track.p, track.d
            edge = track.h + RISE
            self.open(self.floors, p, d)
            last = index == len(sectors)
            # the last road flattens under the balloon's planks, its end walled
            sector.extras.append(
                (funnel, at(p, d, FUNNEL), back_of(d), edge, None if last else CHECKPOINT_GAP, last)
            )
            end = self._claim(index, 'end', sector, track)
            if last:
                where = at(p, d, FUNNEL + BALLOON_REACH)
                self.balloon = ([where[0], edge - BALLOON_BELOW_ROAD, where[1]], d)
                self.points.append(list(where))
                end.marks.append(('PE_Balloon', self.balloon[0], turn_of(d) + 180))
            else:
                marker = at(p, d, FUNNEL + CHECKPOINT_OPENING)
                self.checkpoints.append(([marker[0], edge - ROAD_ABOVE_MARKER, marker[1]], d))
                self.points.append(list(marker))
                end.marks.append(('Floor_Checkpoint', self.checkpoints[-1][0], turn_of(d)))

    def _claim(self, sector_index: int, what: str, sector: Sector, track: Track) -> Part:
        """A Part with what was laid since the last was claimed."""
        part = Part(
            len(self.parts), sector_index, what, end=(track.p, track.h, track.d), after=track.step
        )
        track.step = part.step
        self.parts.append(part)
        seen = self._claimed
        for name in ('elements', 'modules', 'module_floors', 'pillars'):
            items = getattr(self, name)
            getattr(part, name).extend(items[seen.get(name, 0) :])
            seen[name] = len(items)
        for name in ('extras', 'wall_extras', 'stopper_extras', 'railings'):
            key = f'{name}{id(sector)}'
            items = getattr(sector, name)
            getattr(part, name).extend(items[seen.get(key, 0) :])
            seen[key] = len(items)
        for grid in sector.floors:
            key = f'grid{id(grid)}'
            part.floors.extend((grid, piece) for piece in grid.pieces[seen.get(key, 0) :])
            seen[key] = len(grid.pieces)
        for run in sector.rails.runs + ([track.run] if track.run else []):
            for a, b in zip(run, run[1:]):
                key = f'ring{id(b)}'
                if key not in seen:
                    part.segments.append((a, b))
                    seen[key] = 1
        return part

    def name_node(
        self, name: str, floors: Floors, h: float, sides: list[tuple[Point, Heading]]
    ) -> None:
        """Names the area being laid, whose free sides a branch may come
        back to."""
        if name in self.nodes or name in self._named:
            raise ValueError(f'two areas are named {name}')
        self._named[name] = (floors, h, sides, len(self.points))

    def name_switch(self, name: str, h: float, land: Point, out: Heading) -> None:
        """Names the switch being laid (the track's height h at it), whose
        target a branch's rail brings a stone ball to, ending over the block
        beyond it, at land, heading back from out."""
        if name in self.nodes or name in self._named:
            raise ValueError(f'two areas are named {name}')
        self._named[name] = (None, h, [(land, out)], len(self.points))
        self.switches.append(name)

    def _branch(self, sector_index: int, sector: Sector, track: Track, number: int) -> None:
        """Lays the branches the piece just laid left, and those waiting for
        an area it named."""
        for name, (floors, h, sides, first) in self._named.items():
            self.nodes[name] = (floors, h, track.step, sides, first)
            self.node_sectors[name] = sector_index
        self._named.clear()
        forks, track.forks = track.forks, []
        waiting = []
        for fork in forks:
            target = fork[4].get('to')
            if target and target not in self.nodes:
                waiting.append((target, fork))
            else:
                self._lay_branch(sector_index, sector, number, fork, track.step)
        for target, fork in waiting:
            # a branch the ball takes leaves by the point the piece is left by
            self._waiting.setdefault(target, []).append(
                (
                    sector_index,
                    sector,
                    number,
                    fork,
                    track.step,
                    len(self.points) - fork[6]['main_tail']
                    if len(fork) > 6 and fork[4].get('take')
                    else len(self.points) - 1,
                )
            )
        for name in [name for name in self._waiting if name in self.nodes]:
            for waiting in self._waiting.pop(name):
                self._lay_branch(*waiting)

    def _lay_branch(
        self,
        sector_index: int,
        sector: Sector,
        number: int,
        fork: tuple,
        node: int,
        leave: int | None = None,
    ) -> None:
        """A branch off piece number (step node): its pieces from the side
        it leaves, on the area's grid.  A branch the ball goes down ("visit":
        true) and back up has its points in the route before the area's way
        out; another's are left out, and the ball it would turn the ball into.
        A branch to an area ("to": NAME) ends at the middle of one of its
        free sides, heading into it, at its height, and opens to it there.
        The ball takes such a branch ("take": true) instead of the track
        from the area it leaves (whose point there is leave) to that one: the
        branch's points stand for the track's, and the ball it ends as goes
        on (the track between changes none).

        Phase 2A first-class roles ("alt_main", "optional", "decoy_deadend",
        "decoy_trap", "decoy_loopback", "decoy_gate") and explicit "end_mode"
        record 3D branch geometry and route-state contracts for routes_witness.json
        while keeping legacy branches backward compatible."""
        p, d, h, floors, branch, floor = fork[:6]
        attachment = fork[6] if len(fork) > 6 else None
        route, target, visit = branch.get('route'), branch.get('to'), branch.get('visit', False)
        take = branch.get('take', False)
        role = branch.get('role')
        end_mode = branch.get('end_mode')
        branch_id = str(branch.get('id') or f's{sector_index}_p{number}_b{len(self.branch_records) + 1}')

        valid_roles = (
            'alt_main',
            'optional',
            'decoy_deadend',
            'decoy_trap',
            'decoy_loopback',
            'decoy_gate',
        )
        valid_end_modes = ('rejoin', 'return', 'deadend', 'trap', 'loopback', 'gate')
        if role is not None and role not in valid_roles:
            raise ValueError(f'branch {branch_id!r}: unknown role {role!r}; expected one of {valid_roles}')
        if end_mode is not None and end_mode not in valid_end_modes:
            raise ValueError(
                f'branch {branch_id!r}: unknown end_mode {end_mode!r}; expected one of {valid_end_modes}'
            )
        if role is not None or end_mode is not None:
            self.has_phase2a_routes = True
            if end_mode is None:
                if role == 'alt_main':
                    end_mode = 'rejoin'
                elif role == 'decoy_deadend':
                    end_mode = 'deadend'
                elif role == 'decoy_trap':
                    end_mode = 'trap'
                elif role == 'decoy_loopback':
                    end_mode = 'loopback'
                elif role == 'decoy_gate':
                    end_mode = 'rejoin' if target else 'gate'
                else:
                    end_mode = 'rejoin' if target else ('return' if visit else 'deadend')

            # Phase 2A boundary: forbid cross-sector walkable loopback / rejoin.
            if target is not None:
                target_sector = self.node_sectors.get(target)
                if target_sector is not None and target_sector != sector_index:
                    raise ValueError(
                        f'Phase 2A forbids cross-sector walkable branch {branch_id!r} ({role}): '
                        f'sector {sector_index} -> {target!r} (sector {target_sector})'
                    )
            if role == 'alt_main':
                if not target:
                    raise ValueError(f'alt_main branch {branch_id!r} must specify intra-sector rejoin "to"')
                if visit or take:
                    raise ValueError(f'alt_main branch {branch_id!r} runs in parallel with main (omit visit/take)')
            elif role == 'decoy_deadend':
                if target:
                    raise ValueError(f'decoy_deadend branch {branch_id!r} must not reconnect via "to"')
                if end_mode not in ('deadend', 'return'):
                    raise ValueError(f'decoy_deadend branch {branch_id!r} requires end_mode deadend or return')
            elif role == 'decoy_trap':
                if target:
                    raise ValueError(f'decoy_trap branch {branch_id!r} must not reconnect via "to"')
                trap_mode = branch.get('trap_mode', 'death')
                if trap_mode not in ('death', 'stuck'):
                    raise ValueError(f'decoy_trap branch {branch_id!r}: trap_mode must be "death" or "stuck"')
                if trap_mode == 'stuck' and not branch.get('recovery_strategy'):
                    raise ValueError(
                        f'decoy_trap branch {branch_id!r} (stuck) requires explicit "recovery_strategy"'
                    )
            elif role == 'decoy_loopback':
                landing = branch.get('landing')
                if landing is not None:
                    if not isinstance(landing, dict):
                        raise ValueError(f'decoy_loopback branch {branch_id!r}: landing must be an object')
                    lsec = landing.get('sector', sector_index)
                    if int(lsec) != sector_index:
                        raise ValueError(
                            f'Phase 2A forbids cross-sector walkable decoy_loopback {branch_id!r}: '
                            f'sector {sector_index} -> sector {lsec}'
                        )
                elif target is None:
                    raise ValueError(
                        f'decoy_loopback branch {branch_id!r} requires intra-sector "landing" or "to"'
                    )
            elif role == 'decoy_gate':
                gate = branch.get('gate')
                if not isinstance(gate, dict) or gate.get('kind') not in ('ball_kind', 'latch'):
                    raise ValueError(
                        f'decoy_gate branch {branch_id!r} requires "gate" with kind "ball_kind" or "latch"'
                    )
                if gate['kind'] == 'ball_kind':
                    if not gate.get('blocked_ball') or not gate.get('allowed_ball'):
                        raise ValueError(
                            f'decoy_gate branch {branch_id!r}: ball_kind gate requires blocked_ball and allowed_ball'
                        )
                    if gate['blocked_ball'] == gate['allowed_ball']:
                        raise ValueError(
                            f'decoy_gate branch {branch_id!r}: blocked_ball and allowed_ball must differ'
                        )
                elif not gate.get('required_latch'):
                    raise ValueError(f'decoy_gate branch {branch_id!r}: latch gate requires required_latch')

        if not route:
            raise ValueError('a branch has a route of pieces')
        if visit and target:
            raise ValueError(
                'the ball goes down a branch and back, or the branch comes back '
                'to an area by itself, not both'
            )
        if take and (not target or leave is None):
            raise ValueError('the ball takes a branch to an area laid after the one it leaves')
        if branch.get('push') and (target not in self.switches or visit or take):
            raise ValueError(
                'a stone ball is pushed down a branch to a switch, which the ball '
                'neither visits nor takes'
            )
        main_floors, ball = self.floors, self.last_ball
        resume = None
        if visit and attachment:
            count = attachment['main_tail']
            resume = self.points[-count:]
            del self.points[-count:]
        way_out = self.points.pop() if visit and not attachment else None
        mark = len(self.points)
        if (visit or take) and attachment:
            self.points.extend(attachment['approach'])
        self.floors = floors
        t = Track(p, d, h, floor=floor, step=node, deck=branch.get('deck'))
        if attachment:
            t.free_port = attachment['port']
            t.width = t.free_port.section.width
        self.points.append(list(p))
        entry_pos_3d = [p[0], h + RISE, p[1]]
        branch_pieces: list[dict] = []
        fan_hover = self._fan_hovers.get(id(branch))
        branch_waypoints_3d: list[list[float]] = (
            [list(fan_hover), list(entry_pos_3d)]
            if fan_hover is not None
            else [list(entry_pos_3d)]
        )
        for k, piece in enumerate(route, start=1):
            sp, sh, sd, sw = t.p, t.h, t.d, t.width
            p_ball_in = self.last_ball
            try:
                lay_piece(self, sector_index, sector, piece, t)
            except ValueError as error:
                raise ValueError(
                    f'{piece.origin.entity_id} at {piece.origin.pointer}: {error}'
                ) from error
            what = _piece_kind(piece)
            part = self._claim(sector_index, what, sector, t)
            part.index, part.branch = number, k
            part.origin = piece.origin
            part.deck = t.deck
            ep3 = [t.p[0], t.h + RISE, t.p[1]]
            branch_pieces.append(
                {
                    'index': k,
                    'step': part.step,
                    'what': what,
                    'entity_id': piece.origin.entity_id,
                    'deck': t.deck,
                    'start_pos': [sp[0], sh + RISE, sp[1]],
                    'end_pos': ep3,
                    'start_heading': [sd[0], sd[1]],
                    'end_heading': [t.d[0], t.d[1]],
                    'width': max(float(sw), float(t.width)),
                    'ball_in': p_ball_in,
                    'ball_out': self.last_ball,
                }
            )
            branch_waypoints_3d.append(list(ep3))
            self._branch(sector_index, sector, t, number)

        branch_exit_ball = self.last_ball
        if target:
            self._join(target, t, sector, branch.get('to_port'))
            self.parts[t.step].joins = self.nodes[target][2]
        elif end_mode in ('trap', 'loopback'):
            if t.run is not None:
                sector.rails.runs.append(t.run)
                t.run = None
        elif end_mode in ('deadend', 'gate', 'return'):
            if t.run is not None or t.floor not in ('road', 'wide', 'area'):
                raise ValueError(
                    f'branch {branch_id!r} ({end_mode}) must end on a road, wide road, or area'
                )
        elif t.run is not None or t.floor not in ('road', 'wide', 'area'):
            raise ValueError('a branch that comes back to no area ends on a road or an area')

        self.branch_records.append(
            {
                'branch_id': branch_id,
                'role': role or ('legacy_visit' if visit else ('legacy_take' if take else 'legacy')),
                'end_mode': end_mode or ('rejoin' if target else ('return' if visit else 'deadend')),
                'sector': sector_index,
                'from_step': node,
                'from_piece_index': number,
                'to_node': target,
                'to_step': self.nodes[target][2] if target and target in self.nodes else None,
                'to_sector': self.node_sectors.get(target) if target else None,
                'entry_pos': entry_pos_3d,
                'entry_heading': [d[0], d[1]],
                'exit_pos': [t.p[0], t.h + RISE, t.p[1]],
                'exit_heading': [t.d[0], t.d[1]],
                'entry_ball': ball,
                'exit_ball': branch_exit_ball,
                'pieces': branch_pieces,
                'waypoints_3d': branch_waypoints_3d,
                'gate': branch.get('gate'),
                'trap_mode': branch.get('trap_mode'),
                'recovery_strategy': branch.get('recovery_strategy'),
                'landing': branch.get('landing'),
                'end_wall_offset': branch.get('end_wall_offset'),
                'deck': branch.get('deck'),
                'rise': branch.get('rise'),
                'fan_hover_3d': fan_hover,
                'expected_ball': branch.get('expected_ball'),
            }
        )

        if visit:
            if t.floor == 'area':
                self.points.pop()  # its far side is shut: the ball turns in its middle
            there = [point[:2] for point in self.points[mark:]]
            self.points += there[-2::-1] + (resume if resume is not None else [way_out])
        elif take:
            taken = self.points[mark:]
            del self.points[mark:]
            self.points[leave : self.nodes[target][4]] = taken
        else:
            del self.points[mark:]
            self.last_ball = ball
        self.floors = main_floors

    def _join(self, name: str, t: Track, sector: Sector, port_name=None) -> None:
        if name in self.polygon_nodes:
            from dataclasses import replace
            from . import ports

            selected = self.polygon_nodes[name].get(port_name)
            if selected is None or selected['used']:
                raise ValueError(f'branch to {name} needs an unused to_port')
            outward = selected['port']
            incoming = replace(
                outward,
                heading=back_of(outward.heading),
                slope=-outward.slope if outward.slope is not None else None,
                section=replace(
                    outward.section,
                    bank=-outward.section.bank,
                    profile=tuple((-u, y) for u, y in reversed(outward.section.profile)),
                ),
            )
            self.connections.append(ports.connect(ports.incoming(self, t), incoming))
            if t.run is not None:
                sector.rails.runs.append(t.run)
                t.run = None
            elif t.free_port is None:
                self.open(self.floors, t.p, t.d, t.width)
            selected['used'] = True
            self.points.extend(selected['approach'][-2::-1])
            return
        if port_name is not None:
            raise ValueError('to_port is only valid for a named polygon platform')
        from .freeform import prepare_grid

        prepare_grid(self, sector, t)
        floors, h, _, sides, _ = self.nodes[name]
        for side in sides:
            q, out = side
            if abs(q[0] - t.p[0]) < 1e-6 and abs(q[1] - t.p[1]) < 1e-6 and out == back_of(t.d):
                break
        else:
            raise ValueError(
                f'a branch to {name} ends at ({t.p[0]:g}, {t.p[1]:g}) heading '
                f'{t.d}, not at the middle of a free side heading into it'
            )
        if floors is None:
            # a switch's target: the rail comes down to the block beyond it,
            # its middle over the block's top
            if t.run is None:
                raise ValueError(f'a branch comes to the switch {name} by rail')
            end = h + RISE + SWITCH_RAIL_ABOVE
            if t.run[-1].y < end - 1e-6:
                raise ValueError(
                    f'a branch to the switch {name} comes to it {end - t.run[-1].y:g} too low'
                )
            sides.remove(side)
            t.run[-1].y = end
            sector.rails.runs.append(t.run)
            t.run = None
            return
        if abs(t.h - h) > 1e-6:
            raise ValueError(f'a branch to {name} comes to it {t.h - h:+g} off its height')
        sides.remove(side)
        if t.run is not None:
            self.dock(floors, q, t.d)
            sector.rails.runs.append(t.run)
            t.run = None
        else:
            self.open(floors, q, t.d, t.width)
            self.open(self.floors, q, t.d, t.width)

    def plan(self) -> str:
        """Where each piece leaves the track, as a table: its sector and
        number (N.K for a branch's piece K off piece N), kind, point, height
        (of the floor's inside) and heading."""
        names = {d: name for name, d in HEADINGS.items()}
        lines = ['sector piece kind              x        z   height heading']
        for part in self.parts:
            (x, z), h, d = part.end
            index = f'{part.index}.{part.branch}' if part.branch else part.index or ''
            lines.append(
                f'{part.sector:>6} {index:>5} {part.what:<10} {x:8.2f} '
                f'{z:8.2f} {h:8.2f} {names.get(d, f"{turn_of(d):.1f}deg")}'
            )
        return '\n'.join(lines) + '\n'

    def source_map(self) -> dict:
        """Route entities and actual laid-out adjacency, independent of NMO names.

        Sector start/end IDs remain positional until sectors have authored IDs.
        Meshes are still batched per sector; this map does not claim face ownership.
        """
        ids = {
            p.step: p.origin.entity_id if p.origin else f'sector/{p.sector}/{p.what}'
            for p in self.parts
        }
        return {
            'schema_version': 1,
            'source': 'route.json',
            'entities': [
                {
                    'id': ids[p.step],
                    'kind': p.what,
                    'sector': p.sector,
                    'source': p.origin.data() if p.origin else None,
                    'after': ids.get(p.after),
                    'joins': ids.get(p.joins),
                    'entry': self.entry_poses.get(ids[p.step]),
                    'ports': self.edit_ports.get(ids[p.step]),
                    'end': {'position': [p.end[0][0], p.end[1], p.end[0][1]], 'heading': p.end[2]},
                }
                for p in self.parts
            ],
        }

    def connection_report(self) -> dict:
        return {
            'schema_version': 1,
            'datum': 'route V bottom; rail centres are ABOVE_V higher',
            'scope': 'Free paths, polygon mouths and standard native entry adapters. '
            'Native module interiors, beam overlaps and ballistic transfers retain measured rules. '
            'Checks require position, horizontal heading and section '
            'continuity. Endpoint-generated exits also require matching known slopes; '
            'legacy joints allow slope changes. Endpoint curves certify horizontal '
            'radius and grade, not obstacle avoidance.',
            'connections': [c.data() for c in self.connections],
            'transitions': self.transitions,
            'platforms': self.platforms,
            'open_connections': self.open_connections,
        }

    def warn(self, message: str) -> None:
        self.warnings.append(message)

    @staticmethod
    def open(floors: Floors, p: Point, d: Heading, width: float = NARROW) -> None:
        """Leaves a road's end at p open (a narrow one's unless width says),
        for a piece off the grid to go on from."""
        floors.open_edge(*across(p, d, width))

    @staticmethod
    def dock(floors: Floors, p: Point, d: Heading) -> None:
        """Opens the floor at p to a rail."""
        floors.dock(*across(p, d, NARROW))

    def bounds(self) -> tuple[float, float, float, float]:
        xs = [point[0] for point in self.points]
        zs = [point[1] for point in self.points]
        for _, _, pos in self.elements:
            xs.append(pos[0])
            zs.append(pos[2])
        for pos in self.pillars:
            xs.append(pos[0])
            zs.append(pos[2])
        return min(xs), max(xs), min(zs), max(zs)

    def min_y(self) -> float:
        ys = [self.marker_y]
        for marker, _ in self.checkpoints:
            ys.append(marker[1])
        if self.balloon is not None:
            ys.append(self.balloon[0][1])
        for _, _, pos in self.elements:
            ys.append(pos[1])
        for _, _, pos, _ in self.modules:
            ys.append(pos[1])
        for part in self.parts:
            if part.end is not None:
                ys.append(part.end[1])
            for _, piece in part.floors:
                ys.append(min(piece.y0, piece.y1))
        return min(ys)
