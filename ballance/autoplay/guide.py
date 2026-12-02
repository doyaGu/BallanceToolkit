"""Which way the goal is, from anywhere on the ground, with any ball.

The Ways of a level are what a ball may do on its ground, as a guess from
the ground's shape and what a ball is: roll to the ground beside it
(search), fly from an edge as a thrown thing flies, the further the more it
falls and with nothing standing in between (flights, from the gravity and
the speeds measured in the game), rise
on a fan as paper, and change at a trafo.  A Guide holds, for a goal, what
it costs from every node with each ball to get there, and the node to go to
next.  Every step has a kind (a roll on open ground, at an edge or along
something narrow; a climb; a fall; a flight by the speed it needs and how far
it falls; a lift; a push, where a part of a mechanism that moves stands in
the way, by the part's kind, and a ride on one; a break crossed somehow, by
the part that moves near it).

Nothing here says the ball can do any of it.  What it tries and fails at is
blamed: the steps ahead of where it failed cost more from then on, for that
ball, and the costs are worked out again, so the guess turns to other ways as
this one keeps failing.  And the kind of step it failed at is counted in a
Book, with the steps it got past: a kind that keeps failing costs more
everywhere, at once, and in the levels after.  A wrong guess costs tries,
never a wrong answer.
Where the ways don't join the start to the goal at all, the nearest ground
across the break is taken to be reachable somehow, at a price (unknown):
the guide always has a way to try.

The costs are worked out from the goal back, and only about as far as where
the ball set out (start_from): further off, a place has no way known.  They
are worked out again at most every SETTLE_TRIES tries of the search (it
tells its tries); till then the blame waits.
"""

from __future__ import annotations

import copy
import heapq
import math
from collections import defaultdict, deque
from collections.abc import Iterator
from dataclasses import dataclass

import numpy as np

from .book import Book
from .modules import SWITCH_BRIDGE, FanField
from .search import CLIMB, Node, nearest, neighbours
from .space import SAME, room, tops
from .terrain import CELL, MERGE, SEAM, Terrain, bridge_seams as _bridge_seams, centre

Point3 = tuple[float, float, float]
BALLS = ('Wood', 'Stone', 'Paper')
_BALL_LEX = ('Paper', 'Stone', 'Wood')  # sorted(BALLS), preserves heap tie-break order
_BALL_TO_LEX = {'Paper': 0, 'Stone': 1, 'Wood': 2}
_CAME_ALL = (2, 1, 0)  # BALLS order ('Wood', 'Stone', 'Paper') in _BALL_LEX indices
_PAPER_LEX = 0
GEO_DISCOUNT = 0.88  # absorbs 8-connected grid factor (<=1.0824) and small corner cuts
GOAL_TRIGGER_RADIUS = 5.0  # checkpoint / balloon trigger margin for admissible B&B
GRAVITY = 0.018  # a frame, a frame: how the ball falls (measured)
EASY = 0.3  # units a frame: a speed the ball has anywhere
FASTEST = 0.75  # the most it is taken to fly off an edge at, by any ball
# and by each: flat out on level ground a wood or stone ball comes to about 0.55 a frame and
# paper to 0.45 (measured); a little more is left for a run down a slope to an edge
TOP_SPEED = {'Wood': 0.6, 'Stone': 0.6, 'Paper': 0.5}
DOUBT = 200.0  # losses taken before any is seen, a unit a frame a flight asks beyond TOP_SPEED
DOUBT_KNEE = 0.20  # smooth quadratic ramp over the first band above TOP_SPEED
SPEED_STEP = 20  # speed quantization bins per unit/frame (0.05 resolution)
RUN_DOWN = 0.35  # more than FASTEST a flight may need, where a run down to it gives the rest
FLIGHT_SPEED_MARGIN = 0.35  # default room for errors in the sampled edge and takeoff tangent
BALL_FLIGHT_MARGIN = {'Wood': 0.30, 'Stone': 0.05, 'Paper': 0.15}
RUN_UP = 25  # cells behind an edge looked along for ground falling to it, a run down to it
LAUNCH_SLOPE_CELLS = 2  # continuous rising cells right behind a rim to infer launch tangent
MAX_LAUNCH_SLOPE = 0.6  # cap on inferred upward takeoff slope
ROLLING = 5.0 / 7.0  # of what a ball loses in height, the part that is speed (a solid ball)
SAG = 1.0  # a ball this far under an edge as it comes to it still gets on
FLIGHT = 36  # cells: the furthest a flight is followed
RAYS = 16  # the directions flights are followed in
FLIGHT_COST = 6.0  # a flight, more than its length
OVERHEAD = 6.0  # ground this much higher than a flight's start is over it, not in its way
CLEAR = 0.5  # ground this much over a flight's curve is in its way
SPEED_COST = 80.0  # a unit a frame faster than EASY it needs
LEVEL = 1.0  # ground this near in height beside a node goes on from it
BEAM_COST = 4.0  # a step along a ridge, times its length: taken where nothing else goes
MOST_RISE = 1.4  # the most a roll climbs from one cell to the next
LIFT_REACH = 14  # cells: how far from a fan the ground it lifts the ball to may be
LIFT_RISE = 3.0  # a landing must be this much above the approach
LIFT_COST = 20.0
LIFT_COAST = 4.25  # the ball's centre can coast above the top of the air volume
SWITCH_COST = 15.0  # a trafo taken
TRAFO_REACH = 4.3  # the game tests the ball centre in three dimensions
TRAFO_TARGET = 1.6  # the tighter target used by the regular guide
UNKNOWN_COST = (40.0, 3.0, 6.0)  # a break crossed somehow: at least, a cell, a unit climbed
BREAKS = 24  # the most breaks crossed so
BY_PART = 12.0  # a break this near a part that moves is crossed by it
PUSH_COST = 10.0  # a step where a part that moves stands in the way
TALL_BLOCKER = 6.0  # height over the covered ground, beyond ordinary pushable obstacles
BLOCKED_LAUNCH_COST = 4000.0  # a tall body may need a heavier ball to move it
RUN_UP_REACH = 26  # cells on either side of a valley to look for crests
RUN_UP_DROP = 3.0  # a valley deep enough to give the ball speed
RUN_UP_RISE = 1.3  # how much higher the far crest may be
RUN_UP_LEVEL = 0.7  # the road beside a run-up must be at the same height
STONE_GRADE = 0.36  # beyond this, a stone ball needs a run-up
STONE_CLIMB_COST = 400.0
GRADE_CELLS = 4  # measure a slope over several cells to ignore local steps
GRADE_DIP = 0.15  # tolerate small changes from sampling rails and floors
MIN_GRADE = 0.24
MIN_UPHILL = 0.12
GRADE_ALIGN = 0.5  # cos(60 deg): apply sustained slope only to steps climbing into it
GRADE_LIMITS = {'Stone': 0.35, 'Wood': 0.55, 'Paper': math.inf}
GRADE_COST = 140.0  # prefer an easier route, but keep climbs with room for a run-up
BALL_UP = 2.0  # the ball's middle above the floor it rolls on
OFF_GROUND = (12, 3.0)  # cells a ball off the ground counts from a node within; a cell's cost
BLAME_STEPS = 4  # the steps ahead of a failure that are blamed for it
PLACE = (6.0, 4.0)  # a place tries are counted at: across, and up
PLACE_COST = 15.0  # cells a try lost at a place is worth, to a step into it
PLACE_TRUST = 1.0  # wins a place is given before any is seen
PLACE_DEAREST = 450.0  # the most a step into a place is made to cost
SETTLE_AT = 60.0  # blame enough to work the costs out again
SETTLE_TRIES = 160  # tries of the search between two workings out of the costs, at least
SETTLE_PART = 25  # and this part of the tries so far
WIDE = (1.3, 150.0)  # costs are worked out as far as the start's, times this and more
FALLS = (1, 2, 5, 10, 20, 40)  # the bands falls are told apart by
NOWHERE = 1e6  # the cost from where no way is known, before how far off the goal is


def part_kind(name: str) -> str:
    """The kind a part is of, from its name: without the placeholder before
    it and the number after it (the plates of a bridge are of one kind)."""
    return name.split(':')[-1].rstrip('0123456789_')


def _band(value: float, bands: tuple) -> float:
    """The first of bands a value is not over (the last, if over all)."""
    return next((b for b in bands if value <= b), bands[-1])


def _flight_allowed(ball: str, kind: tuple) -> bool:
    # The speed band already discounts speed the ground can supply on the way down.
    margin = BALL_FLIGHT_MARGIN.get(ball, FLIGHT_SPEED_MARGIN)
    return kind[0] != 'flight' or kind[1] <= TOP_SPEED[ball] + margin + 1e-9


def _flight_doubt(ball: str, speed: float, scale: float) -> float:
    """Smooth prior losses for flights exceeding nominal ball speed."""
    excess = max(0.0, speed - TOP_SPEED[ball])
    return scale * excess * min(1.0, excess / DOUBT_KNEE)


@dataclass(frozen=True, slots=True)
class Flight:
    speed: float  # horizontal speed at the edge


@dataclass(frozen=True, slots=True)
class Lift:
    x: float
    z: float
    height: float  # minimum centre height for leaving the air column
    ceiling: float


class Ways:
    """What a ball may do on a ground: to each node, the nodes it is come to
    from, at what cost and by which kind of step (back; lifts for paper
    alone), the ball a node changes it to (switch), and the nodes at the
    ground's edges (rim)."""

    def __init__(
        self, ground: Terrain, fans: list[FanField] = (), trafos: dict[str, Point3] | None = None,
        in_way: dict[Node, str] | None = None, on_top: dict[Node, str] | None = None,
        loose: list[tuple[str, Point3]] = (),
    ) -> None:
        """in_way and on_top: the nodes a part that moves stands in the way
        of, and those on one (space.ground_with), by the part's name; loose:
        those parts, kind and place."""
        self.ground, self.loose = ground, list(loose)
        self.momentum = False
        self.terrain_search = True
        self.omitted: frozenset[str] = frozenset()
        self.in_way, self.on_top = dict(in_way or {}), dict(on_top or {})
        self.dead: set[Node] = set()  # nodes on parts no longer there
        self.switch: dict[Node, str] = {}
        self.targets: dict[Node, str] = {}
        for name, at in (trafos or {}).items():
            kind = name.split('_')[2]
            for i in range(math.floor((at[0] - TRAFO_REACH) / CELL),
                           math.floor((at[0] + TRAFO_REACH) / CELL) + 1):
                for j in range(math.floor((at[2] - TRAFO_REACH) / CELL),
                               math.floor((at[2] + TRAFO_REACH) / CELL) + 1):
                    for k, h in enumerate(ground.layers.get((i, j), ())):
                        if math.dist((centre(i), h + BALL_UP, centre(j)), at) < TRAFO_REACH:
                            self.switch[(i, j, k)] = kind
                        if abs(h - at[1]) < 4.0 and math.hypot(
                            centre(i) - at[0], centre(j) - at[2]
                        ) < TRAFO_TARGET:
                            self.targets[(i, j, k)] = kind
        self.kinds: list[tuple] = []
        self._kinds: dict[tuple, int] = {}
        self.back: dict[Node, list[tuple[Node, float, int]]] = defaultdict(list)
        self.lifts: dict[Node, list[tuple[Node, float, int]]] = defaultdict(list)
        self.lift_conditions: dict[tuple[Node, Node], Lift] = {}
        layers = ground.layers
        self.grades = self._grades()
        self.width: dict[Node, int] = {}
        for (i, j), heights in layers.items():
            for k in range(len(heights)):
                self.width[(i, j, k)] = self._wide((i, j, k))
        for (i, j), heights in layers.items():
            for k, h in enumerate(heights):
                for step, cost in neighbours(ground, (i, j, k)):
                    rise = layers[step[:2]][step[2]] - h
                    if rise > MOST_RISE:
                        # where a ball can rest, a step it can take is a slope; a height this
                        # much over the cell beside is another floor (a rail's next turn, a ledge)
                        continue
                    node = (i, j, k)
                    self.back[step].append((node, *self._step(node, step, rise, cost)))
        self._seesaw_bridges()
        self.rim: set[Node] = set()
        self.flights: list[tuple[Node, Node]] = []
        self.flight_conditions: dict[tuple[Node, Node], Flight] = {}
        covered = {}
        for node, part in self.in_way.items():
            covered[part] = max(covered.get(part, -math.inf), self.place(node)[1])
        self.blockers = {
            part for node, part in self.on_top.items()
            if self.place(node)[1] - covered.get(part, math.inf) >= TALL_BLOCKER
        }
        for node, step, cost, speed, raw_speed, fall in self._flights():
            part = self.in_way.get(node) or self.on_top.get(node)
            if part in self.blockers:
                kind = self.kind(('blocked launch', part_kind(part)))
            else:
                kind = self.kind(('flight', math.ceil(speed * SPEED_STEP) / SPEED_STEP,
                                  _band(fall, FALLS)))
            self.back[step].append((node, cost, kind))
            self.flights.append((node, step))
            old = self.flight_conditions.get((node, step))
            if old is None or raw_speed < old.speed:
                self.flight_conditions[(node, step)] = Flight(raw_speed)
        for fan in fans:
            self._lift(fan)
        self._index: _WaysIndex | None = None

    def _graph_index(self) -> _WaysIndex:
        """Build and cache a dense integer-indexed view of the static Ways graph."""
        cached = self._index
        if cached is not None:
            return cached
        layers = self.ground.layers
        nodes_set: set[Node] = set()
        for (i, j), heights in layers.items():
            for k in range(len(heights)):
                nodes_set.add((i, j, k))
        nodes_set.update(self.back)
        nodes_set.update(self.lifts)
        nodes_set.update(self.switch)
        for source in (self.back, self.lifts):
            for edges in source.values():
                for prior, _, _ in edges:
                    nodes_set.add(prior)
        id_to_node = sorted(nodes_set)
        node_to_id = {node: nid for nid, node in enumerate(id_to_node)}
        v_count = len(id_to_node)
        switch_get = self.switch.get
        switch_bidx = [
            _BALL_TO_LEX[sw] if (sw := switch_get(node)) is not None else -1
            for node in id_to_node
        ]
        place = self.place
        places = [place(node) for node in id_to_node]
        px, py = PLACE
        floor = math.floor
        spots = [
            (floor(at[0] / px), floor(at[1] / py), floor(at[2] / px))
            for at in places
        ]
        dead = self.dead

        def pack_adj(edge_map) -> list[tuple[tuple[int, float, int, int], ...]]:
            adj: list[tuple[tuple[int, float, int, int], ...]] = [()] * v_count
            for node, edges in edge_map.items():
                if not edges:
                    continue
                packed = []
                for prior, length, kind in edges:
                    if prior not in dead:
                        pid = node_to_id[prior]
                        packed.append((pid, length, kind, switch_bidx[pid]))
                if packed:
                    adj[node_to_id[node]] = tuple(packed)
            return adj

        back_adj = pack_adj(self.back)
        has_lifts = bool(self.lifts)
        lift_adj = pack_adj(self.lifts) if has_lifts else [()] * v_count
        cached = _WaysIndex(
            id_to_node=id_to_node,
            node_to_id=node_to_id,
            switch_bidx=switch_bidx,
            places=places,
            spots=spots,
            back_adj=back_adj,
            lift_adj=lift_adj,
            has_lifts=has_lifts,
        )
        self._index = cached
        return cached

    def _wide(self, node: Node) -> int:
        """The kind of a roll onto a node: by how much ground is level round it."""
        layers, (i, j, k) = self.ground.layers, node
        h = layers[(i, j)][k]
        level = sum(
            any(abs(hh - h) <= LEVEL for hh in layers.get((i + di, j + dj), []))
            for di in (-1, 0, 1) for dj in (-1, 0, 1) if di or dj
        )
        if (i, j, h) in self.ground.rails:
            return self.kind(('roll', 'beam'))  # along a ridge: it holds only on the line
        return self.kind(('roll', 'open' if level == 8 else 'edge' if level >= 5 else 'narrow'))

    def _grades(self) -> dict[Node, list[tuple[float, float, float]]]:
        """Sustained uphill grades at each node by direction (ux, uz, grade).

        Keeping the ascent direction prevents diagonal staircases from hiding
        a steep ramp while avoiding penalising travel perpendicular to a slope.
        """
        layers, grades = self.ground.layers, {}
        directions = [
            (di, dj, di / math.hypot(di, dj), dj / math.hypot(di, dj),
             GRADE_CELLS * CELL * math.hypot(di, dj))
            for di in (-1, 0, 1) for dj in (-1, 0, 1) if di or dj
        ]
        for (i, j), heights in layers.items():
            for di, dj, ux, uz, length in directions:
                ends = layers.get((i + di * GRADE_CELLS, j + dj * GRADE_CELLS), ())
                for k, h in enumerate(heights):
                    if not any(end - h > MIN_GRADE * length for end in ends):
                        continue
                    before = h
                    for n in range(1, GRADE_CELLS + 1):
                        nearby = layers.get((i + di * n, j + dj * n), ())
                        if not nearby:
                            break
                        after = nearby[0] if len(nearby) == 1 else min(
                            nearby, key=lambda height: abs(height - before)
                        )
                        if not -GRADE_DIP <= after - before <= MOST_RISE:
                            break
                        before = after
                    else:
                        grade = (before - h) / length
                        if grade > MIN_GRADE:
                            grades.setdefault((i, j, k), []).append((ux, uz, grade))
        return grades

    def _step_grade(self, prior: Node, step: Node) -> float:
        """Steepest sustained uphill grade aligned with stepping from prior to step."""
        dx, dz = step[0] - prior[0], step[1] - prior[1]
        length = math.hypot(dx, dz)
        if length <= 0.0:
            return 0.0
        ux, uz = dx / length, dz / length
        best = 0.0
        for node in (prior, step):
            for gx, gz, grade in self.grades.get(node, ()):
                if ux * gx + uz * gz >= GRADE_ALIGN and grade > best:
                    best = grade
        return best

    def _step(self, prior: Node, step: Node, rise: float, cost: float) -> tuple[float, int]:
        """The cost and the kind of a step onto a node beside, rising so."""
        if step in self.in_way:
            return cost + PUSH_COST, self.kind(('push', part_kind(self.in_way[step])))
        if step in self.on_top:
            return cost, self.kind(('ride', part_kind(self.on_top[step])))
        if rise < -CLIMB:
            return cost, self.kind(('fall', _band(-rise, FALLS)))
        kind = self.kind(('climb', min(3, math.ceil(rise)))) if rise > CLIMB else self.width[step]
        if self.kinds[kind] == ('roll', 'beam'):
            cost *= BEAM_COST  # a ball keeps on a ridge only now and then
        if self.terrain_search and not self.momentum and rise > MIN_UPHILL:
            grade = self._step_grade(prior, step)
            if grade:
                kind = self.kind(('grade', round(grade, 1), self.kinds[kind]))
        return cost, kind

    def regular(self) -> Ways:
        """The regular guide's tighter trafo targets and local slope costs."""
        new = copy.copy(self)
        new._index = None
        new.terrain_search = False
        new.switch = self.targets
        grades = {k: self._kinds[kind[2]] for k, kind in enumerate(self.kinds) if kind[0] == 'grade'}
        new.back = defaultdict(list, {
            node: [(prior, cost, grades.get(kind, kind)) for prior, cost, kind in edges]
            for node, edges in self.back.items()
        })
        return new

    def _seesaw_bridges(
        self, names: set[str] | None = None, own: set[Node] | None = None,
    ) -> None:
        """Connect each tilted seesaw's high end one-way to the floor it tips down to."""
        groups: dict[str, list[Node]] = defaultdict(list)
        for node, name in self.on_top.items():
            if node in self.dead or part_kind(name) != 'P_Modul_30_Wippe':
                continue
            if names is None or name in names:
                groups[name].append(node)
        if not groups:
            return
        ride_kind = self.kind(('ride', 'P_Modul_30_Wippe'))
        layers = self.ground.layers
        for name, nodes in groups.items():
            # Keep only the top deck layer per cell so underside rests do not skew tilt axis.
            by_cell: dict[tuple[int, int], tuple[float, Node]] = {}
            for n in nodes:
                h = self.place(n)[1]
                prev = by_cell.get(n[:2])
                if prev is None or h > prev[0]:
                    by_cell[n[:2]] = (h, n)
            deck = [n for _, n in by_cell.values()]
            if len(deck) < 6:
                continue
            places = {n: self.place(n) for n in deck}
            ys = [p[1] for p in places.values()]
            y_low, y_high = min(ys), max(ys)
            if y_high - y_low < 1.0:
                continue
            cx = sum(p[0] for p in places.values()) / len(places)
            cy = sum(ys) / len(ys)
            cz = sum(p[2] for p in places.values()) / len(places)
            sxx = sum((p[0] - cx) ** 2 for p in places.values())
            szz = sum((p[2] - cz) ** 2 for p in places.values())
            sxz = sum((p[0] - cx) * (p[2] - cz) for p in places.values())
            sxy = sum((p[0] - cx) * (p[1] - cy) for p in places.values())
            szy = sum((p[2] - cz) * (p[1] - cy) for p in places.values())
            det = sxx * szz - sxz * sxz
            if det <= 1e-6:
                continue
            gx = (szz * sxy - sxz * szy) / det
            gz = (sxx * szy - sxz * sxy) / det
            grad = math.hypot(gx, gz)
            if grad < 0.05:
                continue
            ax, az = gx / grad, gz / grad
            high_pts = [p for p in places.values() if p[1] >= y_high - 1.0]

            def proj(p: Point3) -> float:
                return (p[0] - cx) * ax + (p[2] - cz) * az

            def lat(p: Point3) -> float:
                return -(p[0] - cx) * az + (p[2] - cz) * ax

            max_proj = max(proj(p) for p in high_pts)
            high_nodes = [
                n for n, p in places.items()
                if p[1] >= y_high - 1.2 and proj(p) >= max_proj - 2.5
            ]
            if not high_nodes:
                continue
            low_deck = sorted(p[1] for p in places.values() if proj(p) <= 0.0)
            ref_low = low_deck[len(low_deck) // 2] if low_deck else y_low
            tx, tz = cx + (max_proj + 3.0) * ax, cz + (max_proj + 3.0) * az
            ci, cj = math.floor(tx / CELL), math.floor(tz / CELL)
            landings: list[tuple[Node, Point3, float]] = []
            for di in range(-6, 7):
                for dj in range(-6, 7):
                    for k, h in enumerate(layers.get((ci + di, cj + dj), ())):
                        v = (ci + di, cj + dj, k)
                        if v in self.dead or self.on_top.get(v) == name:
                            continue
                        pv = (centre(ci + di), h, centre(cj + dj))
                        pr, lt = proj(pv), lat(pv)
                        if (
                            max_proj + 0.5 <= pr <= max_proj + 5.5
                            and abs(lt) <= 3.5
                            and ref_low - 3.5 <= h <= ref_low + 2.5
                        ):
                            landings.append((v, pv, lt))
            if not landings:
                continue
            for u in high_nodes:
                pu = places[u]
                lu = lat(pu)
                best: tuple[float, Node] | None = None
                for v, pv, lv in landings:
                    if abs(lv - lu) > 1.5:
                        continue
                    dist = math.hypot(pv[0] - pu[0], pv[2] - pu[2])
                    if 1.0 <= dist <= 5.5 and (best is None or dist < best[0]):
                        best = (dist, v)
                if best is None:
                    continue
                dist, v = best
                if any(prior == u and k == ride_kind for prior, _, k in self.back.get(v, ())):
                    continue
                if own is not None and v not in own:
                    own.add(v)
                    self.back[v] = list(self.back.get(v, []))
                self.back[v].append((u, dist + 2.0, ride_kind))

    def supported_routes(self, avoid: str | None = None, *, allow_steps: bool = False) -> Ways:
        """Keep floor connections for a mechanism's return, optionally avoiding the part."""
        new = copy.copy(self)
        new._index = None
        excluded_names = ('flight', 'blocked launch') if allow_steps else (
            'flight', 'blocked launch', 'ride', 'climb', 'fall'
        )
        excluded = {
            k for k, kind in enumerate(self.kinds)
            if (kind[2][0] if kind[0] == 'grade' else kind[0]) in excluded_names
        }
        blocked = {
            node for by_part in (self.in_way, self.on_top)
            for node, name in by_part.items() if name == avoid
        } if avoid is not None else set()
        if avoid is not None:
            new.omitted = self.omitted | {avoid}
        new.back = defaultdict(list, {
            node: [edge for edge in edges if edge[2] not in excluded and edge[0] not in blocked]
            for node, edges in self.back.items() if node not in blocked
        })
        new.flights = []
        return new

    def with_momentum(self, *, clearance: int = 0) -> Ways | None:
        """An alternative guide that approaches steep slopes with a run-up."""
        runs = list(self._runs(clearance))
        if not runs:
            return None
        new = copy.copy(self)
        new._index = None
        new.momentum = True
        new.kinds, new._kinds = list(self.kinds), dict(self._kinds)
        run = new.kind(('momentum',))
        steep = new.kind(('steep roll',))
        beams = {node for node, kind in self.width.items() if self.kinds[kind] == ('roll', 'beam')}
        new.back = defaultdict(list)
        for node, edges in self.back.items():
            if node in beams:
                continue
            h = self.place(node)[1]
            for prior, cost, kind in edges:
                if prior in beams:
                    continue
                if self.kinds[kind][0] == 'grade':
                    kind = new.kind(self.kinds[kind][2])
                if self.kinds[kind][0] == 'roll' and h - self.place(prior)[1] > STONE_GRADE:
                    kind = steep
                new.back[node].append((prior, cost, kind))
        for a, b, length in runs:
            new.back[b].append((a, length, run))
            new.back[a].append((b, length, run))
        return new

    def _runs(self, clearance: int) -> Iterator[tuple[Node, Node, float]]:
        """Straight rolls from crest to crest across supported ground."""
        for axis in (0, 1):
            strips = defaultdict(list)
            for cell, heights in self.ground.layers.items():
                if len(heights) == 1 and (*cell, 0) not in self.in_way:
                    strips[cell[1 - axis]].append((cell[axis], heights[0]))
            for across, strip in strips.items():
                strip.sort()
                for i in range(1, len(strip) - 1):
                    _, low = strip[i]
                    if not strip[i - 1][1] > low <= strip[i + 1][1]:
                        continue
                    first = last = i
                    while first > max(0, i - RUN_UP_REACH):
                        x, h = strip[first]
                        before, higher = strip[first - 1]
                        if x - before != 1 or abs(h - higher) > MOST_RISE:
                            break
                        first -= 1
                    while last < min(len(strip) - 1, i + RUN_UP_REACH):
                        x, h = strip[last]
                        after, higher = strip[last + 1]
                        if after - x != 1 or abs(h - higher) > MOST_RISE:
                            break
                        last += 1
                    if first == i or last == i:
                        continue
                    a, ha = max(strip[first:i], key=lambda point: point[1])
                    b, hb = max(strip[i + 1:last + 1], key=lambda point: point[1])
                    if min(ha, hb) - low <= RUN_UP_DROP or abs(ha - hb) >= RUN_UP_RISE:
                        continue
                    start, end = ((a, across, 0), (b, across, 0)) if axis == 0 else (
                        (across, a, 0), (across, b, 0)
                    )
                    if not clearance or self._run_has_room(start, end, axis, clearance):
                        yield start, end, (b - a) * CELL

    def _run_has_room(self, start: Node, end: Node, axis: int, clearance: int) -> bool:
        """Check the road beside a straight run through the valley."""
        layers = self.ground.layers
        across = start[1 - axis]
        for along in range(start[axis] + 1, end[axis]):
            cell = (along, across) if axis == 0 else (across, along)
            h = layers[cell][0]
            for shift in (-clearance, clearance):
                side = (along, across + shift) if axis == 0 else (across + shift, along)
                if not any(abs(h - y) < RUN_UP_LEVEL for y in layers.get(side, ())):
                    return False
        return True

    def with_parts(
        self, gone: set[str], come: list[tuple[str, np.ndarray]], *,
        cleared: set[str] | None = None,
    ) -> Ways:
        """These ways with parts elsewhere than they began: gone, the names
        of those no longer there (what was on them is on nothing, what they
        stood in the way of is open); come, name and triangles of each where
        it lies now (its faces that hold the ball are ground to ride, joined
        to the ground beside them). Flights relying on the old arrangement
        are removed."""
        new = copy.copy(self)
        new._index = None
        ground, layers = self.ground, dict(self.ground.layers)
        new.ground = Terrain(
            layers, ground.rails, ground.tangents, ground.boxes, ground.marks, ground.spans,
        )
        new.back = defaultdict(list, self.back)  # each node's list shared till it is changed
        new.in_way = {n: part for n, part in self.in_way.items() if part not in gone}
        new.on_top = {n: part for n, part in self.on_top.items() if part not in gone}
        moved_blockers = set(cleared or ()) | {
            name for name in self.blockers & gone
            if self.terrain_search or part_kind(name) == f'{SWITCH_BRIDGE}_Bridge'
        }
        new.blockers = self.blockers - gone
        new.width = dict(self.width)
        new.dead = self.dead | {n for n, part in self.on_top.items() if part in gone}
        for node in new.dead:
            new.back[node] = []
        for node, part in self.in_way.items():
            if part in gone:
                new.back[node] = [
                    (prior, cost - PUSH_COST, self.width[node])
                    if self.kinds[kind][0] == 'push' else (prior, cost, kind)
                    for prior, cost, kind in self.back.get(node, [])
                ]
        fresh: set[Node] = set()
        for _, triangles in come:
            # ground the part lies on now, or over too low for the ball, is ground no more
            for cell, (under, top) in room(triangles).items():
                for k, h in enumerate(layers.get(cell, [])):
                    if under - 0.1 < h < top - SAME:
                        new.dead.add((*cell, k))
                        new.back[(*cell, k)] = []
        for name, triangles in come:
            for cell, h in tops(triangles):
                heights = layers.get(cell, [])
                if any(
                    abs(h - other) < SAME and (*cell, k) not in new.dead
                    for k, other in enumerate(heights)
                ):
                    continue
                layers[cell] = heights + [h]
                new.on_top[(*cell, len(heights))] = name
                fresh.add((*cell, len(heights)))
        if fresh:
            new._join_supports(fresh)
        about = set(fresh)
        for i, j, _ in fresh:
            new.width[(i, j, _)] = new._wide((i, j, _))
            for di in (-1, 0, 1):
                for dj in (-1, 0, 1):
                    about.update(
                        (i + di, j + dj, k) for k in range(len(layers.get((i + di, j + dj), [])))
                    )
        own: set[Node] = set()
        for node in about - new.dead:
            h = layers[node[:2]][node[2]]
            for step, cost in neighbours(new.ground, node):
                rise = layers[step[:2]][step[2]] - h
                if step in new.dead or rise > MOST_RISE or not (node in fresh or step in fresh):
                    continue
                if step not in own:
                    own.add(step)
                    new.back[step] = list(new.back.get(step, []))
                new.back[step].append((node, *new._step(node, step, rise, cost)))
        wippe_names = {
            name for name, _ in come if part_kind(name) == 'P_Modul_30_Wippe'
        }
        if wippe_names:
            new._seesaw_bridges(names=wippe_names, own=own)
        # A blocked launch represented a crossing that required moving a part.
        # Once it moves, use the supports at its new position.
        if fresh or moved_blockers:
            lain = {(i, j): layers[(i, j)][k] for i, j, k in fresh}
            stopped: dict[Node, set[Node]] = defaultdict(set)
            for node, step in self.flights:
                if (self.in_way.get(node) or self.on_top.get(node)) in moved_blockers:
                    stopped[step].add(node)
                    continue
                if not lain:
                    continue
                a, b = self.place(node), self.place(step)
                n = max(2, int(math.dist((a[0], a[2]), (b[0], b[2])) / (CELL / 2)))
                for t in range(1, n):
                    x, z = a[0] + (b[0] - a[0]) * t / n, a[2] + (b[2] - a[2]) * t / n
                    h = lain.get((math.floor(x / CELL), math.floor(z / CELL)))
                    if h is not None and a[1] + 0.5 < h < a[1] + OVERHEAD:
                        stopped[step].add(node)
                        break
            for step, nodes in stopped.items():
                new.back[step] = [
                    s for s in new.back.get(step, [])
                    if not (s[0] in nodes and new.kinds[s[2]][0] in ('flight', 'blocked launch'))
                ]
            new.flights = [f for f in self.flights if f[0] not in stopped.get(f[1], ())]
        new.fresh = fresh
        return new

    def _join_supports(self, fresh: set[Node]) -> None:
        """Fill rolling seams with an end on the newly positioned support."""
        layers = self.ground.layers
        near = {
            (i + di, j + dj)
            for i, j, _ in fresh
            for di in range(-SEAM - 1, SEAM + 2)
            for dj in range(-SEAM - 1, SEAM + 2)
            if (i + di, j + dj) in layers
        }
        live = {
            cell: [h for k, h in enumerate(layers[cell])
                   if (*cell, k) not in self.dead and (*cell, k) not in self.in_way]
            for cell in near
        }
        starts = [((i, j), layers[(i, j)][k]) for i, j, k in sorted(fresh)]
        for cell, added in _bridge_seams(live, starts).items():
            for h in sorted(added):
                heights = layers.get(cell, [])
                if any(abs(h - old) < MERGE for old in heights):
                    continue
                layers[cell] = heights + [h]
                fresh.add((*cell, len(heights)))

    def unknown(self, a: Point3, b: Point3) -> int:
        """The kind of a break crossed somehow from a to b: by the part that
        moves nearest it, if one is near."""
        mid = tuple((a[k] + b[k]) / 2 for k in range(3))
        near = min(self.loose, key=lambda part: math.dist(part[1], mid), default=None)
        by = near[0] if near and math.dist(near[1], mid) < BY_PART + math.dist(a, b) / 2 else ''
        return self.kind(('unknown', by))

    def kind(self, kind: tuple) -> int:
        """The number a kind of step goes by here."""
        if kind not in self._kinds:
            self._kinds[kind] = len(self.kinds)
            self.kinds.append(kind)
        return self._kinds[kind]

    def place(self, node: Node) -> Point3:
        i, j, k = node
        return ((i + 0.5) * CELL, self.ground.layers[(i, j)][k], (j + 0.5) * CELL)

    def _flights(self):
        """From each node at an edge, in RAYS directions, the first two
        places a ball flying off it could come down: as far off as its speed
        takes it while it falls that deep, at a cost for the speed needed."""
        layers = self.ground.layers
        cells = sorted(layers)
        if not cells:
            return
        deep = max(len(layers[c]) for c in cells)
        table = np.full((len(cells) + 1, deep), np.nan)  # the last row: no cell
        for n, c in enumerate(cells):
            table[n, : len(layers[c])] = layers[c]
        ci = np.array([c[0] for c in cells])
        cj = np.array([c[1] for c in cells])
        low_i, low_j = ci.min() - FLIGHT - 2, cj.min() - FLIGHT - 2
        span = cj.max() - low_j + FLIGHT + 3
        keys = (ci - low_i) * span + (cj - low_j)  # sorted, as cells are

        def rows(i, j):
            key = (i - low_i) * span + (j - low_j)
            at = np.minimum(np.searchsorted(keys, key), len(keys) - 1)
            return np.where(keys[at] == key, at, len(cells))

        spans = self.ground.spans
        if spans:
            scells = sorted(spans)
            sdeep = max(len(spans[c]) for c in scells)
            su_table = np.full((len(scells) + 1, sdeep), np.nan)
            st_table = np.full((len(scells) + 1, sdeep), np.nan)
            for n, c in enumerate(scells):
                for m, (u, t) in enumerate(spans[c]):
                    su_table[n, m] = u
                    st_table[n, m] = t
            sci = np.array([c[0] for c in scells])
            scj = np.array([c[1] for c in scells])
            slow_i, slow_j = sci.min() - FLIGHT - 2, scj.min() - FLIGHT - 2
            sspan = scj.max() - slow_j + FLIGHT + 3
            skeys = (sci - slow_i) * sspan + (scj - slow_j)

            def srows(i, j):
                key = (i - slow_i) * sspan + (j - slow_j)
                at = np.minimum(np.searchsorted(skeys, key), len(skeys) - 1)
                return np.where(skeys[at] == key, at, len(scells))

        ni = np.repeat(np.arange(len(cells)), [len(layers[c]) for c in cells])
        nk = np.concatenate([np.arange(len(layers[c])) for c in cells])
        i, j, h = ci[ni], cj[ni], table[ni, nk]
        angles = np.arange(RAYS) * (2 * math.pi / RAYS)
        dx, dz = np.cos(angles), np.sin(angles)
        x, z = (i + 0.5) * CELL, (j + 0.5) * CELL
        with np.errstate(invalid='ignore'):
            # an edge: a direction with no ground going on, a cell and a half that way
            bi = np.floor((x[:, None] + 1.5 * dx[None, :]) / CELL).astype(np.int64)
            bj = np.floor((z[:, None] + 1.5 * dz[None, :]) / CELL).astype(np.int64)
            beside = table[rows(bi, bj)]  # node, ray, layer
            open_ = ~(np.abs(beside - h[:, None, None]) <= LEVEL).any(axis=2)
            rim = np.nonzero(open_.any(axis=1))[0]
            for n in rim:
                self.rim.add((int(i[n]), int(j[n]), int(nk[n])))
            reach = np.arange(1, FLIGHT + 1)
            back = np.arange(1, RUN_UP + 1)
            for first in range(0, len(rim), 2000):
                part = rim[first : first + 2000]
                # behind the edge, follow continuous ground to detect upward launch lips and
                # downhill run-ups (including dips before a kicker lip, as on jump ramps)
                bi = np.floor(
                    (x[part, None, None] - back[None, None, :] * dx[None, :, None]) / CELL
                ).astype(np.int64)
                bj = np.floor(
                    (z[part, None, None] - back[None, None, :] * dz[None, :, None]) / CELL
                ).astype(np.int64)
                back_h = table[rows(bi, bj)]  # node, ray, back, layer
                rim_h = h[part, None]
                prev = rim_h
                alive = np.ones(rim_h.shape, bool)
                max_drop = np.zeros(rim_h.shape)
                lip_slopes = []
                for k in range(RUN_UP):
                    cand = back_h[:, :, k, :]
                    diff = np.abs(cand - prev[:, :, None])
                    step_ok = diff <= MOST_RISE
                    pick = np.where(step_ok, diff, np.inf).argmin(axis=2)
                    picked = np.take_along_axis(cand, pick[:, :, None], axis=2)[:, :, 0]
                    ok = alive & step_ok.any(axis=2)
                    alive = ok
                    prev = np.where(ok, picked, prev)
                    rise_k = picked - rim_h
                    max_drop = np.where(ok & (rise_k > max_drop), rise_k, max_drop)
                    if k < LAUNCH_SLOPE_CELLS:
                        slope_k = np.where(ok, (rim_h - picked) / ((k + 1) * CELL), 0.0)
                        lip_slopes.append(np.maximum(0.0, slope_k))
                lip_slope = np.minimum(
                    MAX_LAUNCH_SLOPE,
                    np.minimum.reduce(lip_slopes) if lip_slopes else np.zeros(rim_h.shape),
                )
                lip_slope = np.where(lip_slope > 0.05, lip_slope, 0.0)
                given = 2.0 * GRAVITY * ROLLING * max_drop

                ti = np.floor(
                    (x[part, None, None] + reach[None, None, :] * dx[None, :, None]) / CELL
                ).astype(np.int64)
                tj = np.floor(
                    (z[part, None, None] + reach[None, None, :] * dz[None, :, None]) / CELL
                ).astype(np.int64)
                row = rows(ti, tj)  # node, ray, reach
                there = table[row]  # node, ray, reach, layer
                fall = h[part, None, None, None] - there
                arc_lift = lip_slope[:, :, None] * reach[None, None, :] * CELL
                fall_eff = fall + arc_lift[:, :, :, None]
                time = np.sqrt(2.0 * (np.maximum(fall_eff, 0.0) + SAG) / GRAVITY)
                speed = reach[None, None, :, None] / time
                # ground in its way: the ball follows a parabola with initial slope lip_slope;
                # standable floors above the curve (reach >= 2) or solid walls/arches (> 1.8
                # above the flight envelope at reach >= 1) stop it
                over = np.where(fall > -OVERHEAD, -fall, -np.inf).max(axis=3)
                over_eff = over - arc_lift
                room = np.where(over_eff > CLEAR, -np.inf, (CLEAR - over_eff) / reach**2)
                # Do not let a low curb or lip at reach == 1 kill flat/ramp launches; only solid
                # walls well above the launch envelope block at reach == 1.
                room[:, :, 0] = np.where(over_eff[:, :, 0] > 1.8, -np.inf, np.inf)
                wall_clear = True
                if spans:
                    srow = srows(ti, tj)
                    s_under = su_table[srow]
                    s_top = st_table[srow]
                    blocks = s_under < (h[part, None, None, None] + arc_lift[:, :, :, None] + CLEAR)
                    wall = np.where(blocks, s_top - h[part, None, None, None], -np.inf).max(axis=3)
                    wall_eff = wall - arc_lift
                    room = np.where(wall_eff > 1.8, -np.inf, room)
                    wall_clear = wall_eff[:, :, :, None] <= 1.8
                room = np.minimum.accumulate(room, axis=2)
                deepest = np.full(room.shape, np.inf)
                deepest[:, :, 1:] = room[:, :, :-1] * reach[1:] ** 2
                clear = (fall_eff <= deepest[:, :, :, None]) & wall_clear
                lands = (
                    (reach[None, None, :, None] >= 2)
                    & (fall_eff > -0.5) & (speed <= FASTEST + RUN_DOWN) & clear
                    & open_[part][:, :, None, None]
                )
                # in a cell, the highest it can come down on; along a ray, the first two cells
                top = np.where(lands, there, -np.inf).max(axis=3)
                layer = np.where(lands, there, -np.inf).argmax(axis=3)
                any_ = np.isfinite(top)
                for _ in range(2):
                    hit = any_.argmax(axis=2)
                    a, b = np.nonzero(any_.any(axis=2))
                    c = hit[a, b]
                    f = h[part][a] - top[a, b, c]
                    fe = f + lip_slope[a, b] * reach[c] * CELL
                    raw_v = reach[c] / np.sqrt(2.0 * (np.maximum(fe, 0.0) + SAG) / GRAVITY)
                    v = np.sqrt(np.maximum(raw_v * raw_v - given[a, b], 0.0))  # ball must add
                    cost = reach[c] * CELL + FLIGHT_COST + SPEED_COST * np.maximum(0.0, v - EASY)
                    r = row[a, b, c]
                    for n, rr, kk, cc, vv, rv, ff in zip(
                        part[a], r, layer[a, b, c], cost, v, raw_v, f
                    ):
                        yield (
                            (int(i[n]), int(j[n]), int(nk[n])),
                            (int(ci[rr]), int(cj[rr]), int(kk)),
                            float(cc),
                            float(vv),
                            float(rv),
                            max(0.0, float(ff)),
                        )
                    any_[a, b, c] = False

    def _lift(self, fan: FanField) -> None:
        """Link supports that meet the air volume to higher ground outside it."""
        layers = self.ground.layers
        x, z = ((fan.low[axis] + fan.high[axis]) / 2 for axis in (0, 2))
        fi, fj = math.floor(x / CELL), math.floor(z / CELL)
        x0, x1 = fan.low[0] - BALL_UP, fan.high[0] + BALL_UP
        z0, z1 = fan.low[2] - BALL_UP, fan.high[2] + BALL_UP
        feet = [
            ((i, j, k), h)
            for i in range(math.floor(x0 / CELL), math.floor(x1 / CELL) + 1)
            for j in range(math.floor(z0 / CELL), math.floor(z1 / CELL) + 1)
            if x0 <= centre(i) <= x1 and z0 <= centre(j) <= z1
            for k, h in enumerate(layers.get((i, j), ()))
            if fan.low[1] - 2 * BALL_UP <= h <= fan.high[1]
        ]
        if not feet:
            return
        ceiling = fan.high[1] + LIFT_COAST
        kind = self.kind(('lift',))
        for di in range(-LIFT_REACH, LIFT_REACH + 1):
            for dj in range(-LIFT_REACH, LIFT_REACH + 1):
                i, j = fi + di, fj + dj
                if x0 <= centre(i) <= x1 and z0 <= centre(j) <= z1:
                    continue
                cost = LIFT_COST + math.hypot(centre(i) - x, centre(j) - z)
                for k, h in enumerate(layers.get((i, j), ())):
                    if h + BALL_UP >= ceiling:
                        continue
                    land = (i, j, k)
                    lift = Lift(x, z, h + BALL_UP, ceiling)
                    for foot, height in feet:
                        if h - height >= LIFT_RISE:
                            self.lifts[land].append((foot, cost, kind))
                            edge = (foot, land)
                            old = self.lift_conditions.get(edge)
                            if old is None or cost < LIFT_COST + math.hypot(
                                centre(i) - old.x, centre(j) - old.z,
                            ):
                                self.lift_conditions[edge] = lift


@dataclass(slots=True)
class _WaysIndex:
    """Dense integer-indexed static adjacency for fast Guide Dijkstra settles."""

    id_to_node: list[Node]
    node_to_id: dict[Node, int]
    switch_bidx: list[int]
    places: list[Point3]
    spots: list[tuple[int, int, int]]
    back_adj: list[tuple[tuple[int, float, int, int], ...]]
    lift_adj: list[tuple[tuple[int, float, int, int], ...]]
    has_lifts: bool


def _guide_sidx(guide: Guide, key: object) -> int:
    """Resolve a (node, ball) tuple into Guide's flat state index, or -1 if invalid."""
    if not isinstance(key, tuple) or len(key) != 2:
        return -1
    idx = guide._index
    if idx is None or not guide._dist:
        return -1
    nid = idx.node_to_id.get(key[0])
    if nid is None:
        return -1
    bidx = _BALL_TO_LEX.get(key[1])
    if bidx is None:
        return -1
    return nid * 3 + bidx


class _GuideCostView:
    """Read-only dict-compatible view over Guide's flat settle distance array."""

    __slots__ = ('_guide',)

    def __init__(self, guide: Guide) -> None:
        self._guide = guide

    def __contains__(self, key: object) -> bool:
        sidx = _guide_sidx(self._guide, key)
        return sidx >= 0 and self._guide._dist[sidx] < math.inf

    def __getitem__(self, key: tuple[Node, str]) -> float:
        sidx = _guide_sidx(self._guide, key)
        if sidx >= 0:
            val = self._guide._dist[sidx]
            if val < math.inf:
                return val
        raise KeyError(key)

    def get(self, key: tuple[Node, str], default=None):
        sidx = _guide_sidx(self._guide, key)
        if sidx >= 0:
            val = self._guide._dist[sidx]
            if val < math.inf:
                return val
        return default

    def __iter__(self) -> Iterator[tuple[Node, str]]:
        idx = self._guide._index
        dist = self._guide._dist
        if idx is None or not dist:
            return
        id_to_node = idx.id_to_node
        inf = math.inf
        for sidx, val in enumerate(dist):
            if val < inf:
                yield (id_to_node[sidx // 3], _BALL_LEX[sidx % 3])

    def __len__(self) -> int:
        dist = self._guide._dist
        if not dist:
            return 0
        inf = math.inf
        return sum(1 for val in dist if val < inf)

    def __bool__(self) -> bool:
        dist = self._guide._dist
        inf = math.inf
        return any(val < inf for val in dist)

    def keys(self):
        return list(self)

    def items(self):
        idx = self._guide._index
        dist = self._guide._dist
        if idx is None or not dist:
            return []
        id_to_node = idx.id_to_node
        inf = math.inf
        return [
            ((id_to_node[sidx // 3], _BALL_LEX[sidx % 3]), val)
            for sidx, val in enumerate(dist) if val < inf
        ]

    def values(self):
        inf = math.inf
        return [val for val in self._guide._dist if val < inf]


class _GuideTowardView:
    """Read-only dict-compatible view over Guide's flat predecessor array."""

    __slots__ = ('_guide',)

    def __init__(self, guide: Guide) -> None:
        self._guide = guide

    def __contains__(self, key: object) -> bool:
        sidx = _guide_sidx(self._guide, key)
        return sidx >= 0 and self._guide._prev[sidx] >= 0

    def __getitem__(self, key: tuple[Node, str]) -> tuple[Node, str]:
        sidx = _guide_sidx(self._guide, key)
        if sidx >= 0:
            nxt = self._guide._prev[sidx]
            if nxt >= 0:
                idx = self._guide._index
                assert idx is not None
                return (idx.id_to_node[nxt // 3], _BALL_LEX[nxt % 3])
        raise KeyError(key)

    def get(self, key: tuple[Node, str], default=None):
        sidx = _guide_sidx(self._guide, key)
        if sidx >= 0:
            nxt = self._guide._prev[sidx]
            if nxt >= 0:
                idx = self._guide._index
                assert idx is not None
                return (idx.id_to_node[nxt // 3], _BALL_LEX[nxt % 3])
        return default


class _GuideViaView:
    """Read-only dict-compatible view over Guide's flat edge-kind array."""

    __slots__ = ('_guide',)

    def __init__(self, guide: Guide) -> None:
        self._guide = guide

    def __contains__(self, key: object) -> bool:
        sidx = _guide_sidx(self._guide, key)
        return sidx >= 0 and self._guide._via_arr[sidx] >= 0

    def __getitem__(self, key: tuple[Node, str]) -> int:
        sidx = _guide_sidx(self._guide, key)
        if sidx >= 0:
            kind = self._guide._via_arr[sidx]
            if kind >= 0:
                return kind
        raise KeyError(key)


class Guide:
    def __init__(
        self,
        ways: Ways | Terrain,
        goal: Point3,
        fans: list[FanField] = (),
        trafos: dict[str, Point3] | None = None,
        book: Book | None = None,
        *,
        flight_doubt: float = DOUBT,
        goal_ball: str | None = None,
        goal_balls: frozenset[str] | None = None,
    ) -> None:
        self.ways = ways if isinstance(ways, Ways) else Ways(ways, fans, trafos)
        self.book = book or Book()
        self.flight_doubt = flight_doubt
        self.goal_ball = goal_ball
        self.goal_balls = goal_balls
        self.ground, self.goal = self.ways.ground, goal
        self.switch, self.back, self.lifts = self.ways.switch, self.ways.back, self.ways.lifts
        self.goal_node = nearest(self.ground, goal, 30)
        self.unknown: dict[Node, list[tuple[Node, float, int]]] = defaultdict(list)  # breaks
        self.extra: dict[tuple[Node, Node, str], float] = defaultdict(float)
        # what tries came to at each place, with each ball: got past, lost.  A kind of step
        # that fails is dearer everywhere; a place that fails is dearer whatever the step
        # into it, so that the way is taken round it, or with another ball
        self.places: dict[tuple, list[int]] = {}
        self._spots: dict[Node, tuple] = {}
        self._index: _WaysIndex | None = None
        self._dist: list[float] = []
        self._prev: list[int] = []
        self._via_arr: list[int] = []
        self._geo_dist: list[float] | None = None
        self._geo_goal_gap: float = 0.0
        self._geo_unknown: int = -1
        self.cost = _GuideCostView(self)
        self.toward = _GuideTowardView(self)
        self.via = _GuideViaView(self)
        self.stale, self.blamed, self.version = True, 0.0, 0
        self.origin: tuple[Node, str] | None = None
        self.tries, self.settled = 0, 0  # the search's tries now, and when costs were worked out

    def _settle(self) -> None:
        """The costs to the goal, from it backwards."""
        self.stale = False
        self.settled = self.tries
        if self.goal_node is None:
            self._dist, self._prev, self._via_arr = [], [], []
            return
        idx = self.ways._graph_index()
        self._index = idx
        node_to_id = idx.node_to_id
        goal_id = node_to_id.get(self.goal_node)
        if goal_id is None:
            self._dist, self._prev, self._via_arr = [], [], []
            return
        # a flight faster than the ball goes by itself is doubted, by how much faster: what
        # gives it the speed (a slope, a pusher) is not known here, but a win shows it
        price = {
            ball: [
                (BLOCKED_LAUNCH_COST if kind[0] == 'blocked launch' and ball != 'Stone' else 0.0)
                + (GRADE_COST if kind[0] == 'grade' and kind[1] > GRADE_LIMITS[ball] else 0.0)
                + (STONE_CLIMB_COST if self.ways.momentum and ball == 'Stone'
                   and kind[0] in ('climb', 'steep roll') else 0.0)
                + self.book.price(
                    ball, kind,
                    _flight_doubt(ball, kind[1], self.flight_doubt)
                    if kind[0] == 'flight' else 0.0,
                )
                if _flight_allowed(ball, kind) else math.inf
                for kind in self.ways.kinds
            ]
            for ball in BALLS
        }
        price_by_bidx = (price['Paper'], price['Stone'], price['Wood'])
        size = len(idx.id_to_node) * 3
        inf = math.inf
        dist = [inf] * size
        prev = [-1] * size
        via_arr = [-1] * size
        self._dist, self._prev, self._via_arr = dist, prev, via_arr

        has_hard = False
        hard_by_bidx: tuple[dict, dict, dict] = ({}, {}, {})
        for (spot, ball), (wins, losses) in self.places.items():
            if losses:
                hard_by_bidx[_BALL_TO_LEX[ball]][spot] = min(
                    PLACE_DEAREST, PLACE_COST * losses / (wins + PLACE_TRUST)
                )
                has_hard = True

        has_extra = False
        extra_get = None
        if self.extra:
            extra_id: dict[tuple[int, int, int], float] = {}
            for (prior, node, before_ball), penalty in self.extra.items():
                if penalty:
                    pid = node_to_id.get(prior)
                    nid_ = node_to_id.get(node)
                    if pid is not None and nid_ is not None:
                        extra_id[(pid, nid_, _BALL_TO_LEX[before_ball])] = penalty
            if extra_id:
                has_extra = True
                extra_get = extra_id.get

        has_unknown = False
        unknown_get = None
        if self.unknown:
            dead = self.ways.dead
            switch_bidx_ = idx.switch_bidx
            unknown_id: dict[int, list[tuple[int, float, int, int]]] = {}
            for node, edges in self.unknown.items():
                nid_ = node_to_id.get(node)
                if nid_ is None or not edges:
                    continue
                packed = []
                for prior, length, kind in edges:
                    if prior in dead:
                        continue
                    pid = node_to_id.get(prior)
                    if pid is not None:
                        packed.append((pid, length, kind, switch_bidx_[pid]))
                if packed:
                    unknown_id[nid_] = packed
            if unknown_id:
                has_unknown = True
                unknown_get = unknown_id.get

        switch_bidx = idx.switch_bidx
        back_adj = idx.back_adj
        lift_adj = idx.lift_adj
        has_lifts = idx.has_lifts
        spots = idx.spots
        heappop = heapq.heappop
        heappush = heapq.heappush
        switch_cost = SWITCH_COST
        wide0, wide1 = WIDE

        origin_sidx = -1
        if self.origin is not None:
            onid = node_to_id.get(self.origin[0])
            obidx = _BALL_TO_LEX.get(self.origin[1])
            if onid is not None and obidx is not None:
                origin_sidx = onid * 3 + obidx

        goal_sw = switch_bidx[goal_id]
        queue: list[tuple[float, int]] = []
        for bidx, ball in enumerate(_BALL_LEX):
            if (
                (self.goal_ball is None or self.goal_ball == ball)
                and (self.goal_balls is None or ball in self.goal_balls)
                and (goal_sw < 0 or goal_sw == bidx)
            ):
                sidx = goal_id * 3 + bidx
                dist[sidx] = 0.0
                queue.append((0.0, sidx))

        most = inf
        while queue:
            cost, sidx = heappop(queue)
            if cost > dist[sidx]:
                continue
            if cost > most:
                break
            if sidx == origin_sidx:
                most = cost * wide0 + wide1
            nid = sidx // 3
            bidx = sidx - nid * 3
            sw = switch_bidx[nid]
            if sw >= 0:
                if sw != bidx:
                    continue
                came_as = _CAME_ALL
            else:
                came_as = (bidx,)
            steps = back_adj[nid]
            crossed = unknown_get(nid) if has_unknown else None
            into = spots[nid] if has_hard else None
            for before in came_as:
                switched = switch_cost if before != bidx else 0.0
                entered = hard_by_bidx[before].get(into, 0.0) if has_hard else 0.0
                lifted = lift_adj[nid] if (has_lifts and before == _PAPER_LEX) else None
                dear = price_by_bidx[before]
                if not has_extra and not entered:
                    if steps:
                        for prior_id, length, kind, psw in steps:
                            if psw >= 0 and psw != before:
                                continue
                            total = cost + length + switched + dear[kind]
                            psidx = prior_id * 3 + before
                            if total < dist[psidx]:
                                dist[psidx] = total
                                prev[psidx] = sidx
                                via_arr[psidx] = kind
                                heappush(queue, (total, psidx))
                    if lifted:
                        for prior_id, length, kind, psw in lifted:
                            if psw >= 0 and psw != before:
                                continue
                            total = cost + length + switched + dear[kind]
                            psidx = prior_id * 3 + before
                            if total < dist[psidx]:
                                dist[psidx] = total
                                prev[psidx] = sidx
                                via_arr[psidx] = kind
                                heappush(queue, (total, psidx))
                    if crossed:
                        for prior_id, length, kind, psw in crossed:
                            if psw >= 0 and psw != before:
                                continue
                            total = cost + length + switched + dear[kind]
                            psidx = prior_id * 3 + before
                            if total < dist[psidx]:
                                dist[psidx] = total
                                prev[psidx] = sidx
                                via_arr[psidx] = kind
                                heappush(queue, (total, psidx))
                else:
                    for source in (steps, lifted, crossed):
                        if not source:
                            continue
                        for prior_id, length, kind, psw in source:
                            if psw >= 0 and psw != before:
                                continue
                            total = cost + length + switched + dear[kind]
                            if has_extra:
                                total += extra_get((prior_id, nid, before), 0.0)
                            if entered and spots[prior_id] != into:
                                total += entered
                            psidx = prior_id * 3 + before
                            if total < dist[psidx]:
                                dist[psidx] = total
                                prev[psidx] = sidx
                                via_arr[psidx] = kind
                                heappush(queue, (total, psidx))

    def _build_geo_dist(self) -> tuple[list[float], float]:
        """Pure-geometry backward shortest path (3D Euclidean edge lengths, ball-agnostic)."""
        idx = self.ways._graph_index()
        v_count = len(idx.id_to_node)
        inf = math.inf
        geo = [inf] * v_count
        if self.goal_node is None:
            return geo, 0.0
        goal_id = idx.node_to_id.get(self.goal_node)
        if goal_id is None:
            return geo, 0.0
        places = idx.places
        back_adj = idx.back_adj
        lift_adj = idx.lift_adj
        has_lifts = idx.has_lifts
        unknown_id: dict[int, list[int]] = {}
        if self.unknown:
            dead = self.ways.dead
            node_to_id = idx.node_to_id
            for node, edges in self.unknown.items():
                nid = node_to_id.get(node)
                if nid is None:
                    continue
                priors = [
                    pid for prior, _, _ in edges
                    if prior not in dead and (pid := node_to_id.get(prior)) is not None
                ]
                if priors:
                    unknown_id[nid] = priors
        has_unknown = bool(unknown_id)
        unknown_get = unknown_id.get
        dist_fn = math.dist
        heappop = heapq.heappop
        heappush = heapq.heappush
        geo[goal_id] = 0.0
        queue = [(0.0, goal_id)]
        while queue:
            d, nid = heappop(queue)
            if d > geo[nid]:
                continue
            pt = places[nid]
            steps = back_adj[nid]
            if steps:
                for pid, _, _, _ in steps:
                    nd = d + dist_fn(places[pid], pt)
                    if nd < geo[pid]:
                        geo[pid] = nd
                        heappush(queue, (nd, pid))
            if has_lifts:
                lifted = lift_adj[nid]
                if lifted:
                    for pid, _, _, _ in lifted:
                        nd = d + dist_fn(places[pid], pt)
                        if nd < geo[pid]:
                            geo[pid] = nd
                            heappush(queue, (nd, pid))
            if has_unknown:
                crossed = unknown_get(nid)
                if crossed:
                    for pid in crossed:
                        nd = d + dist_fn(places[pid], pt)
                        if nd < geo[pid]:
                            geo[pid] = nd
                            heappush(queue, (nd, pid))
        return geo, dist_fn(places[goal_id], self.goal)

    def min_distance(self, at: Point3) -> float:
        """Admissible lower bound on physical travel distance to the goal.

        Tightens straight-line Euclidean distance on winding/switchback tracks
        using ball-agnostic pure-geometry shortest paths over all physical edges
        (rolls, flights, lifts, breaks) discounted for 8-connected grid overhang
        and endpoint offsets. Always >= math.dist(at, self.goal).
        """
        euclid = math.dist(at, self.goal)
        if self.goal_node is None or self.ways.momentum or self.ways.blockers:
            return euclid
        unknown_count = sum(len(v) for v in self.unknown.values()) if self.unknown else 0
        if self._geo_dist is None or self._geo_unknown != unknown_count:
            self._geo_dist, self._geo_goal_gap = self._build_geo_dist()
            self._geo_unknown = unknown_count
        idx = self.ways._graph_index()
        node = self.node(at, 3)
        if node is None:
            return euclid
        nid = idx.node_to_id.get(node)
        if nid is None:
            return euclid
        geo = self._geo_dist[nid]
        if not math.isfinite(geo):
            return euclid
        start_gap = math.dist((at[0], at[1] - BALL_UP, at[2]), idx.places[nid])
        if start_gap > 3.5:
            return euclid
        bound = (geo - start_gap - self._geo_goal_gap - GOAL_TRIGGER_RADIUS) * GEO_DISCOUNT
        return bound if bound > euclid else euclid

    def start_from(self, at: Point3, ball: str) -> None:
        """Where the ball sets out: costs are worked out only as far from the
        goal as there, and somewhat beyond."""
        node = self.node(at, 5)
        self.origin = (node, ball) if node is not None else None
        self.stale = True
        self.tries = self.settled = 0
        self._join()

    def _join(self) -> None:
        """Where no way joins the start to the goal, takes the nearest ground
        across the break to be reachable somehow, break after break."""
        if self.origin is None or self.goal_node is None:
            return
        self._settle()
        if self.origin in self.cost:
            return
        onward: dict[Node, list[tuple[Node, bool, int]]] = defaultdict(list)
        for source, paper in ((self.back, False), (self.lifts, True)):
            for node, steps in source.items():
                for prior, _, kind in steps:
                    onward[prior].append((node, paper, kind))
        for _ in range(BREAKS):
            if self.origin in self.cost:
                return
            # what the start reaches, each node with the ball it is reached with
            near = {self.origin}
            queue = deque(near)
            while queue:
                node, ball = queue.popleft()
                for step, paper, kind in onward.get(node, []):
                    state = (step, self.switch.get(step, ball))
                    if (
                        state not in near and (ball == 'Paper' or not paper)
                        and _flight_allowed(ball, self.ways.kinds[kind])
                    ):
                        near.add(state)
                        queue.append(state)
            best = (math.inf, None, None)
            for ball in BALLS:
                a = sorted(n for n, with_ in near if with_ == ball and n in self.ways.rim)
                b = sorted(n for n, with_ in self.cost if with_ == ball and n in self.ways.rim)
                if not a or not b:
                    continue
                pa = np.array([self.place(n) for n in a])
                pb = np.array([self.place(n) for n in b])
                for first in range(0, len(pa), 512):
                    apart = np.linalg.norm(
                        pa[first : first + 512, None, :] - pb[None, :, :], axis=2
                    )
                    k = np.unravel_index(apart.argmin(), apart.shape)
                    if apart[k] < best[0]:
                        best = (float(apart[k]), a[first + int(k[0])], b[int(k[1])])
            if best[1] is None:
                return
            u, v = best[1], best[2]
            rise = max(0.0, self.place(v)[1] - self.place(u)[1])
            cost = UNKNOWN_COST[0] + UNKNOWN_COST[1] * best[0] + UNKNOWN_COST[2] * rise
            kind = self.ways.unknown(self.place(u), self.place(v))
            self.unknown[v].append((u, cost, kind))
            onward[u].append((v, False, kind))
            self._settle()

    def spot(self, node: Node) -> tuple:
        """The place a node is in."""
        found = self._spots.get(node)
        if found is None:
            at = self.place(node)
            found = self._spots[node] = (
                math.floor(at[0] / PLACE[0]), math.floor(at[1] / PLACE[1]),
                math.floor(at[2] / PLACE[0]),
            )
        return found

    def node(self, at: Point3, reach: int = 3) -> Node | None:
        """The node the ball at a place is on, or nearest."""
        return nearest(self.ground, (at[0], at[1] - BALL_UP, at[2]), reach)

    def place(self, node: Node) -> Point3:
        return self.ways.place(node)

    def _from(self, at: Point3, ball: str) -> tuple[Node | None, float]:
        """The node a ball at a place counts from, and what it costs to get
        there: the one it is on, or, off the ground (in the air, on a
        mechanism), the one within OFF_GROUND it is cheapest to the goal by."""
        idx = self._index
        dist = self._dist
        if idx is None or not dist:
            return None, 0.0
        bidx = _BALL_TO_LEX.get(ball)
        if bidx is None:
            return None, 0.0
        node_to_id = idx.node_to_id
        inf = math.inf
        node = self.node(at)
        if node is not None:
            nid = node_to_id.get(node)
            if nid is not None and dist[nid * 3 + bidx] < inf:
                return node, 0.0
        i, j = math.floor(at[0] / CELL), math.floor(at[2] / CELL)
        best_node, best_total, best_known = None, inf, 0.0
        reach = OFF_GROUND[0]
        off_scale = OFF_GROUND[1]
        layers = self.ground.layers
        dist_fn = math.dist
        for di in range(-reach, reach + 1):
            ci = i + di
            cx = centre(ci)
            for dj in range(-reach, reach + 1):
                cj = j + dj
                heights = layers.get((ci, cj))
                if not heights:
                    continue
                cz = centre(cj)
                for k, h in enumerate(heights):
                    cand = (ci, cj, k)
                    nid = node_to_id.get(cand)
                    if nid is None:
                        continue
                    known = dist[nid * 3 + bidx]
                    if known < inf:
                        off = off_scale * dist_fn(at, (cx, h + BALL_UP, cz))
                        total = known + off
                        if total < best_total:
                            best_node = cand
                            best_total = total
                            best_known = known
        return (best_node, best_total - best_known) if best_node is not None else (None, 0.0)

    def remaining(self, at: Point3, ball: str) -> float:
        """The cost to the goal from a place with a ball; past NOWHERE where
        no way is known."""
        if self.stale:
            self._settle()
        node, off = self._from(at, ball)
        if node is not None:
            idx = self._index
            assert idx is not None
            return self._dist[idx.node_to_id[node] * 3 + _BALL_TO_LEX[ball]] + off
        return NOWHERE + math.dist(at, self.goal)

    def ahead(self, at: Point3, ball: str, cells: float) -> list[Point3]:
        """The way toward the goal from a place, as far as cells along it:
        the places of its nodes, the first the one the ball is on.  Empty
        where no way is known."""
        if self.stale:
            self._settle()
        node, _ = self._from(at, ball)
        if node is None:
            return []
        idx = self._index
        assert idx is not None
        places = idx.places
        prev = self._prev
        nid = idx.node_to_id[node]
        sidx = nid * 3 + _BALL_TO_LEX[ball]
        way, gone = [places[nid]], 0.0
        dist_fn = math.dist
        while gone < cells:
            nxt = prev[sidx]
            if nxt < 0:
                break
            sidx = nxt
            pt = places[sidx // 3]
            gone += dist_fn(way[-1], pt)
            way.append(pt)
        return way

    def steps(self, at: Point3, ball: str, cells: float) -> list[tuple[Node, Node, str, int]]:
        """The steps of the way from a place, as far as cells along it: from
        node, to node, the ball it is taken with, its kind."""
        if self.stale:
            self._settle()
        node, _ = self._from(at, ball)
        if node is None:
            return []
        idx = self._index
        assert idx is not None
        id_to_node = idx.id_to_node
        places = idx.places
        prev = self._prev
        via_arr = self._via_arr
        nid = idx.node_to_id[node]
        sidx = nid * 3 + _BALL_TO_LEX[ball]
        found: list[tuple[Node, Node, str, int]] = []
        gone = 0.0
        dist_fn = math.dist
        cur_node = node
        cur_pt = places[nid]
        cur_ball = ball
        while gone < cells:
            nxt = prev[sidx]
            if nxt < 0:
                break
            nxt_nid = nxt // 3
            nxt_node = id_to_node[nxt_nid]
            nxt_pt = places[nxt_nid]
            found.append((cur_node, nxt_node, cur_ball, via_arr[sidx]))
            gone += dist_fn(cur_pt, nxt_pt)
            sidx = nxt
            cur_node = nxt_node
            cur_pt = nxt_pt
            cur_ball = _BALL_LEX[nxt - nxt_nid * 3]
        return found

    def condition(self, step: tuple[Node, Node, str, int]) -> Flight | Lift | None:
        """The physical condition for a chosen edge, apart from its cost kind."""
        start, end, _, kind = step
        name = self.ways.kinds[kind][0]
        if name == 'lift':
            return self.ways.lift_conditions[(start, end)]
        if name == 'flight':
            stored = self.ways.flight_conditions.get((start, end))
            if stored is not None:
                return stored
            x, h, z = self.place(start)
            tx, th, tz = self.place(end)
            time = math.sqrt(2.0 * (max(h - th, 0.0) + SAG) / GRAVITY)
            return Flight(math.hypot(tx - x, tz - z) / time)
        return None

    def ahead_kind(self, at: Point3, ball: str, cells: float) -> tuple:
        """The kind of the first step of the way ahead that is no roll on
        open ground: what an option taken here has to get past."""
        for _, _, _, kind in self.steps(at, ball, cells):
            if self.ways.kinds[kind] != ('roll', 'open'):
                return self.ways.kinds[kind]
        return ('roll', 'open')

    def learn(
        self, at: Point3, ball: str, cells: float, ended: Point3, failed: float = 0.0
    ) -> None:
        """Takes in what a try along the way from at came to: it ended at
        ended, having failed there (lost the ball, or got no further) by
        failed, or not (0).  The steps it got past are counted won, each for
        its kind; the one it failed at, lost, and it and the steps about it
        cost more here from now on.  The costs are worked out again once
        enough is blamed."""
        steps = self.steps(at, ball, cells)
        if not steps:
            return
        places = [self.place(s[0]) for s in steps]
        use_y = min(abs(p[1] + BALL_UP - ended[1]) for p in places) <= 6.0
        near = min(
            range(len(steps)),
            key=lambda n: (
                math.hypot(places[n][0] - ended[0], places[n][2] - ended[2])
                + (abs(places[n][1] + BALL_UP - ended[1]) * 0.75 if use_y else 0.0)
            ),
        )
        if failed:
            # Never credit a gap jump as won if the ball fell below its landing nearby.
            for m in range(max(0, near - 2), near):
                u, v = places[m], self.place(steps[m][1])
                if math.dist(u, v) > 2.5 and ended[1] < v[1] - 1.5:
                    near = m
                    break
        passed = steps[:near] if not failed else steps[: max(0, near - 1)]
        for _, _, with_, kind in passed:
            self.book.step(with_, self.ways.kinds[kind], True)
        for spot, with_ in {(self.spot(step), with_) for _, step, with_, _ in passed}:
            self.places.setdefault((spot, with_), [0, 0])[0] += 1
        if not failed:
            return
        about = steps[max(0, near - 1) : near + BLAME_STEPS - 1]
        # of the steps about where it failed, the first that is more than a roll
        at_fault = next(
            (s for s in about if self.ways.kinds[s[3]][0] != 'roll'), about[min(1, len(about) - 1)]
        )
        self.book.step(at_fault[2], self.ways.kinds[at_fault[3]], False)
        self.places.setdefault((self.spot(at_fault[1]), at_fault[2]), [0, 0])[1] += 1
        for node, step, with_, _ in about:
            self.extra[(node, step, with_)] += failed
        self.blamed += failed
        # (the longer the search has gone on, the further apart: a long one learns slowly)
        if self.blamed >= SETTLE_AT and self.tries - self.settled >= max(
            SETTLE_TRIES, self.tries // SETTLE_PART
        ):
            self.stale, self.blamed = True, 0.0
            self.version += 1
