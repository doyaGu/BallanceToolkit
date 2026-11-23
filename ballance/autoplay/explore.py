"""Finding a way through a sector by trying it in the game.

The static ground (terrain) falls apart into patches: the ground the ball
rolls over freely, each patch's cells joined by slopes the ball takes either
way.  Patches are joined by static steps the search already knows (a fall,
a step up) and by candidate links it can't judge: two patches near each
other across a gap, a rim, a groove or a halfpipe's side, which the ball may
or may not cross, with a run at it or without.  Each candidate is tried in
the game: the level's first reset point moved into the patch it starts from,
a little back from the edge, the ball (of a chosen kind) steered over it,
and the link taken as crossed when the ball comes to stand on the far patch.
What was tried is kept, for the level, in a JSON file.

The way through a sector is searched for lazily over (portal, ball) states:
the start, the goal, the ends of the links and the trafos.  A link not yet
tried costs what it would if it held; when the cheapest way uses links not
yet tried, those are tried (all at once), and the search goes again, till a
way of links all known to hold is found or none is left.
"""

from __future__ import annotations

import heapq
import json
import math
from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
from pathlib import Path
from typing import NamedTuple

from ..verify.play import steer_from
from .runner import Runner
from .search import clearance, find_path, nearest, neighbours
from .steer import SteerPoint, path_length, simplify
from .terrain import CELL, CLIMB, Terrain, centre

Node = tuple[int, int, int]
REACH = 12  # cells: the furthest apart two patches are tried across, level or climbing
FALL_REACH = 22  # and with a fall of more than FALLING between them
FALLING = 3.0
RISE = 7.0  # the most a link may climb
DROP = 24.0  # and fall
SMALL = 2  # patches of fewer cells than this are left out (slivers)
RUN_UP = 7  # cells back from a link's start the ball is put
SPAWN_LIFT = 3.6  # how far above the floor the reset point goes (the ball sits 1.6 under it)
ARRIVE = 2.5  # the ball comes this near a link's end
HEIGHT = (0.5, 4.5)  # the ball's middle stands this far above the floor it rolls on
SWITCH_COST = 15.0  # a trafo taken
LINK_COST = 10.0  # a link crossed, more than its length
BALLS = ('Wood', 'Stone', 'Paper')
OFFSETS = (0.0, 1.5, -1.5)  # crossings tried beside a link, to its left
ALTERNATIVES = 3  # candidate links kept between two patches
ALTERNATIVE_APART = 2.5  # cells between their starts
LIFT_REACH = 14  # cells: how far from a fan the ground it lifts the ball to may be
LIFT_RISE = (3.0, 45.0)  # how much higher it is
FLAME_UNDER = 3.7  # a checkpoint stands this far under its reset point
TRAFO_CLEAR = 4.5  # how far a way keeps from a trafo not to be taken


def point(node: Node, ground: Terrain) -> tuple[float, float, float]:
    i, j, k = node
    return (centre(i), ground.layers[(i, j)][k], centre(j))


def spawn_moves(sector: int, at: tuple[float, float, float]) -> list[tuple]:
    """The moves that make sector's ball start at at (on the floor there):
    its reset point above it, and the checkpoint before it, which the ball
    then stands on at once, under that."""
    x, y, z = at
    moves = [(f'PR_Resetpoint_{sector:02d}', x, y + SPAWN_LIFT, z)]
    if sector > 1:
        moves.append((f'PC_TwoFlames_{sector - 1:02d}', x, y + SPAWN_LIFT - FLAME_UNDER, z))
    return moves


@dataclass
class Patches:
    of: dict[Node, int]
    members: list[list[Node]]


def patches(ground: Terrain) -> Patches:
    """The ground's patches: nodes joined by slopes either way (rolls to an
    adjacent cell within CLIMB)."""
    of: dict[Node, int] = {}
    members: list[list[Node]] = []
    for (i, j), hs in ground.layers.items():
        for k in range(len(hs)):
            start = (i, j, k)
            if start in of:
                continue
            pid = len(members)
            of[start] = pid
            stack, group = [start], [start]
            while stack:
                a, b, c = stack.pop()
                h = ground.layers[(a, b)][c]
                for di in (-1, 0, 1):
                    for dj in (-1, 0, 1):
                        if not di and not dj:
                            continue
                        for kk, hh in enumerate(ground.layers.get((a + di, b + dj), [])):
                            n = (a + di, b + dj, kk)
                            if abs(hh - h) <= CLIMB and n not in of:
                                of[n] = pid
                                stack.append(n)
                                group.append(n)
            members.append(group)
    return Patches(of, members)


@dataclass(frozen=True)
class Link:
    a: Node
    b: Node
    static: bool  # a step the search knows, not tried
    lift: float | None = None  # up a fan's air: the height to be carried to over a

    @property
    def key(self) -> str:
        up = '^' if self.lift is not None else '>'
        return f'{self.a[0]},{self.a[1]},{self.a[2]}{up}{self.b[0]},{self.b[1]},{self.b[2]}'


def links(
    ground: Terrain, parts: Patches, lifts: list[tuple[float, float, float]] = ()
) -> list[Link]:
    """The static steps between patches, one a pair of patches (the
    cheapest), the candidate links across gaps, ALTERNATIVES a pair (the
    nearest, a climb counting twice, from starts apart), and the ways up
    the fans at lifts: from the ground at a fan to each patch above within
    LIFT_REACH of it."""
    big = {p for p, m in enumerate(parts.members) if len(m) >= SMALL}
    static: dict[tuple[int, int], tuple[float, Link]] = {}
    for node, pa in parts.of.items():
        if pa not in big:
            continue
        for m, cost in neighbours(ground, node):
            pb = parts.of.get(m)
            if pb is None or pb == pa or pb not in big:
                continue
            if (pa, pb) not in static or cost < static[(pa, pb)][0]:
                static[(pa, pb)] = (cost, Link(node, m, True))
    by_cell: dict[tuple[int, int], list[Node]] = {}
    for node, p in parts.of.items():
        if p in big:
            by_cell.setdefault(node[:2], []).append(node)
    border = []
    for node, p in parts.of.items():
        if p not in big:
            continue
        i, j, _ = node
        if any(
            not any(parts.of.get(n) == p for n in by_cell.get((i + di, j + dj), []))
            for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1))
        ):
            border.append(node)
    # for each pair of patches, the best link from each border node
    candidate: dict[tuple[int, int], dict[Node, tuple[float, Link]]] = {}
    for node in border:
        pa = parts.of[node]
        i, j, _ = node
        h = point(node, ground)[1]
        for di in range(-FALL_REACH, FALL_REACH + 1):
            for dj in range(-FALL_REACH, FALL_REACH + 1):
                d = math.hypot(di, dj)
                if d > FALL_REACH or d < 1:
                    continue
                for m in by_cell.get((i + di, j + dj), []):
                    pb = parts.of[m]
                    if pb == pa or (pa, pb) in static:
                        continue
                    dh = point(m, ground)[1] - h
                    if not -DROP <= dh <= RISE or (d > REACH and dh >= -FALLING):
                        continue
                    score = d + 2 * max(dh, 0.0)
                    best = candidate.setdefault((pa, pb), {})
                    if node not in best or score < best[node][0]:
                        best[node] = (score, Link(node, m, False))
    up: dict[tuple[int, int], tuple[float, Link]] = {}
    for fan in lifts:
        base = nearest(ground, fan)
        if base is None or parts.of[base] not in big:
            continue
        pa = parts.of[base]
        h = point(base, ground)[1]
        i, j = math.floor(fan[0] / CELL), math.floor(fan[2] / CELL)
        for di in range(-LIFT_REACH, LIFT_REACH + 1):
            for dj in range(-LIFT_REACH, LIFT_REACH + 1):
                d = math.hypot(di, dj)
                if d > LIFT_REACH:
                    continue
                for m in by_cell.get((i + di, j + dj), []):
                    pb = parts.of[m]
                    top = point(m, ground)[1]
                    if pb == pa or not LIFT_RISE[0] <= top - h <= LIFT_RISE[1]:
                        continue
                    if (pa, pb) not in up or d < up[(pa, pb)][0]:
                        up[(pa, pb)] = (d, Link(base, m, False, top + 3.0))
    chosen = []
    for best in candidate.values():
        # the best few, from starts apart: a way across one side may be
        # blocked where the other side's is not
        kept: list[Link] = []
        for _, link in sorted(best.values(), key=lambda sl: sl[0]):
            if all(math.dist(link.a[:2], k.a[:2]) >= ALTERNATIVE_APART for k in kept):
                kept.append(link)
                if len(kept) == ALTERNATIVES:
                    break
        chosen += kept
    return (
        [link for _, link in static.values()]
        + chosen
        + [link for _, link in up.values()]
    )


@dataclass
class Trial:
    held: bool
    rush: bool
    note: str = ''
    offset: float = 0.0  # how far the crossing went beside the link, to its left


def crossing(link: Link, ground: Terrain, offset: float = 0.0):
    """The link's ends, moved offset to its left (a way past something that
    stands on one side of it)."""
    a, b = point(link.a, ground), point(link.b, ground)
    d = math.hypot(b[0] - a[0], b[2] - a[2]) or 1.0
    lx, lz = -(b[2] - a[2]) / d * offset, (b[0] - a[0]) / d * offset
    return (a[0] + lx, a[1], a[2] + lz), (b[0] + lx, b[1], b[2] + lz)


@dataclass
class Explorer:
    """Tries links for one level, keeping what it found in store."""

    ground: Terrain
    parts: Patches
    runner: Runner
    store: Path
    workers: int = 12
    log: Callable[[str], None] = print
    trials: dict[str, dict[str, Trial]] = field(default_factory=dict)
    # In a world a mechanism has been moved in, links are tried from the
    # sector's start: lead is the way there (what was done first), ending
    # at lead_end, with the sector's start ball
    lead: list[SteerPoint] | None = None
    lead_end: Node | None = None
    lead_ball: str | None = None  # the ball at lead_end
    lead_start: str | None = None  # the ball the sector starts with

    def __post_init__(self) -> None:
        self.clear = clearance(self.ground)
        if self.store.is_file():
            data = json.loads(self.store.read_text(encoding='utf-8'))
            for key, by_ball in data.items():
                self.trials[key] = {b: Trial(**t) for b, t in by_ball.items()}

    def save(self) -> None:
        data = {k: {b: t.__dict__ for b, t in v.items()} for k, v in self.trials.items()}
        self.store.write_text(json.dumps(data, indent=0), encoding='utf-8')

    def follow(self, points: list[SteerPoint], end: Node, ball: str, start_ball: str) -> None:
        """Try links from the sector's start along points (ending at end
        with ball, the sector started with start_ball); none: from the
        links' own run-ups."""
        if not points:
            self.lead = None
            return
        self.lead, self.lead_end = list(points), end
        self.lead_ball, self.lead_start = ball, start_ball

    def known(self, link: Link, ball: str, sector: int) -> Trial | None:
        if link.static:
            return Trial(True, False, 'static')
        return self.trials.get(link.key, {}).get(f'{ball}@{sector}')

    # ---- one link, in the game ----

    def spawn_for(self, link: Link) -> Node:
        """A node of the link's start patch RUN_UP cells back from its start,
        or as far back as the patch goes."""
        ax, _, az = point(link.a, self.ground)
        bx, _, bz = point(link.b, self.ground)
        length = math.hypot(bx - ax, bz - az) or 1.0
        ux, uz = (ax - bx) / length, (az - bz) / length
        pa = self.parts.of[link.a]
        best = link.a
        for step in range(1, RUN_UP + 1):
            i, j = math.floor(ax + ux * step), math.floor(az + uz * step)
            here = [
                (i, j, k)
                for k in range(len(self.ground.layers.get((i, j), [])))
                if self.parts.of.get((i, j, k)) == pa
            ]
            if not here:
                break
            best = here[0]
        return best

    def try_link(
        self, link: Link, ball: str, sector: int, rush: bool, offset: float = 0.0
    ) -> bool:
        """The link tried in sector (whose mechanisms are then live): the
        sector's start moved to the run-up, or after the lead."""
        s = point(self.spawn_for(link), self.ground)
        a, b = crossing(link, self.ground, offset)
        d = math.hypot(b[0] - a[0], b[2] - a[2]) or 1.0
        past = (b[0] + (b[0] - a[0]) / d * 3, b[2] + (b[2] - a[2]) / d * 3)
        points = [
            SteerPoint(s[0], s[2]),
            SteerPoint(a[0], a[2], y=link.lift, hold=-1 if rush and link.lift is None else 0),
            SteerPoint(b[0], b[2], hold=-1 if rush else 0),
            SteerPoint(*past),
        ]
        moves = spawn_moves(sector, s)
        rise = (link.lift - a[1]) if link.lift is not None else 0.0
        frames = (
            steer_from(sector) + 120 + int((math.dist(s, a) + d + 3 * rise) / 0.15) + 240
        )
        if self.lead is not None:
            if ball != self.lead_ball:
                return False  # from the start, the ball is what the lead makes it
            path = find_path(self.ground, self.clear, self.lead_end, self.spawn_for(link))
            walk = simplify(path)[1:] if path else []
            points = self.lead + walk + points[1:]
            moves = []
            frames = steer_from(sector) + int(path_length(points) / 0.12) + 600
        start_ball = self.lead_start if self.lead is not None else ball
        out = self.runner.run(points, sector, start_ball, frames, moves=moves)
        arrived = None
        for frame, where, _, _ in out.trace:
            if (
                math.hypot(where[0] - b[0], where[2] - b[2]) < ARRIVE
                and HEIGHT[0] <= where[1] - b[1] <= HEIGHT[1]
            ):
                arrived = frame
                break
        if arrived is None or any(f >= out.start for f, _, _ in out.falls):
            return False
        last = out.trace[-1][1]
        return math.hypot(last[0] - b[0], last[2] - b[2]) < 8 and abs(last[1] - b[1]) < 5

    def trial(self, link: Link, ball: str, sector: int) -> Trial:
        for offset in OFFSETS:
            for rush in (False, True):
                if self.try_link(link, ball, sector, rush, offset):
                    return Trial(True, rush, offset=offset)
        return Trial(False, False)

    def try_all(self, wanted: list[tuple[Link, str]], sector: int) -> None:
        wanted = [(link, b) for link, b in wanted if self.known(link, b, sector) is None]
        if not wanted:
            return
        self.log(f'  trying {len(wanted)} links')
        with ThreadPoolExecutor(self.workers) as pool:
            results = list(pool.map(lambda lb: self.trial(lb[0], lb[1], sector), wanted))
        for (link, ball), result in zip(wanted, results):
            self.trials.setdefault(link.key, {})[f'{ball}@{sector}'] = result
            a, b = point(link.a, self.ground), point(link.b, self.ground)
            way = 'up' if link.lift else '->'
            self.log(
                f'    {ball:5} ({a[0]:.0f},{a[1]:.0f},{a[2]:.0f}) {way} '
                f'({b[0]:.0f},{b[1]:.0f},{b[2]:.0f}): '
                + ('holds' + (' with a run' if result.rush else '') if result.held else 'fails')
            )
        self.save()


class Step(NamedTuple):
    """A link crossed or a trafo taken."""

    kind: str  # 'link' or 'trafo'
    a: Node  # from
    b: Node  # to
    ball: str  # the ball the link is crossed with, or the trafo turns it into
    rush: bool = False  # crossed with a run
    link: Link | None = None
    offset: float = 0.0  # crossed this far to the link's left

    def __str__(self) -> str:
        marks = ('!' if self.rush else '') + ('^' if self.link and self.link.lift else '')
        return f'{self.kind[0]}{marks}:{self.ball}'


@dataclass
class Way:
    """A way through a sector: the steps in turn."""

    steps: list[Step]
    cost: float


def find_way(
    explorer: Explorer,
    all_links: list[Link],
    start: Node,
    goal: Node,
    ball: str,
    trafos: dict[str, Node],
    sector: int,
    rounds: int = 40,
    banned: set[tuple[str, str]] = frozenset(),
    want_ball: str | None = None,
) -> Way | None:
    """The cheapest way from start to goal over links known to hold, trying
    the links it would use as it goes."""
    ground, parts = explorer.ground, explorer.parts
    by_patch_out: dict[int, list[Link]] = {}
    for link in all_links:
        by_patch_out.setdefault(parts.of[link.a], []).append(link)
    trafo_at: dict[int, list[tuple[str, Node]]] = {}
    for name, node in trafos.items():
        kind = name.split('_')[2]
        trafo_at.setdefault(parts.of[node], []).append((kind, node))
    goal_patch = parts.of[goal]
    for _ in range(rounds):
        # Dijkstra over (node, ball): node a portal (start, link end, trafo)
        best: dict[tuple[Node, str], float] = {(start, ball): 0.0}
        back: dict[tuple[Node, str], tuple] = {}
        queue = [(0.0, start, ball)]
        found = None
        while queue:
            cost, node, b = heapq.heappop(queue)
            if cost > best.get((node, b), math.inf):
                continue
            pa = parts.of[node]
            here = point(node, ground)
            if pa == goal_patch and (want_ball is None or b == want_ball):
                there = point(goal, ground)
                total = cost + math.dist(here, there)
                if found is None or total < found[0]:
                    found = (total, node, b)
                continue
            moves = []
            for link in by_patch_out.get(pa, []):
                if (link.key, b) in banned:
                    continue
                trial = explorer.known(link, b, sector)
                if trial is not None and not trial.held:
                    continue
                a, e = point(link.a, ground), point(link.b, ground)
                step = math.dist(here, a) + math.dist(a, e) + (0 if link.static else LINK_COST)
                moves.append((step, link.b, b, ('link', link)))
            for kind, tnode in trafo_at.get(pa, []):
                if kind != b:
                    moves.append(
                        (math.dist(here, point(tnode, ground)) + SWITCH_COST, tnode, kind,
                         ('trafo', tnode))
                    )
            for step, n, nb, how in moves:
                total = cost + step
                if total < best.get((n, nb), math.inf):
                    best[(n, nb)] = total
                    back[(n, nb)] = (node, b, how)
                    heapq.heappush(queue, (total, n, nb))
        if found is None:
            return None
        _, node, b = found
        steps = []
        state = (node, b)
        while state in back:
            prev_node, prev_ball, how = back[state]
            if how[0] == 'link':
                link = how[1]
                trial = explorer.known(link, prev_ball, sector)
                steps.append(Step(
                    'link', link.a, link.b, prev_ball, bool(trial and trial.rush), link,
                    trial.offset if trial else 0.0,
                ))
            else:
                steps.append(Step('trafo', prev_node, how[1], state[1]))
            state = (prev_node, prev_ball)
        steps.reverse()
        untried = [
            (s.link, s.ball)
            for s in steps
            if s.kind == 'link' and explorer.known(s.link, s.ball, sector) is None
        ]
        if not untried:
            return Way(steps, found[0])
        explorer.try_all(untried, sector)
    return None


def route(
    explorer: Explorer,
    way: Way,
    start: Node,
    goal: Node,
    trafos: dict[str, Node],
    ball: str,
) -> list[SteerPoint]:
    """The way as the autopilot's points: within each patch the path the
    search finds, keeping clear of the trafos not to be taken."""
    ground = explorer.ground
    clear = clearance(ground)
    trafo_points = {name: point(n, ground) for name, n in trafos.items()}
    points: list[SteerPoint] = []
    at = start

    def walk(a: Node, b: Node, keep_ball: str | None, aim: Node | None) -> None:
        avoid = [
            trafo_points[name] for name, n in trafos.items()
            if n != aim and (keep_ball is None or name.split('_')[2] != keep_ball)
        ]
        ends = [point(a, ground), point(b, ground)]
        saved = {}
        for x, _, z in avoid:
            if any(math.hypot(e[0] - x, e[2] - z) < TRAFO_CLEAR + 1 for e in ends):
                continue  # one the way starts or ends on can't be kept clear of
            for cell in [
                c for c in ground.layers
                if math.hypot(centre(c[0]) - x, centre(c[1]) - z) < TRAFO_CLEAR
            ]:
                saved[cell] = ground.layers.pop(cell)
        try:
            path = find_path(ground, clear, a, b)
        finally:
            ground.layers.update(saved)
        if path is None:
            ax, _, az = point(a, ground)
            bx, _, bz = point(b, ground)
            found = [SteerPoint(ax, az), SteerPoint(bx, bz)]
        else:
            found = simplify(path)
        points.extend(found if not points else found[1:])

    for kind, a, b, after, rush, link, offset in way.steps:
        if kind == 'trafo':
            walk(at, b, ball, b)
            at, ball = b, after
            continue
        walk(at, a, after, None)
        (ax, _, az), (bx, _, bz) = crossing(link, ground, offset)
        if link.lift is not None or offset or rush:
            points.append(
                SteerPoint(ax, az, y=link.lift, hold=-1 if rush and link.lift is None else 0)
            )
        points.append(SteerPoint(bx, bz, hold=-1 if rush else 0))
        at, ball = b, after
    walk(at, goal, ball, None)
    return points
