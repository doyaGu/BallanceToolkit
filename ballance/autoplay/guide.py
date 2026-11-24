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

import heapq
import math
from collections import defaultdict, deque

import numpy as np

from .book import Book
from .search import CLIMB, Node, nearest, neighbours
from .terrain import CELL, Terrain, centre

Point3 = tuple[float, float, float]
BALLS = ('Wood', 'Stone', 'Paper')
GRAVITY = 0.018  # a frame, a frame: how the ball falls (measured)
EASY = 0.3  # units a frame: a speed the ball has anywhere
FASTEST = 0.75  # the most it is taken to fly off an edge at
# and by each: flat out on level ground a wood or stone ball comes to about 0.55 a frame and
# paper to 0.45 (measured); a little more is left for a run down a slope to an edge
TOP_SPEED = {'Wood': 0.6, 'Stone': 0.6, 'Paper': 0.5}
DOUBT = 200.0  # losses taken before any is seen, a unit a frame a flight asks beyond TOP_SPEED
SAG = 1.0  # a ball this far under an edge as it comes to it still gets on
FLIGHT = 36  # cells: the furthest a flight is followed
RAYS = 16  # the directions flights are followed in
FLIGHT_COST = 6.0  # a flight, more than its length
OVERHEAD = 6.0  # ground this much higher than a flight's start is over it, not in its way
SPEED_COST = 80.0  # a unit a frame faster than EASY it needs
LEVEL = 1.0  # ground this near in height beside a node goes on from it
LIFT_REACH = 14  # cells: how far from a fan the ground it lifts the ball to may be
LIFT_RISE = (3.0, 45.0)  # how much higher it is
LIFT_COST = 20.0
SWITCH_COST = 15.0  # a trafo taken
TRAFO_REACH = 1.6  # a node this near a trafo is on it
AT_FAN = 2.5
UNKNOWN_COST = (40.0, 3.0, 6.0)  # a break crossed somehow: at least, a cell, a unit climbed
BREAKS = 24  # the most breaks crossed so
BY_PART = 12.0  # a break this near a part that moves is crossed by it
PUSH_COST = 10.0  # a step where a part that moves stands in the way
BALL_UP = 2.0  # the ball's middle above the floor it rolls on
OFF_GROUND = (12, 3.0)  # cells a ball off the ground counts from a node within; a cell's cost
BLAME_STEPS = 4  # the steps ahead of a failure that are blamed for it
SETTLE_AT = 60.0  # blame enough to work the costs out again
SETTLE_TRIES = 160  # tries of the search between two workings out of the costs
WIDE = (1.3, 150.0)  # costs are worked out as far as the start's, times this and more
FALLS = (1, 2, 5, 10, 20, 40)  # the bands falls are told apart by
NOWHERE = 1e6  # the cost from where no way is known, before how far off the goal is


def _band(value: float, bands: tuple) -> float:
    """The first of bands a value is not over (the last, if over all)."""
    return next((b for b in bands if value <= b), bands[-1])


class Ways:
    """What a ball may do on a ground: to each node, the nodes it is come to
    from, at what cost and by which kind of step (back; lifts for paper
    alone), the ball a node changes it to (switch), and the nodes at the
    ground's edges (rim)."""

    def __init__(
        self, ground: Terrain, fans: list[Point3] = (), trafos: dict[str, Point3] | None = None,
        in_way: dict[Node, str] | None = None, on_top: dict[Node, str] | None = None,
        loose: list[tuple[str, Point3]] = (),
    ) -> None:
        """in_way and on_top: the nodes a part that moves stands in the way
        of, and those on one (space.ground_with), by the part's kind; loose:
        those parts, kind and place."""
        self.ground, self.loose = ground, list(loose)
        in_way, on_top = in_way or {}, on_top or {}
        self.switch: dict[Node, str] = {}
        for name, at in (trafos or {}).items():
            kind = name.split('_')[2]
            for (i, j), heights in ground.layers.items():
                if math.hypot(centre(i) - at[0], centre(j) - at[2]) < TRAFO_REACH:
                    for k, h in enumerate(heights):
                        if abs(h - at[1]) < 4.0:
                            self.switch[(i, j, k)] = kind
        self.kinds: list[tuple] = []
        self._kinds: dict[tuple, int] = {}
        self.back: dict[Node, list[tuple[Node, float, int]]] = defaultdict(list)
        self.lifts: dict[Node, list[tuple[Node, float, int]]] = defaultdict(list)
        layers = ground.layers
        width: dict[Node, int] = {}
        for (i, j), heights in layers.items():
            for k, h in enumerate(heights):
                level = sum(
                    any(abs(hh - h) <= LEVEL for hh in layers.get((i + di, j + dj), []))
                    for di in (-1, 0, 1) for dj in (-1, 0, 1) if di or dj
                )
                width[(i, j, k)] = self.kind(
                    ('roll', 'open' if level == 8 else 'edge' if level >= 5 else 'narrow')
                )
        for (i, j), heights in layers.items():
            for k, h in enumerate(heights):
                for step, cost in neighbours(ground, (i, j, k)):
                    rise = layers[step[:2]][step[2]] - h
                    if step in in_way:
                        kind, cost = self.kind(('push', in_way[step])), cost + PUSH_COST
                    elif step in on_top:
                        kind = self.kind(('ride', on_top[step]))
                    elif rise > CLIMB:
                        kind = self.kind(('climb', min(3, math.ceil(rise))))
                    elif rise < -CLIMB:
                        kind = self.kind(('fall', _band(-rise, FALLS)))
                    else:
                        kind = width[step]
                    self.back[step].append(((i, j, k), cost, kind))
        self.rim: set[Node] = set()
        for node, step, cost, speed, fall in self._flights():
            kind = self.kind(('flight', math.ceil(speed * 10) / 10, _band(fall, FALLS)))
            self.back[step].append((node, cost, kind))
        for fan in fans:
            self._lift(fan)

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
        return (centre(node[0]), self.ground.layers[node[:2]][node[2]], centre(node[1]))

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
            reach = np.arange(2, FLIGHT + 1)
            for first in range(0, len(rim), 2000):
                part = rim[first : first + 2000]
                ti = np.floor(
                    (x[part, None, None] + reach[None, None, :] * dx[None, :, None]) / CELL
                ).astype(np.int64)
                tj = np.floor(
                    (z[part, None, None] + reach[None, None, :] * dz[None, :, None]) / CELL
                ).astype(np.int64)
                row = rows(ti, tj)  # node, ray, reach
                there = table[row]  # node, ray, reach, layer
                fall = h[part, None, None, None] - there
                time = np.sqrt(2.0 * (np.maximum(fall, 0.0) + SAG) / GRAVITY)
                speed = reach[None, None, :, None] / time
                # ground standing higher than where it left, and not far overhead, is in its way
                wall = ((fall < -0.5) & (fall > -OVERHEAD)).any(axis=3)
                clear = ~np.logical_or.accumulate(wall, axis=2)[:, :, :, None]
                lands = (
                    (fall > -0.5) & (speed <= FASTEST) & clear & open_[part][:, :, None, None]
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
                    v = reach[c] / np.sqrt(2.0 * (np.maximum(f, 0.0) + SAG) / GRAVITY)
                    cost = reach[c] * CELL + FLIGHT_COST + SPEED_COST * np.maximum(0.0, v - EASY)
                    r = row[a, b, c]
                    for n, rr, kk, cc, vv, ff in zip(part[a], r, layer[a, b, c], cost, v, f):
                        yield (
                            (int(i[n]), int(j[n]), int(nk[n])),
                            (int(ci[rr]), int(cj[rr]), int(kk)),
                            float(cc),
                            float(vv),
                            max(0.0, float(ff)),
                        )
                    any_[a, b, c] = False

    def _lift(self, fan: Point3) -> None:
        layers = self.ground.layers
        fi, fj = math.floor(fan[0] / CELL), math.floor(fan[2] / CELL)
        feet = [
            (i, j, k)
            for (i, j), heights in layers.items()
            if math.hypot(centre(i) - fan[0], centre(j) - fan[2]) < AT_FAN
            for k, h in enumerate(heights)
            if abs(h - fan[1]) < 4.0
        ]
        for di in range(-LIFT_REACH, LIFT_REACH + 1):
            for dj in range(-LIFT_REACH, LIFT_REACH + 1):
                for k, h in enumerate(layers.get((fi + di, fj + dj), [])):
                    if LIFT_RISE[0] <= h - fan[1] <= LIFT_RISE[1]:
                        for foot in feet:
                            self.lifts[(fi + di, fj + dj, k)].append(
                                (foot, LIFT_COST + math.hypot(di, dj) * CELL, self.kind(('lift',)))
                            )


class Guide:
    def __init__(
        self,
        ways: Ways | Terrain,
        goal: Point3,
        fans: list[Point3] = (),
        trafos: dict[str, Point3] | None = None,
        book: Book | None = None,
        *,
        flight_doubt: float = DOUBT,
    ) -> None:
        self.ways = ways if isinstance(ways, Ways) else Ways(ways, fans, trafos)
        self.book = book or Book()
        self.flight_doubt = flight_doubt
        self.ground, self.goal = self.ways.ground, goal
        self.switch, self.back, self.lifts = self.ways.switch, self.ways.back, self.ways.lifts
        self.goal_node = nearest(self.ground, goal, 30)
        self.unknown: dict[Node, list[tuple[Node, float, int]]] = defaultdict(list)  # breaks
        self.via: dict[tuple[Node, str], int] = {}  # the kind of each state's step toward the goal
        self.extra: dict[tuple[Node, Node, str], float] = defaultdict(float)
        self.cost: dict[tuple[Node, str], float] = {}
        self.toward: dict[tuple[Node, str], tuple[Node, str]] = {}
        self.stale, self.blamed, self.version = True, 0.0, 0
        self.origin: tuple[Node, str] | None = None
        self.tries, self.settled = 0, 0  # the search's tries now, and when costs were worked out

    def _settle(self) -> None:
        """The costs to the goal, from it backwards."""
        self.cost, self.toward, self.via, self.stale = {}, {}, {}, False
        # a flight faster than the ball goes by itself is doubted, by how much faster: what
        # gives it the speed (a slope, a pusher) is not known here, but a win shows it
        price = {
            ball: [
                self.book.price(
                    ball, kind,
                    self.flight_doubt * max(0.0, kind[1] - TOP_SPEED[ball])
                    if kind[0] == 'flight' else 0.0,
                )
                for kind in self.ways.kinds
            ]
            for ball in BALLS
        }
        self.settled = self.tries
        if self.goal_node is None:
            return
        queue = []
        for ball in BALLS:
            kind = self.switch.get(self.goal_node)
            if kind is None or kind == ball:
                self.cost[(self.goal_node, ball)] = 0.0
                queue.append((0.0, self.goal_node, ball))
        heapq.heapify(queue)
        most = math.inf
        while queue:
            cost, node, ball = heapq.heappop(queue)
            if cost > self.cost.get((node, ball), math.inf):
                continue
            if cost > most:
                break
            if (node, ball) == self.origin:
                most = cost * WIDE[0] + WIDE[1]
            # onto a trafo's node the ball comes as any, and is its kind there
            came_as = BALLS if self.switch.get(node) == ball else (ball,)
            if node in self.switch and self.switch[node] != ball:
                continue
            steps, crossed = self.back.get(node, []), self.unknown.get(node, [])
            for before in came_as:
                switched = SWITCH_COST if before != ball else 0.0
                lifted = self.lifts.get(node, []) if before == 'Paper' else []
                dear = price[before]
                for source in (steps, lifted, crossed):
                    for prior, length, kind in source:
                        if prior in self.switch and self.switch[prior] != before:
                            continue  # it is never there as that ball
                        total = (
                            cost + length + switched + dear[kind]
                            + self.extra.get((prior, node, before), 0.0)
                        )
                        if total < self.cost.get((prior, before), math.inf):
                            self.cost[(prior, before)] = total
                            self.toward[(prior, before)] = (node, ball)
                            self.via[(prior, before)] = kind
                            heapq.heappush(queue, (total, prior, before))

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
        onward: dict[Node, list[tuple[Node, bool]]] = defaultdict(list)  # and: as paper only
        for source, paper in ((self.back, False), (self.lifts, True)):
            for node, steps in source.items():
                for prior, _, _ in steps:
                    onward[prior].append((node, paper))
        for _ in range(BREAKS):
            self._settle()
            if self.origin in self.cost:
                return
            # what the start reaches, each node with the ball it is reached with
            near = {self.origin}
            queue = deque(near)
            while queue:
                node, ball = queue.popleft()
                for step, paper in onward.get(node, []):
                    state = (step, self.switch.get(step, ball))
                    if state not in near and (ball == 'Paper' or not paper):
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
            self.unknown[v].append((u, cost, self.ways.unknown(self.place(u), self.place(v))))
            onward[u].append((v, False))
            self.stale = True

    def node(self, at: Point3, reach: int = 3) -> Node | None:
        """The node the ball at a place is on, or nearest."""
        return nearest(self.ground, (at[0], at[1] - BALL_UP, at[2]), reach)

    def place(self, node: Node) -> Point3:
        return self.ways.place(node)

    def _from(self, at: Point3, ball: str) -> tuple[Node | None, float]:
        """The node a ball at a place counts from, and what it costs to get
        there: the one it is on, or, off the ground (in the air, on a
        mechanism), the one within OFF_GROUND it is cheapest to the goal by."""
        node = self.node(at)
        if node is not None and (node, ball) in self.cost:
            return node, 0.0
        i, j = math.floor(at[0] / CELL), math.floor(at[2] / CELL)
        best, reach = (None, math.inf), OFF_GROUND[0]
        for di in range(-reach, reach + 1):
            for dj in range(-reach, reach + 1):
                for k, h in enumerate(self.ground.layers.get((i + di, j + dj), [])):
                    known = self.cost.get(((i + di, j + dj, k), ball))
                    if known is not None:
                        off = OFF_GROUND[1] * math.dist(
                            at, (centre(i + di), h + BALL_UP, centre(j + dj))
                        )
                        if known + off < best[1]:
                            best = ((i + di, j + dj, k), known + off)
        return (best[0], best[1] - self.cost[(best[0], ball)]) if best[0] else (None, 0.0)

    def remaining(self, at: Point3, ball: str) -> float:
        """The cost to the goal from a place with a ball; past NOWHERE where
        no way is known."""
        if self.stale:
            self._settle()
        node, off = self._from(at, ball)
        if node is not None:
            return self.cost[(node, ball)] + off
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
        way, gone = [self.place(node)], 0.0
        while gone < cells and (node, ball) in self.toward:
            node, ball = self.toward[(node, ball)]
            gone += math.dist(way[-1], self.place(node))
            way.append(self.place(node))
        return way

    def steps(self, at: Point3, ball: str, cells: float) -> list[tuple[Node, Node, str, int]]:
        """The steps of the way from a place, as far as cells along it: from
        node, to node, the ball it is taken with, its kind."""
        if self.stale:
            self._settle()
        node, _ = self._from(at, ball)
        found, gone = [], 0.0
        while node is not None and gone < cells and (node, ball) in self.toward:
            step, then = self.toward[(node, ball)]
            found.append((node, step, ball, self.via[(node, ball)]))
            gone += math.dist(self.place(node), self.place(step))
            node, ball = step, then
        return found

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
        near = min(
            range(len(steps)),
            key=lambda n: math.hypot(
                self.place(steps[n][0])[0] - ended[0], self.place(steps[n][0])[2] - ended[2]
            ),
        )
        if not failed:
            for _, _, with_, kind in steps[:near]:
                self.book.step(with_, self.ways.kinds[kind], True)
            return
        for _, _, with_, kind in steps[: max(0, near - 1)]:
            self.book.step(with_, self.ways.kinds[kind], True)
        about = steps[max(0, near - 1) : near + BLAME_STEPS - 1]
        # of the steps about where it failed, the first that is more than a roll
        at_fault = next(
            (s for s in about if self.ways.kinds[s[3]][0] != 'roll'), about[min(1, len(about) - 1)]
        )
        self.book.step(at_fault[2], self.ways.kinds[at_fault[3]], False)
        for node, step, with_, _ in about:
            self.extra[(node, step, with_)] += failed
        self.blamed += failed
        if self.blamed >= SETTLE_AT and self.tries - self.settled >= SETTLE_TRIES:
            self.stale, self.blamed = True, 0.0
            self.version += 1
