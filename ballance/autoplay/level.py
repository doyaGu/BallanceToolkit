"""Playing an original level through with nothing told: sector by sector,
a way found by trying links (explore), the whole sector then played from its
start, and a failure repaired before the next try.

The ground is the level's floors and its mechanisms' parts (modules), with
the seams between floors filled; the fans are ways up.  A sector starts with
the ball the last ended with (the level's start ball first).  When the play
of a sector fails, near a link the way crossed, that link is banned for the
ball and the way searched again; inside a patch, the point the ball was
heading for is taken with a run; failing there again, the ground there is
taken out (a box, a wall the ground misses) and the patches made again.

A sector with no way, or none that plays through, is tried with what the
ball can do to its mechanisms (actions): each push that moves a part makes
a world of its own, the parts where the push left them, and sequences of up
to two pushes are tried in turn, those first after which the goal can be
reached at all.  The way then goes to each push's run-up with the ball it
wants, pushes, and goes on in the world after it; links tried in such a
world are tried from the sector's start, along the way so far.
"""

from __future__ import annotations

import math
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass, field
from pathlib import Path

from ..core.nmo import Nmo
from ..verify.play import steer_from
from ..view import scene as scenes
from .actions import Action, Actions
from .explore import Explorer, Link, Patches, find_way, links, patches, point, route
from .modules import NO_GROUND, PUSHABLE, fans, ground_parts, placed
from .runner import Outcome, Runner
from .search import nearest
from .steer import SteerPoint
from .terrain import Terrain, terrain

START_BALLS = {13: 'Stone'}  # Levelinit's AllLevel: every other level starts with wood
ATTEMPTS = 10
NEAR_LINK = 15.0  # a failure this near a link's end is that link's
TAKE_OUT = 3.5  # the ground taken out round a place the ball keeps failing at
NEAR_AIM = 6.0  # a point the ball keeps failing to get to this near is that place
OFF_GROUND = 30  # cells: how far from the balloon its ground may be
SECTOR_FRAMES = 12000
HEADROOM = 4.5  # a floor this little under another the ball can't roll on
AT_MECHANISM = 15.0  # a ball stuck this near a mechanism waits for something done to it
ACT_NEAR = 40.0  # mechanisms this near where the ball failed are pushed
PAIRED = 4  # the nearest this many are pushed in pairs too
AFTER_ACTIONS = 4  # repairs on the way after pushes
PUSH_AGAIN = 1  # a push short of what it did when tried is made again, this often
TOOK = 0.8  # short: its parts went less than this of as far
FLAT = 1.5  # a part no higher than this is ground only
SLID = 1.0  # a part a push moves this far sideways, and not up or down, slides aside


def tall(obj) -> bool:
    """A part that stands up, more than FLAT high (a frame, a stone, a box),
    which the ball runs into; a flatter one (a plate, a groove) it rolls on."""
    ys = [p[1] for t in obj.triangles for p in t.points]
    return bool(ys) and max(ys) - min(ys) > FLAT


@dataclass
class World:
    """The level with some mechanism parts moved: its ground and links, and
    the links tried in it."""

    ground: Terrain
    parts: Patches
    links: list[Link]
    explorer: Explorer

    def node(self, at, reach: int = 3):
        return nearest(self.ground, at, reach)

    def frontier(self, start, toward) -> tuple[float, float, float] | None:
        """The ground nearest toward that can be got to from start over all
        links (the untried ones taken to hold): where a way runs out."""
        if start is None:
            return None
        out: dict[int, list[int]] = {}
        for link in self.links:
            out.setdefault(self.parts.of[link.a], []).append(self.parts.of[link.b])
        seen = {self.parts.of[start]}
        queue = deque(seen)
        while queue:
            for nxt in out.get(queue.popleft(), []):
                if nxt not in seen:
                    seen.add(nxt)
                    queue.append(nxt)
        best = min(
            (n for p in seen for n in self.parts.members[p]),
            key=lambda n: math.hypot(point(n, self.ground)[0] - toward[0],
                                     point(n, self.ground)[2] - toward[2]),
        )
        return point(best, self.ground)

    def reaches(self, start, goal) -> bool:
        """Whether goal's patch can be got to from start's over all links,
        the untried ones taken to hold."""
        if start is None or goal is None:
            return False
        out: dict[int, list[int]] = {}
        for link in self.links:
            out.setdefault(self.parts.of[link.a], []).append(self.parts.of[link.b])
        seen = {self.parts.of[start]}
        queue = deque(seen)
        while queue:
            for nxt in out.get(queue.popleft(), []):
                if nxt not in seen:
                    seen.add(nxt)
                    queue.append(nxt)
        return self.parts.of[goal] in seen


@dataclass
class SectorResult:
    sector: int
    ball: str  # the ball it started with
    outcome: Outcome | None
    attempts: list[str] = field(default_factory=list)
    failed_at: tuple[float, float, float] | None = None  # where the last try went wrong

    @property
    def passed(self) -> bool:
        return self.outcome is not None and self.outcome.done


class LevelExplorer:
    def __init__(
        self, nmo: Nmo, game: Path, level: int, work: Path, log: Callable[[str], None] = print,
        workers: int = 12,
    ) -> None:
        self.nmo, self.game, self.level, self.log = nmo, game, level, log
        self.work, self.workers = work, workers
        path = game / '3D Entities' / 'Level' / f'Level_{level:02d}.NMO'
        self.path = path
        self.base = scenes.load(path, nmo, hidden=True)
        self.parts_placed = ground_parts(path, game, nmo)
        self.solid = [o for o in self.parts_placed if tall(o)]
        self.scene = self.base + self.parts_placed
        self.lifts = [f.at for f in fans(path, nmo)]
        self.ground: Terrain = terrain(
            self.scene, seams=True, headroom=HEADROOM, solids=self.solid,
            fine=self.parts_placed,
        )
        self.runner = Runner(nmo, game, level, work)
        self.parts: Patches = patches(self.ground)
        self.links: list[Link] = links(self.ground, self.parts, self.lifts)
        self.explorer = Explorer(
            self.ground, self.parts, self.runner, work / 'trials.json', workers, log
        )
        self.actions = Actions(
            game, nmo, self.ground, self.runner, work / 'actions.json', workers
        )
        # mechanism parts a push slides aside (a pusher's frame): the ball
        # shoves them on as it passes, so in a world after pushes they are
        # neither ground nor in the way
        self.soft: set[tuple[str, str]] = set()
        self.worlds: dict[frozenset, World] = {
            frozenset(): World(self.ground, self.parts, self.links, self.explorer)
        }
        names = sorted(self.ground.marks)
        self.resets = [n for n in names if n.startswith('PR_Resetpoint_')]
        flames = [n for n in names if n.startswith('PC_TwoFlames_')]
        self.goals = flames + [n for n in names if n.startswith('PE_Balloon_')][:1]
        self.actions.resets = {
            k: (self.ground.marks[r][0], self.ground.marks[r][2])
            for k, r in enumerate(self.resets, 1)
        }

    def remake(self, w: World) -> None:
        w.parts = patches(w.ground)
        w.links[:] = links(w.ground, w.parts, self.lifts)
        w.explorer.parts = w.parts
        if w.ground is self.ground:
            self.parts = w.parts

    def world(self, moved: dict) -> World:
        key = frozenset((k, tuple(round(v, 1) for v in d)) for k, d in moved.items())
        if key not in self.worlds:
            parts = ground_parts(self.path, self.game, self.nmo, moved)
            solid = [
                o for o in parts if tuple(o.name.split(':', 1)) not in self.soft and tall(o)
            ]
            shoved = [o for o in parts if tuple(o.name.split(':', 1)) in self.soft]
            ground = terrain(
                self.base + [o for o in parts if tuple(o.name.split(':', 1)) not in self.soft],
                seams=True, headroom=HEADROOM, solids=solid, shoved=shoved,
                fine=[o for o in parts if tuple(o.name.split(':', 1)) not in self.soft],
            )
            parts = patches(ground)
            found = links(ground, parts, self.lifts)
            store = self.work / f'trials_{len(self.worlds):03d}.json'
            explorer = Explorer(ground, parts, self.runner, store, self.workers, self.log)
            self.worlds[key] = World(ground, parts, found, explorer)
        return self.worlds[key]

    def trafos(self, ground: Terrain | None = None) -> dict:
        ground = ground or self.ground
        found = {
            n: nearest(ground, at)
            for n, at in ground.marks.items()
            if n.startswith('P_Trafo_')
        }
        return {n: v for n, v in found.items() if v is not None}

    def sector(self, k: int, ball: str) -> SectorResult:
        result = SectorResult(k, ball, None)
        w = self.worlds[frozenset()]
        start = w.node(self.ground.marks[self.resets[k - 1]], 4)
        self.pursue(result, w, [], start, ball, ball, k, f's{k}_a', at_mechanism_stop=True)
        return result

    def pursue(
        self,
        result: SectorResult,
        w: World,
        lead: list[SteerPoint],
        at,
        now: str,
        start_ball: str,
        k: int,
        name: str,
        at_mechanism_stop: bool = False,
        attempts: int = ATTEMPTS,
    ) -> bool:
        """From at (with the ball now, after lead) to the sector's goal in
        world w: a way found, the sector played from its start along lead
        and the way, and a failure after lead repaired, ATTEMPTS times."""
        goal_name = self.goals[k - 1]
        g = self.ground.marks[goal_name]
        banned: set[tuple[str, str]] = set()
        rushes: list[tuple[float, float]] = []
        last_where = None
        for attempt in range(attempts):
            goal = w.node(g, 4) or w.node(g, OFF_GROUND)
            if at is None or goal is None:
                result.attempts.append('start or goal off the ground')
                return False
            self.lead(w, lead, at, now, start_ball, 1 if lead else 0)
            trafos = self.trafos(w.ground)
            way = find_way(w.explorer, w.links, at, goal, now, trafos, k, banned=banned)
            if way is None:
                result.attempts.append('no way')
                result.failed_at = w.frontier(at, g)
                return False
            tail = route(w.explorer, way, at, goal, trafos, now)
            points = list(lead) + (tail[1:] if lead else tail)
            if goal_name.startswith('PE_'):
                points.append(SteerPoint(g[0], g[2]))
            for x, z in rushes:
                for p in points[len(lead):]:
                    if math.hypot(p.x - x, p.z - z) < 1.5:
                        p.hold = -1
            out = self.runner.run(points, k, start_ball, SECTOR_FRAMES, name=f'{name}{attempt}')
            result.outcome = out
            summary = ' '.join(
                f"{s[0][0]}{'!' if s[4] else ''}{'^' if s[5] is not None and s[5].lift else ''}"
                f':{s[3]}'
                for s in way.steps
            )
            result.attempts.append(f'{len(way.steps)} steps [{summary}]: {out}')
            self.log(f'  attempt {attempt}: {result.attempts[-1]}')
            if out.done:
                return True
            if not out.trace:
                return False
            where = (
                out.falls[0][1] if out.falls else out.stuck[1] if out.stuck else out.trace[-1][1]
            )
            result.failed_at = where
            index = out.falls[0][2] if out.falls else out.stuck[2] if out.stuck else out.furthest
            if index < len(lead):
                result.attempts.append('failed before the way began')
                return False
            near = [
                (min(math.dist(point(s[1], w.ground), where),
                     math.dist(point(s[2], w.ground), where)), s)
                for s in way.steps if s[0] == 'link' and not s[5].static
            ]
            near = [n for n in near if n[0] < NEAR_LINK]
            if near:
                _, s = min(near, key=lambda n: n[0])
                banned.add((s[5].key, s[3]))
                self.log(f'  banning the link at {point(s[1], w.ground)} for {s[3]}')
                continue
            if at_mechanism_stop and out.stuck and any(
                math.hypot(p.at[0] - where[0], p.at[2] - where[2]) < AT_MECHANISM
                for p in self.mechanisms(k)
                if p.kind not in PUSHABLE  # a box or a loose ball it shoves aside
            ):
                result.attempts.append(f'stuck at a mechanism: {out}')
                self.log('  stuck at a mechanism')
                return False
            if index < len(points) and (last_where is None or math.dist(last_where, where) > 6):
                last_where = where
                rushes.append((points[index].x, points[index].z))
                self.log(f'  a run at point {index}')
                continue
            # the ground it could not get onto: the point it was heading for,
            # when near, else where it stands
            out_at = where
            if index < len(points):
                aim = points[index]
                if math.hypot(aim.x - where[0], aim.z - where[2]) < NEAR_AIM:
                    out_at = (aim.x, where[1], aim.z)
            self.log(f'  taking the ground out at ({out_at[0]:.0f},{out_at[2]:.0f})')
            for cell in [
                c for c in w.ground.layers
                if math.hypot(c[0] + 0.5 - out_at[0], c[1] + 0.5 - out_at[2]) < TAKE_OUT
            ]:
                del w.ground.layers[cell]
            self.remake(w)
            at = w.node(point(at, w.ground) if at[:2] in w.ground.layers else where, 4)
            rushes, last_where = [], None
        return False

    def play(self, sectors: list[int] | None = None) -> list[SectorResult]:
        ball = START_BALLS.get(self.level, 'Wood')
        results = []
        for k in range(1, min(len(self.resets), len(self.goals)) + 1):
            if sectors and k not in sectors:
                continue
            self.log(f'== sector {k}: {self.resets[k - 1]} to {self.goals[k - 1]} as {ball}')
            result = self.sector(k, ball)
            if not result.passed:
                acted = self.with_actions(k, ball, result.failed_at)
                result.attempts += acted.attempts
                if acted.passed:
                    result = acted
            results.append(result)
            if result.passed and result.outcome.ball:
                ball = result.outcome.ball.replace('Ball_', '')
            if not result.passed:
                last = result.attempts[-1] if result.attempts else ''
                self.log(f'  sector {k} not passed: {last}')
        return results

    def with_actions(self, k: int, ball: str, near=None) -> SectorResult:
        result = SectorResult(k, ball, None)
        start = self.worlds[frozenset()].node(self.ground.marks[self.resets[k - 1]], 4)
        mechanisms = self.mechanisms(k)
        if near is not None:
            # those nearest where the ball failed first, and only those near it
            mechanisms.sort(key=lambda p: math.hypot(p.at[0] - near[0], p.at[2] - near[2]))
            mechanisms = [
                p for p in mechanisms
                if math.hypot(p.at[0] - near[0], p.at[2] - near[2]) < ACT_NEAR
            ] or mechanisms[:PAIRED]
        found: list[Action] = []
        for p in mechanisms:
            acts = self.actions.discover(p, k, self.mechanisms(k))
            self.log(f'  {p.name}: {len(acts)} pushes that move it')
            found += acts
        soft = {
            (a.instance, part)
            for a in found
            for part, (dx, dy, dz) in a.moved.items()
            if math.hypot(dx, dz) > SLID and abs(dy) < SLID
        }
        if not soft <= self.soft:
            self.soft |= soft
            self.worlds = {frozenset(): self.worlds[frozenset()]}
        paired = {p.name for p in mechanisms[:PAIRED]}
        sequences = [(a,) for a in found] + [
            (a, b) for a in found for b in found
            if a.instance != b.instance and a.instance in paired and b.instance in paired
        ]
        for number, seq in enumerate(sequences):
            # only whether the first push can be got to: where a push leaves
            # the ball and the parts is known once it is made
            first = self.worlds[frozenset()]
            if not first.reaches(start, first.node(seq[0].spawn)):
                continue
            label = ' then '.join(f'{a.instance} {a.part} {a.side} with {a.ball}' for a in seq)
            self.log(f'  trying {label}')
            why = self.act_through(result, k, ball, seq, start, f's{k}_act{number:02d}')
            if why is not None:
                result.attempts.append(f'{label}: {why}')
                self.log(f'  {label}: {why}')
            elif result.passed:
                return result
        return result

    def act_through(self, result: SectorResult, k: int, ball: str, seq, start, name: str):
        """The sequence played step by step from the sector's start: the way
        to each push planned in the world as the last run left it, the run
        made again up to the push's end, and where the mechanisms and the
        ball ended read back (the game being deterministic, the whole run
        does the same up to there); then on to the goal, repaired as a
        sector is (pursue).  None once pursued, or why it was not."""
        points: list[SteerPoint] = []
        now, at, moved = ball, start, {}
        for i, a in enumerate(seq):
            for again in range(PUSH_AGAIN + 1):
                w = self.world(moved)
                self.lead(w, points, at, now, ball, 1 if points else 0)
                target = w.node(a.spawn)
                trafos = self.trafos(w.ground)
                way = find_way(w.explorer, w.links, at, target, now, trafos, k, want_ball=a.ball)
                if way is None:
                    return f'no way to push {i + 1}'
                segment = route(w.explorer, way, at, target, trafos, now)
                points += segment if not points else segment[1:]
                points += a.points()
                length = sum(math.hypot(q.x - p.x, q.z - p.z) for p, q in zip(points, points[1:]))
                frames = steer_from(k) + int(length / 0.1) + 120 * len(points) // 10 + 900
                run = f'{name}_push{i + 1}' + (f'_{again}' if again else '')
                out = self.runner.run(points, k, ball, frames, name=run)
                if not out.trace or out.falls:
                    return f'push {i + 1} lost the ball: {out}'
                moved = self.observe(self.runner.work / run / 'run.log', k)
                now = out.ball.replace('Ball_', '') or now
                at = self.world(moved).node(out.trace[-1][1])
                if at is None:
                    return f'push {i + 1} left the ball off the ground'
                if self.took(a, moved):
                    break
                self.log(f'  push {i + 1} fell short; pushing again')
            if not any(inst == a.instance for inst, _ in moved):
                return f'push {i + 1} moved nothing'
        self.pursue(result, self.world(moved), points, at, now, ball, k, f'{name}_',
                    attempts=AFTER_ACTIONS)
        return None

    @staticmethod
    def took(a: Action, moved: dict) -> bool:
        """Whether the parts a moved went most of as far as when it was tried."""
        for part, d in a.moved.items():
            got = moved.get((a.instance, part), (0.0, 0.0, 0.0))
            if math.hypot(*got) < TOOK * math.hypot(*d):
                return False
        return True

    def observe(self, log, k: int) -> dict:
        """Where the sector's mechanism parts ended in a run, as moves from
        where the level puts them."""
        return self.actions.moves(log, self.mechanisms(k), k)

    def mechanisms(self, k: int) -> list:
        return [
            p for p in placed(self.path, self.nmo) if p.sector == k and p.kind not in NO_GROUND
        ]

    @staticmethod
    def lead(w: World, points, at, now: str, start_ball: str, index: int) -> None:
        if index == 0:
            w.explorer.lead = None
            return
        w.explorer.lead, w.explorer.lead_end = list(points), at
        w.explorer.lead_ball, w.explorer.lead_start = now, start_ball
