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
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass, field
from pathlib import Path

from ..core.nmo import Nmo
from ..view import scene as scenes
from .explore import Explorer, Link, Patches, find_way, links, patches, point, route
from .modules import fans, ground_parts
from .runner import Outcome, Runner
from .search import nearest
from .steer import SteerPoint
from .terrain import Terrain, terrain

START_BALLS = {13: 'Stone'}  # Levelinit's AllLevel: every other level starts with wood
ATTEMPTS = 10
NEAR_LINK = 15.0  # a failure this near a link's end is that link's
TAKE_OUT = 3.5  # the ground taken out round a place the ball keeps failing at
OFF_GROUND = 30  # cells: how far from the balloon its ground may be


@dataclass
class SectorResult:
    sector: int
    ball: str  # the ball it started with
    outcome: Outcome | None
    attempts: list[str] = field(default_factory=list)

    @property
    def passed(self) -> bool:
        return self.outcome is not None and self.outcome.done


class LevelExplorer:
    def __init__(
        self, nmo: Nmo, game: Path, level: int, work: Path, log: Callable[[str], None] = print,
        workers: int = 12,
    ) -> None:
        self.nmo, self.game, self.level, self.log = nmo, game, level, log
        path = game / '3D Entities' / 'Level' / f'Level_{level:02d}.NMO'
        self.scene = scenes.load(path, nmo, hidden=True) + ground_parts(path, game, nmo)
        self.lifts = [f.at for f in fans(path, nmo)]
        self.ground: Terrain = terrain(self.scene, seams=True)
        self.runner = Runner(nmo, game, level, work)
        self.parts: Patches = patches(self.ground)
        self.links: list[Link] = links(self.ground, self.parts, self.lifts)
        self.explorer = Explorer(
            self.ground, self.parts, self.runner, work / 'trials.json', workers, log
        )
        names = sorted(self.ground.marks)
        self.resets = [n for n in names if n.startswith('PR_Resetpoint_')]
        flames = [n for n in names if n.startswith('PC_TwoFlames_')]
        self.goals = flames + [n for n in names if n.startswith('PE_Balloon_')][:1]

    def remake(self) -> None:
        self.parts = patches(self.ground)
        self.links[:] = links(self.ground, self.parts, self.lifts)
        self.explorer.parts = self.parts

    def trafos(self) -> dict:
        found = {
            n: nearest(self.ground, at)
            for n, at in self.ground.marks.items()
            if n.startswith('P_Trafo_')
        }
        return {n: v for n, v in found.items() if v is not None}

    def sector(self, k: int, ball: str) -> SectorResult:
        result = SectorResult(k, ball, None)
        goal_name = self.goals[k - 1]
        g = self.ground.marks[goal_name]
        banned: set[tuple[str, str]] = set()
        rushes: list[tuple[float, float]] = []
        last_where = None
        for attempt in range(ATTEMPTS):
            start = nearest(self.ground, self.ground.marks[self.resets[k - 1]])
            goal = nearest(self.ground, g) or nearest(self.ground, g, OFF_GROUND)
            if start is None or goal is None:
                result.attempts.append('start or goal off the ground')
                return result
            trafos = self.trafos()
            way = find_way(
                self.explorer, self.links, start, goal, ball, trafos, k,
                banned=banned,
            )
            if way is None:
                result.attempts.append('no way')
                return result
            points = route(self.explorer, way, start, goal, trafos, ball)
            if goal_name.startswith('PE_'):
                points.append(SteerPoint(g[0], g[2]))
            for x, z in rushes:
                for p in points:
                    if math.hypot(p.x - x, p.z - z) < 1.5:
                        p.hold = -1
            out = self.runner.run(points, k, ball, 9000, name=f's{k}_a{attempt}')
            result.outcome = out
            summary = (
                ' '.join(f"{s[0][0]}{'!' if s[4] else ''}{'^' if s[5] is not None and s[5].lift else ''}"
                         f":{s[3]}" for s in way.steps)
            )
            result.attempts.append(f'{len(way.steps)} steps [{summary}]: {out}')
            self.log(f'  attempt {attempt}: {result.attempts[-1]}')
            if out.done:
                return result
            where = (
                out.falls[0][1] if out.falls else out.stuck[1] if out.stuck else out.trace[-1][1]
            ) if out.trace else self.ground.marks[self.resets[k - 1]]
            near = [
                (min(math.dist(point(s[1], self.ground), where),
                     math.dist(point(s[2], self.ground), where)), s)
                for s in way.steps if s[0] == 'link' and not s[5].static
            ]
            near = [n for n in near if n[0] < NEAR_LINK]
            if near:
                _, s = min(near, key=lambda n: n[0])
                banned.add((s[5].key, s[3]))
                self.log(f'  banning the link at {point(s[1], self.ground)} for {s[3]}')
                continue
            index = out.falls[0][2] if out.falls else out.stuck[2] if out.stuck else out.furthest
            if index < len(points) and (last_where is None or math.dist(last_where, where) > 6):
                last_where = where
                rushes.append((points[index].x, points[index].z))
                self.log(f'  a run at point {index}')
                continue
            self.log(f'  taking the ground out at ({where[0]:.0f},{where[1]:.0f},{where[2]:.0f})')
            for cell in [
                c for c in self.ground.layers
                if math.hypot(c[0] + 0.5 - where[0], c[1] + 0.5 - where[2]) < TAKE_OUT
            ]:
                del self.ground.layers[cell]
            self.remake()
            rushes, last_where = [], None
        return result

    def play(self, sectors: list[int] | None = None) -> list[SectorResult]:
        ball = START_BALLS.get(self.level, 'Wood')
        results = []
        for k in range(1, min(len(self.resets), len(self.goals)) + 1):
            if sectors and k not in sectors:
                continue
            self.log(f'== sector {k}: {self.resets[k - 1]} to {self.goals[k - 1]} as {ball}')
            result = self.sector(k, ball)
            results.append(result)
            if result.passed and result.outcome.ball:
                ball = result.outcome.ball.replace('Ball_', '')
            if not result.passed:
                self.log(f'  sector {k} not passed: {result.attempts[-1] if result.attempts else ""}')
        return results
