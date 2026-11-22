"""What the ball can do to a mechanism, found by trying it in the game.

For each part of a mechanism, the ball (stone, then wood) is put a run-up
away on each side of it along the mechanism's own X and Z axes and steered
straight through it, pushing for a while, then back.  After the run the game
lists where its movable physical objects ended; a part of the mechanism that
moved more than MOVED is the push's effect.  The effects found (a stone that
dropped, a box shoved out, a pusher slid back) are kept for the level in a
JSON file, for the search to try the world after them.
"""

from __future__ import annotations

import json
import math
import re
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict, dataclass
from pathlib import Path

from ..core.nmo import Nmo, place
from ..verify.play import steer_from
from ..view.scene import load_level
from .explore import FLAME_UNDER, SPAWN_LIFT, Node, point
from .modules import NO_GROUND, Placed
from .runner import Runner
from .search import nearest
from .steer import SteerPoint
from .terrain import Terrain

MOVABLE = re.compile(r'^  (\S+)#\d+ at \(([-\d.]+), ([-\d.]+), ([-\d.]+)\)')
MOVED = 1.0
RUN_UP = 12.0  # how far back from a part the ball is put
APPROACH = 4.0  # past the part's side, where the push starts
THROUGH = 8.0  # past its far side, where it ends
PUSH = 90  # frames heading through it, reached or not
BALLS = ('Stone', 'Wood')


@dataclass
class Action:
    instance: str
    part: str
    side: str  # '+x', '-x', '+z' or '-z': the mechanism's axis pushed along
    ball: str
    spawn: tuple[float, float, float]
    approach: tuple[float, float, float]
    through: tuple[float, float]
    moved: dict[str, tuple[float, float, float]]  # part -> how far it went

    @property
    def effect(self) -> tuple:
        """What it did, rounded, to tell actions apart by."""
        return tuple(sorted((k, tuple(round(v) for v in d)) for k, d in self.moved.items()))

    def points(self) -> list[SteerPoint]:
        """To the run-up's end, then through the part, pushing; the ball stays
        there (going back would take it under what it moved)."""
        a = self.approach
        return [
            SteerPoint(a[0], a[2]),
            SteerPoint(self.through[0], self.through[1], push=PUSH),
        ]

    @property
    def end(self) -> tuple[float, float, float]:
        """Where the ball is after it, about."""
        return (self.through[0], self.approach[1], self.through[1])


def template(game: Path, nmo: Nmo, kind: str):
    path = game / '3D Entities' / 'PH' / f'{kind}.nmo'
    return load_level(path, nmo, hidden=True) if path.is_file() else []


def is_copy_of(name: str, part: str) -> bool:
    """A runtime copy's name is its template part's, or that with a
    three-digit number after it (CKContext::GetObjectSecureName)."""
    return name == part or (
        name.startswith(part) and len(name) == len(part) + 3 and name[len(part):].isdigit()
    )


def final_bodies(log: Path) -> list[tuple[str, tuple[float, float, float]]]:
    found, listing = [], False
    with open(log, encoding='utf-8', errors='replace') as stream:
        for line in stream:
            if line.startswith('Movable physical objects'):
                listing = True
                continue
            if listing:
                match = MOVABLE.match(line)
                if not match:
                    break
                found.append((match.group(1), tuple(map(float, match.groups()[1:]))))
    return found


class Actions:
    """Finds and keeps the actions on a level's mechanisms."""

    def names(self, placed_list: list[Placed], sector: int) -> dict[tuple[str, str], str]:
        """Which runtime copy is which mechanism part, in sector: the game's
        names for its copies (P_Box_MF, P_Box_MF001, ...) read from a run
        in which the ball does nothing, each matched to the part whose place
        it stands at (in a run where things move, a part can end nearer
        another's place than its own).  Kept with the actions."""
        key = f'#names {sector}'
        if key in self.naming:
            return self.naming[key]
        name = f'names_{sector}'
        x, z = self.resets.get(sector, (0.0, 0.0))  # the ball held where it starts
        self.runner.run([SteerPoint(x, z)], sector, 'Wood', steer_from(sector), name=name)
        bodies = final_bodies(self.runner.work / name / 'run.log')
        found: dict[tuple[str, str], str] = {}
        for p in placed_list:
            for obj in template(self.game, self.nmo, p.kind):
                origin = place(p.matrix, obj.at)
                copies = [(math.dist(at, origin), n) for n, at in bodies if is_copy_of(n, obj.name)]
                if copies:
                    d, n = min(copies)
                    if d < MOVED:
                        found[(p.name, obj.name)] = n
        self.naming[key] = found
        self.save()
        return found

    def __init__(
        self, game: Path, nmo: Nmo, ground: Terrain, runner: Runner, store: Path, workers: int = 12
    ) -> None:
        self.game, self.nmo, self.ground, self.runner = game, nmo, ground, runner
        self.store, self.workers = store, workers
        self.found: dict[str, list[Action]] = {}
        self.resets: dict[int, tuple[float, float]] = {}  # each sector's start, x and z
        self.naming: dict[str, dict[tuple[str, str], str]] = {}
        if store.is_file():
            for name, actions in json.loads(store.read_text(encoding='utf-8')).items():
                if name.startswith('#names'):
                    self.naming[name] = {tuple(k.split('|')): v for k, v in actions.items()}
                    continue
                self.found[name] = [
                    Action(**{**a, 'spawn': tuple(a['spawn']), 'approach': tuple(a['approach']),
                              'through': tuple(a['through']),
                              'moved': {k: tuple(v) for k, v in a['moved'].items()}})
                    for a in actions
                ]

    def save(self) -> None:
        data: dict = {k: [asdict(a) for a in v] for k, v in self.found.items()}
        for key, found in self.naming.items():
            data[key] = {f'{inst}|{part}': n for (inst, part), n in found.items()}
        self.store.write_text(json.dumps(data, indent=0), encoding='utf-8')

    def moves(
        self, log: Path, placed_list: list[Placed], sector: int
    ) -> dict[tuple[str, str], tuple[float, float, float]]:
        """Where each part of placed_list ended in a run, as moves from where
        the level puts it (only those that moved more than MOVED)."""
        names = self.names(placed_list, sector)
        at = dict(final_bodies(log))
        moved = {}
        for p in placed_list:
            for obj in template(self.game, self.nmo, p.kind):
                name = names.get((p.name, obj.name))
                if name in at:
                    origin = place(p.matrix, obj.at)
                    if math.dist(at[name], origin) > MOVED:
                        moved[(p.name, obj.name)] = tuple(at[name][i] - origin[i] for i in range(3))
        return moved

    def candidates(self, p: Placed) -> list[tuple]:
        m = p.matrix
        axes = {'x': (m[0], m[2]), 'z': (m[8], m[10])}
        jobs = []
        for obj in template(self.game, self.nmo, p.kind):
            pts = [place(m, q) for t in obj.triangles for q in t.points]
            if not pts:
                continue
            c = tuple(sum(q[i] for q in pts) / len(pts) for i in range(3))
            bottom = min(q[1] for q in pts)
            for axis, (ux, uz) in axes.items():
                length = math.hypot(ux, uz) or 1.0
                for sign in (1, -1):
                    dx, dz = sign * ux / length, sign * uz / length
                    reach = max(abs((q[0] - c[0]) * dx + (q[2] - c[2]) * dz) for q in pts)

                    def ground_at(off: float) -> Node | None:
                        return nearest(self.ground, (c[0] + dx * off, bottom, c[2] + dz * off), 2)

                    spawn, approach = ground_at(-(reach + RUN_UP)), ground_at(-(reach + APPROACH))
                    if spawn is None or approach is None:
                        continue
                    through = (c[0] + dx * (reach + THROUGH), c[2] + dz * (reach + THROUGH))
                    side = f'{"+" if sign > 0 else "-"}{axis}'
                    for ball in BALLS:
                        jobs.append((obj.name, side, ball, point(spawn, self.ground),
                                     point(approach, self.ground), through))
        return jobs

    def discover(self, p: Placed, sector: int, everything: list[Placed] = ()) -> list[Action]:
        """The pushes on p that move a part of it, one an effect for each
        ball (the first found)."""
        if p.kind in NO_GROUND:
            return []
        if p.name in self.found:
            return self.found[p.name]
        self.names(list(everything) or [p], sector)

        def attempt(job: tuple) -> Action | None:
            part, side, ball, spawn, approach, through = job
            action = Action(p.name, part, side, ball, spawn, approach, through, {})
            moves = [(f'PR_Resetpoint_{sector:02d}', spawn[0], spawn[1] + SPAWN_LIFT, spawn[2])]
            if sector > 1:
                moves.append((f'PC_TwoFlames_{sector - 1:02d}', spawn[0],
                              spawn[1] + SPAWN_LIFT - FLAME_UNDER, spawn[2]))
            points = [SteerPoint(spawn[0], spawn[2]), *action.points()]
            name = f'act_{p.name}_{part}_{side}_{ball}'
            self.runner.run(points, sector, ball, steer_from(sector) + 700, name=name, moves=moves)
            moved = self.moves(self.runner.work / name / 'run.log', list(everything) or [p], sector)
            action.moved = {part: d for (inst, part), d in moved.items() if inst == p.name}
            return action if action.moved else None

        with ThreadPoolExecutor(self.workers) as pool:
            results = list(pool.map(attempt, self.candidates(p)))
        kept: dict[tuple, Action] = {}
        for action in results:
            # one an effect for each ball: a stone may be out of reach where wood is not
            if action is not None and (action.ball, action.effect) not in kept:
                kept[(action.ball, action.effect)] = action
        self.found[p.name] = list(kept.values())
        self.save()
        return self.found[p.name]
