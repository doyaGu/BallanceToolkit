"""A whole level sought through, sector after sector, in one game.

The level's ground is where a ball can be on what it collides with (space).
Which of the mechanisms' parts are ground is asked of the game: the parts it
holds as bodies that can move are not, and the ways of a sector (guide) take
them as things in the way and things to ride, each by its kind.  The
game starts at the first sector; each sector's way is sought from the state
the last one ended in (seek), with a Guide to that sector's checkpoint, or
to the balloon at the end.  Between sectors the ball is stopped at the
checkpoint while the game swaps the sectors.

What the tries teach is kept in a book, by kind (book): given a file, it
goes on from level to level.

The solution is the commands given, from the game's start: played again in a
new game they come to the same end, which replay() checks.
"""

from __future__ import annotations

import math
import time
from collections.abc import Callable
from dataclasses import dataclass, field
from pathlib import Path

from ..core.nmo import Nmo
from ..view import scene as scenes
from .book import Book
from .guide import Guide, Ways
from .level import START_BALLS
from .modules import fans, ground_parts
from .seek import Seeker, commands, labels
from .sim import Sim, State
from .space import ground, ground_with

SWAP = 100  # frames a checkpoint takes to swap the sectors
STOP = 150  # frames given the ball to stop at a checkpoint
SURE_OF = 12  # plays a little off a way is tried with
SAME_PART = 3.0  # a body this near a part of its name is that part


@dataclass
class Leg:
    sector: int
    ball: str
    commands: list[str]
    labels: list[str]
    frames: int
    tries: int
    seconds: float
    found: int = 0  # frames of the way as first found, before it was made shorter
    sure: int | None = None  # of SURE_OF plays a little off, how many still arrived


@dataclass
class Solution:
    level: int
    opening: list[str]
    legs: list[Leg] = field(default_factory=list)
    finished: bool = False
    missed: list[int] = field(default_factory=list)  # sectors no way was found through
    frame: int = 0  # the last command's

    def commands(self) -> list[str]:
        return self.opening + [c for leg in self.legs for c in leg.commands]


class Solver:
    def __init__(
        self, nmo: Nmo, game: Path, level: int, work: Path,
        log: Callable[[str], None] = print, book: Path | None = None,
    ) -> None:
        self.nmo, self.game, self.level, self.work, self.log = nmo, game, level, work, log
        self.book = Book(book)
        path = game / '3D Entities' / 'Level' / f'Level_{level:02d}.NMO'
        self.scene = scenes.load(path, nmo, hidden=True)
        self.parts = ground_parts(path, game, nmo, pushables=True)
        self.fans = [f.at for f in fans(path, nmo)]
        self.ground = ground(self.scene, self.parts)  # as it all stands: for its marks
        marks = self.ground.marks
        self.trafos = {n: at for n, at in marks.items() if n.startswith('P_Trafo_')}
        self._ways: dict[frozenset, Ways] = {}
        names = sorted(marks)
        self.goals = [n for n in names if n.startswith('PC_TwoFlames_')] + [
            n for n in names if n.startswith('PE_Balloon_')
        ][:1]

    def ways(self, state: State) -> Ways:
        """The ways of the level as a state has it: the parts the game holds
        as bodies that can move are no ground, but things in the way and
        things to ride (a part is a body's when it has its name and place)."""
        loose = []
        for name, at in (state.bodies or {}).values():
            near = [
                p for p in self.parts
                if name.startswith(p.name.split(':')[-1]) and math.dist(p.at, at) < SAME_PART
            ]
            if near:
                loose.append(min(near, key=lambda p: math.dist(p.at, at)))
        key = frozenset(p.name for p in loose)
        if key not in self._ways:
            fixed = [p for p in self.parts if p.name not in key]
            terrain, in_way, on_top = ground_with(self.scene, fixed, loose)
            self._ways[key] = Ways(
                terrain, self.fans, self.trafos, in_way, on_top,
                [(p.name.split(':')[-1], p.at) for p in loose],
            )
        return self._ways[key]

    def guide(self, sector: int, state: State) -> Guide:
        return Guide(self.ways(state), self.ground.marks[self.goals[sector - 1]], book=self.book)

    def solve(
        self, tries: int = 20000, first: int = 1, last: int | None = None, on: bool = False,
        shorten: bool = True, sure: bool = True,
    ) -> Solution:
        """Seeks sectors first to last (the level's end), each with up to
        tries; stops at the first with no way found, or, with on, goes on
        with the next in a new game begun there (to try every sector: what
        it comes to is no way through the level).  A way found is made
        shorter (shorten) and played a little off SURE_OF times (sure)."""
        ball = START_BALLS.get(self.level, 'Wood')
        sim = Sim.start(self.nmo, self.game, self.level, self.work, first, ball)
        solution = Solution(self.level, list(sim.opening))
        for sector in range(first, (last or len(self.goals)) + 1):
            began = time.time()
            seeker = Seeker(self.guide(sector, sim.state), sim, self.log)
            self.log(f'== sector {sector} as {sim.state.ball}: {seeker.root.left:.0f} to go')
            node = seeker.seek(tries)
            self.book.save()
            if node is None:
                near = min(seeker.nodes.values(), key=lambda n: n.left)
                at, guide = near.state.at, seeker.guide
                ahead = []
                for _, _, _, kind in guide.steps(at, near.state.ball, 40.0):
                    if guide.ways.kinds[kind] not in ahead[-1:]:
                        ahead.append(guide.ways.kinds[kind])
                self.log(
                    f'  no way in {seeker.tries} tries: nearest {near.left:.0f} left at '
                    f'({at[0]:.0f}, {at[1]:.0f}, {at[2]:.0f}) as {near.state.ball}, before '
                    + ' '.join('/'.join(str(p) for p in kind) for kind in ahead[:5])
                )
                seeker.close()
                solution.missed.append(sector)
                if not on or sector == (last or len(self.goals)):
                    break
                held = sim.state.ball or ball
                sim.close()
                sim = Sim.start(self.nmo, self.game, self.level, self.work, sector + 1, held)
                continue
            found = node.state.frame - sim.state.frame
            if shorten:
                seeker.close()
                node = seeker.shorten(node)
            leg = Leg(
                sector, sim.state.ball, commands(node), labels(node),
                node.state.frame - sim.state.frame, seeker.tries, 0.0, found,
                seeker.sure(node) if sure else None,
            )
            seeker.close(node)
            sim.close()
            sim = node.sim
            solution.finished = sim.state.finished
            if not solution.finished:
                leg.commands += self._rest(sim, sector)
            leg.seconds = time.time() - began
            solution.legs.append(leg)
            solution.frame = sim.state.frame
            self.log(
                f'  {leg.frames} frames (found: {leg.found}) in {len(leg.labels)} steps; '
                f'{leg.tries} tries, {leg.seconds:.1f} s'
                + (f'; sure {leg.sure} of {SURE_OF}' if leg.sure is not None else '')
            )
        sim.close()
        return solution

    def _rest(self, sim: Sim, sector: int) -> list[str]:
        """Stops the ball at the checkpoint it reached till the sectors are swapped."""
        at, until = self.ground.marks[self.goals[sector - 1]], sim.state.frame + SWAP
        given = [f'steer {STOP} 0 {at[0]:g},{at[2]:g}']
        sim.run(given[0])
        while sim.state.frame < until:
            given.append(f'step {until - sim.state.frame} 0')
            sim.run(given[-1])
        return given

    def replay(self, solution: Solution, first: int = 1) -> State:
        """The state a new game comes to, given the solution's commands."""
        ball = START_BALLS.get(self.level, 'Wood')
        sim = Sim.start(self.nmo, self.game, self.level, self.work / 'replay', first, ball)
        for command in solution.commands()[len(sim.opening):]:
            sim.run(command)
        state = sim.state
        sim.close()
        return state
