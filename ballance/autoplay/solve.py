"""A whole level sought through, sector after sector, in one game.

The level's ground is where a ball can be on what it collides with (space).
Which of the mechanisms' parts are ground is asked of the game: the parts it
holds as bodies that can move are not, and the ways of a sector (guide) take
them as things in the way and things to ride, each by its kind.  The
game starts at the first sector; each sector's way is sought from the state
the last one ended in (seek), with a Guide to that sector's checkpoint, or
to the balloon at the end. The ball rolls on through each checkpoint. If a
sector is hard to find, a retry settles at the checkpoint first and leaves
the estimated flight-speed penalty out of its guide.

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
from .seek import Node, Seeker, commands, labels
from .sim import Sim, State
from .space import ground, ground_with

SWAP = 100  # frames a checkpoint takes to swap the sectors
STOP = 150  # frames allowed to stop at a checkpoint
RACE_TRIES = 1500  # tries, at least, a way found is raced against with
GREEDS = (2.5, 1.8, 3.5, 1.4, 5.0)  # the weights a sector is sought again with, in turn
RACES = 2  # times it is raced against, each time the quicker way
RACE_GAIN = 15  # frames a race must gain for another to be run
RETRY_TRIES = 1200  # try a settled entry before spending the rest of the budget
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
    found: int = 0  # frames of the way as first found
    raced: int = 0  # and as the race left it, before it was made shorter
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

    def guide(self, sector: int, state: State, *, retry: bool = False) -> Guide:
        ways, goal = self.ways(state), self.ground.marks[self.goals[sector - 1]]
        if retry:
            # Try a fresh guide while the original search keeps its accumulated evidence.
            return Guide(ways, goal, flight_doubt=0.0)
        return Guide(ways, goal, book=self.book)

    def solve(
        self, tries: int = 20000, first: int = 1, last: int | None = None, on: bool = False,
        shorten: bool = True, sure: bool = True, race: bool = True, again_times: int = 1,
    ) -> Solution:
        """Seeks sectors first to last (the level's end), each with up to
        tries; stops at the first with no way found, or, with on, goes on
        with the next in a new game begun there (to try every sector: what
        it comes to is no way through the level).  A way found is raced
        against for a quicker one (race), made shorter (shorten) and played a
        little off SURE_OF times (sure); with again_times, each sector is
        sought that often, with other weights, and its quickest way kept.
        A short retry from a settled checkpoint is tried before the
        regular search spends its full budget."""
        ball = START_BALLS.get(self.level, 'Wood')
        sim = Sim.start(self.nmo, self.game, self.level, self.work, first, ball)
        solution = Solution(self.level, list(sim.opening))
        for sector in range(first, (last or len(self.goals)) + 1):
            began = time.time()
            there = self._bodies(sim)
            # the search is tried again with other weights, and the quickest way kept: where a
            # frame's difference sends the ball another way, no one search is the best
            seeker, node, leg = None, None, None
            at_checkpoint = bool(solution.legs and solution.legs[-1].sector == sector - 1)
            for again in range(max(1, again_times)):
                tried, came, approach = self._search_sector(
                    sector, there, sim, tries, again, at_checkpoint and again == 0,
                )
                self.book.save()
                if came is None:
                    if seeker is None:
                        seeker = tried
                    else:
                        tried.close()
                    continue
                found = came.state.frame - sim.state.frame
                if race:
                    # raced against again and again, the quicker way the next to beat
                    budget = max(RACE_TRIES, tried.tries * 3 // 2)
                    for _ in range(RACES):
                        quicker = tried.race(came, budget)
                        gained = came.state.frame - quicker.state.frame
                        came = quicker
                        if gained < RACE_GAIN:
                            break
                raced = came.state.frame - sim.state.frame
                if shorten:
                    tried.close()
                    came = tried.shorten(came)
                self.log(
                    f'  try {again + 1}: {came.state.frame - sim.state.frame} frames '
                    f'(found: {found}, raced: {raced}); {tried.tries} tries'
                )
                if node is None or came.state.frame < node.state.frame:
                    if node is not None:
                        self._release(seeker, sim)
                        if node.sim is not None:
                            node.sim.close()
                    elif seeker is not None:
                        seeker.close()
                    seeker, node = tried, came
                    leg = Leg(
                        sector, sim.state.ball, approach + commands(node),
                        (['settle at checkpoint'] if approach else []) + labels(node),
                        node.state.frame - sim.state.frame, tried.tries, 0.0, found, raced,
                    )
                else:
                    self._release(tried, sim)
                    if came.sim is not None:
                        came.sim.close()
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
            leg.sure = seeker.sure(node) if sure else None
            self._release(seeker, sim, node)
            sim.close()
            sim = node.sim
            solution.finished = sim.state.finished
            leg.seconds = time.time() - began
            solution.legs.append(leg)
            solution.frame = sim.state.frame
            self.log(
                f'  {leg.frames} frames (found: {leg.found}, raced: {leg.raced}) in '
                f'{len(leg.labels)} steps; '
                f'{leg.tries} tries, {leg.seconds:.1f} s'
                + (f'; sure {leg.sure} of {SURE_OF}' if leg.sure is not None else '')
            )
        sim.close()
        return solution

    def _seeker(
        self, sector: int, there: State, sim: Sim, n: int, *, retry: bool = False,
    ) -> Seeker:
        """The n-th search of a sector (from 0), each with a seed and weights of its own."""
        return Seeker(
            self.guide(sector, there, retry=retry), sim, self.log, bodies=there.bodies,
            seed=n + 1, greed=GREEDS[n % len(GREEDS)],
        )

    def _search_sector(
        self, sector: int, there: State, sim: Sim, tries: int, n: int, at_checkpoint: bool,
    ) -> tuple[Seeker, Node | None, list[str]]:
        seeker = self._seeker(sector, there, sim, n)
        if n == 0:
            self.log(f'== sector {sector} as {sim.state.ball}: {seeker.root.left:.0f} to go')
        first_budget = min(tries, RETRY_TRIES) if at_checkpoint else tries
        goal = seeker.seek(first_budget)
        if goal is None and at_checkpoint:
            # Keep the queue but release its live copies while trying the settled entry.
            seeker.close()
            retry = self._retry_checkpoint(sector, sim, first_budget)
            if retry is not None:
                return retry
            goal = seeker.seek(tries)
        return seeker, goal, []

    def _retry_checkpoint(
        self, sector: int, sim: Sim, tries: int,
    ) -> tuple[Seeker, Node, list[str]] | None:
        """Branch from the checkpoint and keep the approach only if the sector is solved."""
        x, _, z = self.ground.marks[self.goals[sector - 2]]
        approach = [f'steer {STOP} 0 {x:g},{z:g}']
        settled, before = sim.fork(), sim.state
        retry, came = None, None
        try:
            state = settled.run(approach[0])
            until = before.frame + SWAP
            if state.deaths == before.deaths and state.checkpoints == before.checkpoints and (
                state.frame < until and not state.finished
            ):
                approach.append(f'step {until - state.frame} 0')
                state = settled.run(approach[-1])
            if (
                state.deaths != before.deaths or state.checkpoints != before.checkpoints
                or state.finished or not state.ball
            ):
                return None
            self.log('  retry from the settled checkpoint without the estimated flight penalty')
            retry = self._seeker(sector, self._bodies(settled), settled, 0, retry=True)
            came = retry.seek(tries)
            if came is not None:
                return retry, came, approach
            return None
        finally:
            if came is None:
                if retry is not None:
                    retry.close()
                settled.close()

    @staticmethod
    def _release(seeker: Seeker, sim: Sim, keep: Node | None = None) -> None:
        seeker.close(keep)
        if seeker.root_sim is not sim:
            seeker.root_sim.close()

    def _bodies(self, sim: Sim) -> State:
        """A state with the sector's bodies as they begin: the game puts them
        there a while after the checkpoint before, so a copy of it is run on."""
        ahead, until = sim.fork(), sim.state.frame + SWAP
        while ahead.state.frame < until and not ahead.state.finished:
            ahead.step(until - ahead.state.frame, 0)
        state = ahead.state
        ahead.close()
        return state

    def replay(self, solution: Solution, first: int = 1) -> State:
        """The state a new game comes to, given the solution's commands."""
        ball = START_BALLS.get(self.level, 'Wood')
        sim = Sim.start(self.nmo, self.game, self.level, self.work / 'replay', first, ball)
        for command in solution.commands()[len(sim.opening):]:
            sim.run(command)
        state = sim.state
        sim.close()
        return state
