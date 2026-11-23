"""Finding a sector's way by trying, in the game itself.

The search keeps a tree of states the game has been in, each a waiting copy
of it (sim).  A state's place in the tree is its cell: where the ball is,
which ball, and what it has moved (the bodies off where they began).  A cell
keeps the state that came to it in the fewest frames.

Each turn takes the most promising states: few frames so far, little left to
the goal as the Guide guesses it, and not gone on from too often already.
From each, copies of the game try options side by side: the guide's way
ahead, near and far; then the same run flat out, to a side, or with a run
up from further back, and a stop;
then plain keys and pushes at the bodies near; then waiting; then at random.
A state is given the plainer options first and the others only as it is come
back to, so open ground costs a few tries and a hard place gets many.

A try that loses the ball, or gets nowhere new, is blamed on the guide's
steps there, so the guess moves off what does not work; and every try along
the guide's way is counted in its book, by the kind of step it met, so what
is learnt at one place holds at the others like it.  The options along the
way are taken in the order they have got on before such a step.  A try that reaches
the checkpoint (or the level's end) ends the search: the commands from the
root to it are the way, and play again to the very same frames.

Only so many copies wait at once; a state whose copy was let go is made
again from its nearest waiting ancestor by its commands.

A way found is then made shorter (shorten): stretches of it are run in one
go along the guide's way, plainly and flat out, and kept where the whole
still arrives, sooner.  How sure it is, is counted by playing it a little
off (sure).
"""

from __future__ import annotations

import heapq
import math
import random
from collections.abc import Callable
from dataclasses import dataclass, field

from .guide import Guide
from .sim import DOWN, LEFT, RIGHT, UP, Sim, State
from .steer import SteerPoint, format_points, simplify

Point3 = tuple[float, float, float]
CELL = (2.0, 2.5)  # a cell of states: across, and up
FRAMES_A_CELL = 4.0  # frames the ball takes over a unit of the guide's cost
GREED = 2.5  # how much what is left counts beside the frames so far
AGAIN = 120.0  # frames a state costs more each time it is gone on from
BETTER = 10  # frames fewer that take a cell from the state holding it
LIVE = 320  # copies of the game waiting at once
TURN = 4  # states gone on from in a turn
SLOWEST = 0.1  # units a frame: the least the ball is taken to make on a way
SPARE = 120  # frames more than that a try may take
TAIL = 6.0  # cells past where a try ends that it heads for, not to slow there
MOVED = 1.0  # a body this far off where it began has been moved
GONE = 15.0  # one this far under it has fallen off
RESTLESS = 0.3  # a body moving this far with the ball still moves by itself
SUPPORT = (-1.0, 5.0)  # the ball's middle is this far above ground it is on
SETTLE = 30  # frames at a time a ball in the air or changing is waited for
SETTLES = 12
PUSH_NEAR = 22.0  # bodies this near are pushed at
PUSH_FROM = 6.0  # from this far off
PUSH_FRAMES = 90
DEATH_BLAME, STALL_BLAME = 8.0, 4.0
SKIPS = (2, 3, 5, 8)  # steps of a way replaced by one, when it is made shorter
OFF_WAY = 6.0  # a state this far off the guide's way is not one it leads to
AT_ONCE = 48  # ways tried side by side
SAME_PLACE = 3.0  # a stretch run in one go ends where the way was, this near
ALONG = (  # the options along the guide's way: family, cells, how
    ('go', 8, {}), ('go', 16, {}), ('go', 32, {}),
    ('rush', 8, {'rush': True}), ('rush', 16, {'rush': True}),
    ('aside', 8, {'aside': 1.5}), ('aside', 8, {'aside': -1.5}),
    ('stop', 6, {'stop': True}),
    ('runup', 16, {'back': 10.0}),
)
KEYS = (UP, DOWN, LEFT, RIGHT, UP | LEFT, UP | RIGHT, DOWN | LEFT, DOWN | RIGHT)


@dataclass(eq=False)
class Node:
    parent: Node | None
    label: str  # the option that led here
    commands: tuple[str, ...]  # from the parent's state to this
    state: State
    key: tuple
    left: float  # the guide's cost to the goal, when last asked
    sim: Sim | None
    version: int = -1  # the guide's, when asked
    rounds: int = 0  # times gone on from
    held: bool = True  # still its cell's state
    done: bool = False  # at the goal


@dataclass(frozen=True)
class Step:
    """A step of a way: the option taken, and the commands it came to."""

    label: str
    commands: tuple[str, ...]


@dataclass
class Try:
    parent: Node
    label: str
    commands: list[str]
    sim: Sim
    settles: int = 0
    way: float = 0.0  # cells of the guide's way it follows; 0: none
    family: str = ''  # of an option along the way: go, rush, aside, stop
    ahead: tuple = ()  # the kind of step it had to get past


@dataclass
class Seeker:
    guide: Guide
    root_sim: Sim
    log: Callable[[str], None] = print
    seed: int = 1
    tries: int = 0
    frames: int = 0
    nodes: dict[tuple, Node] = field(default_factory=dict)

    def __post_init__(self) -> None:
        self.random = random.Random(self.seed)
        first = self.root_sim.state
        self.guide.start_from(first.at, first.ball)
        self.began = dict(first.bodies or {})
        self.restless = self._restless()
        self.root = self._node(None, 'start', (), first, self.root_sim)
        self.nodes[self.root.key] = self.root
        self.queue: list[tuple[float, int, Node]] = []
        self.pushed = 0
        self._push(self.root)

    # what a state is

    def _restless(self) -> set[int]:
        """The bodies that move with the ball left alone."""
        sim, moving = self.root_sim.fork(), set()
        for _ in range(6):
            state = sim.step(60, 0)
            for body, (_, at) in (state.bodies or {}).items():
                if body in self.began and math.dist(at, self.began[body][1]) > RESTLESS:
                    moving.add(body)
        sim.close()
        return moving

    def moved(self, state: State) -> frozenset:
        """What the ball has moved: the bodies off where they began."""
        found = []
        for body, (name, at) in self.began.items():
            if body in self.restless or name.startswith('Ball_'):
                continue
            now = (state.bodies or {}).get(body)
            if now is None or now[1][1] < at[1] - GONE:
                found.append((body, None))
            elif math.dist(now[1], at) > MOVED:
                found.append((body, tuple(round(v / 2.0) for v in now[1])))
        return frozenset(found)

    def _node(self, parent, label, commands, state: State, sim: Sim) -> Node:
        key = (
            math.floor(state.at[0] / CELL[0]),
            math.floor(state.at[1] / CELL[1]),
            math.floor(state.at[2] / CELL[0]),
            state.ball,
            self.moved(state),
        )
        node = Node(parent, label, tuple(commands), state, key, 0.0, sim)
        self._ask(node)
        return node

    def _ask(self, node: Node) -> None:
        node.left = self.guide.remaining(node.state.at, node.state.ball)
        node.version = self.guide.version

    def worth(self, node: Node) -> float:
        """Less is better: frames so far, what is left, and the turns it has had."""
        return (
            node.state.frame - self.root.state.frame
            + GREED * FRAMES_A_CELL * node.left
            + AGAIN * node.rounds
        )

    def _push(self, node: Node) -> None:
        self.pushed += 1
        heapq.heappush(self.queue, (self.worth(node), self.pushed, node))

    def supported(self, at: Point3) -> bool:
        layers = self.guide.ground.layers
        i, j = math.floor(at[0]), math.floor(at[2])
        return any(
            SUPPORT[0] < at[1] - h < SUPPORT[1]
            for di in (-1, 0, 1)
            for dj in (-1, 0, 1)
            for h in layers.get((i + di, j + dj), [])
        )

    # what to try from a state

    def guided(
        self, state: State, cells: float, rush: bool = False, aside: float = 0.0,
        stop: bool = False,
    ) -> tuple[str, float] | None:
        """The command rolling the ball cells along the guide's way."""
        way = self.guide.ahead(state.at, state.ball, cells + TAIL)
        if len(way) < 2:
            return None
        gone, cut = 0.0, len(way) - 1
        for n in range(1, len(way)):
            gone += math.dist(way[n - 1], way[n])
            if gone >= cells:
                cut = n
                break
        points = simplify([state.at] + way[1 : cut + 1])[1:]
        if aside:
            dx, dz = points[-1].x - state.at[0], points[-1].z - state.at[2]
            length = math.hypot(dx, dz) or 1.0
            for p in points:
                p.x, p.z = p.x - dz / length * aside, p.z + dx / length * aside
        ends = cut == len(way) - 1 and gone < cells + TAIL
        if ends:
            # the way's end is the goal: on to where the goal itself is
            points.append(SteerPoint(self.guide.goal[0], self.guide.goal[2]))
        elif not stop:
            points.append(SteerPoint(way[-1][0], way[-1][2]))
        if rush:
            for p in points:
                p.hold = -1
        frames = int(gone / SLOWEST) + SPARE
        passing = not ends and not stop
        return f'steer {frames} {int(passing)} {format_points(points)}', gone

    def run_up(self, state: State, back: float, cells: float) -> tuple[str, str, float] | None:
        """Back from the way ahead, to a stop, and then along it flat out:
        the two commands, and the cells of the way followed."""
        way = self.guide.ahead(state.at, state.ball, 4.0)
        ahead = self.guided(state, cells, rush=True)
        if len(way) < 2 or ahead is None:
            return None
        dx, dz = way[-1][0] - state.at[0], way[-1][2] - state.at[2]
        length = math.hypot(dx, dz) or 1.0
        behind = (state.at[0] - dx / length * back, state.at[1], state.at[2] - dz / length * back)
        if not self.supported(behind):
            return None
        frames = int(back / SLOWEST) + SPARE
        return f'steer {frames} 0 {behind[0]:.2f},{behind[2]:.2f}', ahead[0], ahead[1]

    def pushes(self, state: State) -> list[tuple[str, str]]:
        """Runs at the bodies near, from each side that has ground to run from."""
        found = []
        near = sorted(
            (math.dist(at, state.at), body, name, at)
            for body, (name, at) in (state.bodies or {}).items()
            if body not in self.restless and not name.startswith('Ball_')
            and math.dist(at, state.at) < PUSH_NEAR
        )
        for _, body, name, at in near[:3]:
            for dx, dz in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                run = (at[0] - dx * PUSH_FROM, at[1], at[2] - dz * PUSH_FROM)
                if not self.supported(run):
                    continue
                points = [
                    SteerPoint(run[0], run[2]),
                    SteerPoint(at[0] + dx * 2.0, at[2] + dz * 2.0, push=PUSH_FRAMES),
                ]
                frames = int(math.dist(run, state.at) / SLOWEST) + SPARE + PUSH_FRAMES
                found.append(
                    (
                        f'push {name}#{body} {dx:+d}{dz:+d}',
                        f'steer {frames} 0 {format_points(points)}',
                    )
                )
        return found

    def options(self, node: Node) -> list[tuple]:
        """The tries of a state's next turn: label, command, cells of the
        guide's way followed, and, for an option along it, its family and
        the kind of step it has to get past."""
        state, turn, found = node.state, node.rounds, []

        def guided(label, cells, family='', **how):
            made = self.guided(state, cells, **how)
            if made:
                ahead = self.guide.ahead_kind(state.at, state.ball, cells) if family else ()
                found.append((label, (made[0],), made[1], family, ahead))

        if turn in (0, 1):
            # along the way: first the three that have got on most, before such a step
            book = self.guide.book
            ranked = sorted(
                ALONG,
                key=lambda o: -math.sqrt(o[1]) * book.chance(
                    state.ball, self.guide.ahead_kind(state.at, state.ball, o[1]), o[0]
                ),
            )
            for family, cells, how in ranked[:3] if turn == 0 else ranked[3:]:
                if family == 'runup':
                    made = self.run_up(state, how['back'], cells)
                    if made:
                        ahead = self.guide.ahead_kind(state.at, state.ball, cells)
                        found.append((f'run up {cells}', made[:2], made[2], family, ahead))
                    continue
                aside = f' aside {how["aside"]:+g}' if 'aside' in how else ''
                guided(f'{"go" if aside else family} {cells}{aside}', cells, family, **how)
        elif turn in (2, 3):
            frames = 30 if turn == 2 else 60
            found += [
                (f'keys {keys} {frames}', (f'step {frames} {keys}',), 0.0, '', ()) for keys in KEYS
            ]
            if turn == 2:
                found += [(label, (command,), 0.0, '', ()) for label, command in self.pushes(state)]
            else:
                found += [(f'wait {n}', (f'step {n} 0',), 0.0, '', ()) for n in (60, 150)]
        else:
            for _ in range(6):
                cells = self.random.uniform(4, 40)
                aside = self.random.choice((0.0, self.random.uniform(-3, 3)))
                rush = self.random.random() < 0.4
                guided(f'go {cells:.0f} aside {aside:+.1f}{" rush" if rush else ""}', cells,
                       rush=rush, aside=aside)
            for _ in range(6):
                keys, frames = self.random.choice(KEYS), self.random.randint(10, 90)
                found.append((f'keys {keys} {frames}', (f'step {frames} {keys}',), 0.0, '', ()))
        return found

    # the tree

    def sim_of(self, node: Node) -> Sim:
        """The node's game, waiting: made again from its parent's if let go."""
        if node.sim is None:
            sim = self.sim_of(node.parent).fork()
            for command in node.commands:
                sim.run(command)
            node.sim = sim
        return node.sim

    def _let_go(self) -> None:
        live = [n for n in self.nodes.values() if n.sim is not None and n is not self.root]
        if len(live) <= LIVE:
            return
        live.sort(key=self.worth)
        for node in live[LIVE * 3 // 4 :]:
            node.sim.close()
            node.sim = None

    def _take(self) -> list[Node]:
        taken = []
        while self.queue and len(taken) < TURN:
            worth, _, node = heapq.heappop(self.queue)
            if not node.held or node in taken:
                continue
            if node.version != self.guide.version:
                self._ask(node)
            if self.worth(node) > worth + 1e-6:
                self._push(node)  # the guide thinks less of it now
                continue
            taken.append(node)
        return taken

    def _end(self, attempt: Try) -> Node | None:
        """What a finished try comes to: a node if it holds a cell now."""
        state, parent = attempt.sim.state, attempt.parent
        self.frames += state.frame - parent.state.frame
        was = parent.state

        def learn(failed: float, got_on: bool) -> None:
            if attempt.way:
                self.guide.learn(was.at, was.ball, attempt.way + TAIL, state.at, failed)
            if attempt.family:
                self.guide.book.option(was.ball, attempt.ahead, attempt.family, got_on)

        if state.deaths > self.root.state.deaths:
            learn(DEATH_BLAME, False)
            attempt.sim.close()
            return None
        node = self._node(parent, attempt.label, attempt.commands, state, attempt.sim)
        node.done = state.checkpoints > self.root.state.checkpoints or state.finished
        holder = self.nodes.get(node.key)
        if holder is None:
            keeps = False
        elif holder.done != node.done:
            keeps = holder.done  # a state at the goal is not given up for one that is not
        else:
            keeps = holder.state.frame <= state.frame + (0 if node.done else BETTER)
        if keeps or holder is self.root:
            stalled = node.key == parent.key
            learn(STALL_BLAME if stalled else 0.0, not stalled)
            attempt.sim.close()
            return None
        learn(0.0, True)
        if holder is not None:
            holder.held = False
            if holder.sim is not None and holder is not self.root:
                holder.sim.close()
                holder.sim = None
        self.nodes[node.key] = node
        return node

    def seek(self, tries: int = 20000) -> Node | None:
        """Goes on till a try reaches the goal, or tries are spent."""
        turn = 0
        while self.queue and self.tries < tries:
            turn += 1
            running: list[Try] = []
            taken = self._take()
            for node in taken:
                options = self.options(node)
                node.rounds += 1
                if not options:
                    continue
                sim = self.sim_of(node)
                for label, given, way, family, ahead in options:
                    copy = sim.fork()
                    for command in given:
                        copy.send(command)
                    for _ in given[1:]:
                        copy.receive()  # the last answer is taken with the others'
                    running.append(
                        Try(node, label, list(given), copy, way=way, family=family, ahead=ahead)
                    )
            self.tries += len(running)
            self.guide.tries = self.tries
            reached = None
            while running:
                waiting = []
                for attempt in running:
                    state = attempt.sim.receive()
                    alive = state.deaths == self.root.state.deaths
                    arrived = state.checkpoints > self.root.state.checkpoints or state.finished
                    unsettled = not state.ball or (
                        not self.supported(state.at) and state.velocity[1] < -0.02
                    )
                    if alive and not arrived and unsettled and attempt.settles < SETTLES:
                        attempt.settles += 1
                        attempt.commands.append(f'step {SETTLE} 0')
                        attempt.sim.send(attempt.commands[-1])
                        waiting.append(attempt)
                        continue
                    node = self._end(attempt)
                    if node is not None:
                        self._push(node)
                        if node.done and (
                            reached is None or node.state.frame < reached.state.frame
                        ):
                            reached = node
                running = waiting
            for node in taken:
                if node.held:
                    self._push(node)
            if reached is not None:
                return reached
            self._let_go()
            if turn % 50 == 0:
                best = min(self.nodes.values(), key=lambda n: n.left)
                self.log(
                    f'    turn {turn}: {self.tries} tries, {len(self.nodes)} states, '
                    f'nearest {best.left:.0f} left at ({best.state.at[0]:.0f}, '
                    f'{best.state.at[1]:.0f}, {best.state.at[2]:.0f}) as {best.state.ball}'
                )
        return None

    # a way found, made better

    def _arrived(self, state: State) -> bool:
        return state.checkpoints > self.root.state.checkpoints or state.finished

    def shorten(self, goal: Node, passes: int = 3) -> Node:
        """A quicker way to the goal than the one found, if trying finds one:
        from each state on the way, the guide's way to a state a few steps
        on is run in one go, plainly and flat out, and the rest of the way
        played after it; the change that saves most frames is kept, and the
        whole tried again, up to passes times.  The node returned has its
        game waiting at the goal."""
        steps, node = [], goal
        while node.parent is not None:
            steps.insert(0, Step(node.label, node.commands))
            node = node.parent
        best = goal.state.frame
        for _ in range(passes):
            # the way played once more, a copy of the game kept at each state
            sims = [self.root_sim.fork()]
            for step in steps[:-1]:
                sim = sims[-1].fork()
                for command in step.commands:
                    sim.run(command)
                sims.append(sim)
            found = []  # frame, first step replaced, steps
            tried = []
            for i, sim in enumerate(sims):
                state = sim.state
                way = self.guide.ahead(state.at, state.ball, 400.0)
                along = [0.0]
                for a, b in zip(way, way[1:]):
                    along.append(along[-1] + math.dist(a, b))
                for skip in SKIPS:
                    j = i + skip
                    if j > len(steps) or len(way) < 2:
                        break
                    if j == len(steps):
                        cells = along[-1] + 1.0
                    else:
                        to = sims[j].state.at
                        near = min(
                            range(len(way)),
                            key=lambda n: math.hypot(way[n][0] - to[0], way[n][2] - to[2]),
                        )
                        if math.hypot(way[near][0] - to[0], way[near][2] - to[2]) > OFF_WAY:
                            continue
                        cells = along[near]
                    if cells < 2.0:
                        continue
                    for rush in (False, True):
                        made = self.guided(state, cells, rush=rush)
                        if made:
                            label = f'{"rush" if rush else "go"} {cells:.0f}'
                            tried.append((i, j, [Step(label, (made[0],))] + steps[j:]))
            for first in range(0, len(tried), AT_ONCE):
                group = [
                    (i, j, rest, sims[i].fork()) for i, j, rest in tried[first : first + AT_ONCE]
                ]
                for _, _, rest, copy in group:
                    copy.send(rest[0].commands[0])
                going = []
                for i, j, rest, copy in group:
                    # the stretch alone first: only one that ends where the way was, sooner
                    # (or at the goal), has the rest of the way played after it
                    state = copy.receive()
                    alive = state.deaths == self.root.state.deaths
                    if alive and self._arrived(state):
                        if state.frame < best - BETTER:
                            found.append((state.frame, i, rest[:1]))
                    elif alive and j < len(steps):
                        was = sims[j].state
                        if (
                            state.ball == was.ball
                            and state.frame < was.frame - BETTER
                            and math.dist(state.at, was.at) < SAME_PLACE
                        ):
                            for step in rest[1:]:
                                for command in step.commands:
                                    copy.send(command)
                            going.append((i, rest, copy))
                            continue
                    copy.close()
                for i, rest, copy in going:
                    came = self._read(copy, rest[1:])
                    copy.close()
                    if came and came[0] < best - BETTER:
                        found.append((came[0], i, rest[: came[1] + 1]))
            self.tries += len(tried)
            for sim in sims:
                sim.close()
            if not found:
                break
            best, i, rest = min(found, key=lambda f: f[0])
            steps = steps[:i] + rest
        # the way as nodes, its game left waiting at the goal
        node, sim = self.root, self.root_sim.fork()
        for step in steps:
            for command in step.commands:
                sim.run(command)
            node = self._node(node, step.label, step.commands, sim.state, None)
            if self._arrived(sim.state):
                break
        node.sim, node.done = sim, True
        return node

    def _read(self, sim: Sim, steps: list[Step]) -> tuple[int, int] | None:
        """What the steps already sent to a game come to: the frame the goal
        is reached at and how many of the steps that took, or None if the
        ball is lost first or never arrives."""
        found = None
        for n, step in enumerate(steps):
            for _ in step.commands:
                state = sim.receive()
                if found is None and state.deaths > self.root.state.deaths:
                    found = False
                if found is None and self._arrived(state):
                    found = (state.frame, n + 1)
        return found or None

    def sure(self, goal: Node, times: int = 12) -> int:
        """How many of times the way still arrives when played a little off:
        with a frame or a few of waiting put in before some of its steps."""
        steps, node = [], goal
        while node.parent is not None:
            steps.insert(0, Step(node.label, node.commands))
            node = node.parent
        chance, plays = random.Random(self.seed), []
        for _ in range(times):
            off = list(steps)
            for at in sorted(chance.sample(range(len(steps)), min(3, len(steps))), reverse=True):
                off.insert(at, Step('wait', (f'step {chance.randint(1, 3)} 0',)))
            copy = self.root_sim.fork()
            for step in off:
                for command in step.commands:
                    copy.send(command)
            plays.append((copy, off))
        arrived = 0
        for copy, off in plays:
            arrived += self._read(copy, off) is not None
            copy.close()
        return arrived

    def close(self, keep: Node | None = None) -> None:
        """Ends every waiting game but keep's and the root's."""
        for node in self.nodes.values():
            if node.sim is not None and node is not keep and node is not self.root:
                node.sim.close()
                node.sim = None


def commands(node: Node) -> list[str]:
    """The commands from the root to a node, in order."""
    found = []
    while node.parent is not None:
        found[:0] = node.commands
        node = node.parent
    return found


def labels(node: Node) -> list[str]:
    found = []
    while node.parent is not None:
        found.insert(0, node.label)
        node = node.parent
    return found
