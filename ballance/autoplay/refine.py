"""A way made quicker frame by frame, along the road it already takes.

The way's own path is the road.  Where the way rolls the ball along it by
steering, the steering is replaced by keys chosen every HOLD frames: each of
the nine ways to hold the arrow keys is tried in copies of the game, which
then steer on along the road for AFTER frames (flat out, at a pace that
slows for bends, and as the way itself steered there), and the keys whose
copy gets furthest along the road without losing the ball are held.  So the keys held
are never worse than the steering they are followed by would have done from
there, and mostly better: the ball keeps the speed a bend ahead allows, not
less.

A stretch is taken only if the whole way still arrives with it, sooner: the
commands after it are played from where it ends.  Since those expect the
ball as the stretch used to leave it, the keys may hand back to the
stretch's own last commands before its end.  Else it is kept as it was;
and what the way does that is no plain steering (a push, a wait, keys of its
own) is never touched.
"""

from __future__ import annotations

import csv
import math
from collections.abc import Callable
from pathlib import Path

from .sim import DOWN, LEFT, RIGHT, UP, Sim
from .steer import SteerPoint, format_points, simplify

Point3 = tuple[float, float, float]
HOLD = 8  # frames keys are held for between choices
AFTER = 100  # frames a copy steers on for, to see what the keys come to
KEYS = (0, UP, DOWN, LEFT, RIGHT, UP | LEFT, UP | RIGHT, DOWN | LEFT, DOWN | RIGHT)
APART = 2.0  # units between the road's points
SEE = 90.0  # units of the road a copy is given to steer on along
AHEAD = 4.0  # and how far ahead of the ball it starts
PACE = 1.5  # the pace of the copies that slow for the road's bends
HAND = 15.0  # points of the road before a stretch's end where its last command may take over
BALLS = ('Ball_Wood', 'Ball_Stone', 'Ball_Paper')
LEAST = 60  # frames: a stretch shorter than this is left as it is
NEAR = 9.0  # units: a stretch ends this near where it ended before


def places(trace: Path) -> dict[int, Point3]:
    """Where the ball was, frame by frame."""
    found: dict[int, Point3] = {}
    with trace.open(encoding='utf-8', newline='') as stream:
        for row in csv.reader(stream):
            if row[0] != 'frame' and row[2] in BALLS:
                found.setdefault(int(row[0]), (float(row[15]), float(row[16]), float(row[17])))
    return found


def road(where: dict[int, Point3], first: int, last: int) -> list[Point3]:
    """The ball's path from frame first to last, a point each APART."""
    points: list[Point3] = []
    for frame in range(first, last + 1):
        at = where.get(frame)
        if at is not None and (not points or math.dist(at, points[-1]) >= APART):
            points.append(at)
    return points


def plain(command: str) -> bool:
    """Whether a command only rolls the ball along: steering that passes on,
    or keys this module chose."""
    words = command.split()
    if words[0] == 'step':
        return words[1] == str(HOLD) and words[2] != '0'
    return words[0] == 'steer' and words[2] != '0' and 'push' not in command


class Refiner:
    def __init__(
        self, start: Callable[..., Sim], commands: list[str], work: Path,
        log: Callable[[str], None] = print,
    ) -> None:
        """start(trace=None) begins the game the commands are for; the
        commands are those after the ones start gives itself."""
        self.start, self.commands, self.work, self.log = start, list(commands), work, log
        self.probes = 0

    def _along(self, at: Point3, hint: float, far: bool = False) -> float:
        """How far along the road a place is, in points of it and parts of a
        point: looking on from where it was (hint), a little way or, far,
        all the way."""
        road, low = self.road, max(0, int(hint) - 4)
        high = len(road) if far else min(len(road), int(hint) + 60)

        def off(a: Point3, b: Point3) -> float:
            return math.dist((a[0], a[1] * 0.5, a[2]), (b[0], b[1] * 0.5, b[2]))

        n = min(range(low, high), key=lambda n: off(at, road[n]))
        best = (off(at, road[n]), float(n))
        for a in (n - 1, n):
            if a < 0 or a + 1 >= len(road):
                continue
            p, q = road[a], road[a + 1]
            d = [q[c] - p[c] for c in range(3)]
            length = sum(v * v for v in d) or 1.0
            t = max(0.0, min(1.0, sum((at[c] - p[c]) * d[c] for c in range(3)) / length))
            foot = tuple(p[c] + d[c] * t for c in range(3))
            best = min(best, (off(at, foot), a + t))
        return best[1]

    def _seen(self, k: float, rush: bool) -> str:
        """The road ahead of its point k, as a copy is given it to steer on:
        flat out, or at a pace that slows for its bends."""
        first = min(len(self.road) - 1, int(k) + 1 + int(AHEAD / APART))
        ahead = self.road[first : first + int(SEE / APART)]
        points = simplify(ahead) if len(ahead) > 1 else [SteerPoint(ahead[0][0], ahead[0][2])]
        for point in points:
            point.hold = -1 if rush else 0
        return ('' if rush else f'pace={PACE:g} ') + format_points(points)

    def _arrives(self, sim: Sim, rest: list[str]) -> int | None:
        """The frame a copy of the game finishes the way at, given the rest
        of its commands; None if it loses the ball or does not finish."""
        copy = sim.fork()
        deaths = copy.state.deaths
        for command in rest:
            copy.send(command)
        frame = None
        for _ in rest:
            state = copy.receive()
            if frame is None and state.deaths == deaths and state.finished:
                frame = state.frame
            if state.deaths != deaths and frame is None:
                frame = -1
        copy.close()
        return frame if frame is not None and frame >= 0 else None

    def run(self) -> tuple[list[str], int | None]:
        """The commands with their stretches of plain steering made quicker
        where the way still arrives, sooner; and the frame it arrives at
        (None if the way given does not arrive)."""
        trace = self.work / 'refine.csv'
        sim = self.start(trace=trace)
        first, after = sim.state.frame, []
        for command in self.commands:
            after.append(sim.run(command).frame)
        best, ended = (sim.state.frame if sim.state.finished else None), sim.state.frame
        sim.close()
        if best is None:
            return self.commands, None
        self.road = road(places(trace), first, ended)
        # the stretches: from command, to command (not included)
        stretches: dict[int, int] = {}
        n = 0
        while n < len(self.commands):
            m = n
            while m < len(self.commands) and plain(self.commands[m]):
                m += 1
            if m > n:
                stretches[n] = m
            n = max(m, n + 1)
        sim = self.start()
        out: list[str] = []
        k, n, gained = 0.0, 0, 0
        while n < len(self.commands):
            if n not in stretches:
                sim.run(self.commands[n])
                out.append(self.commands[n])
                n += 1
                continue
            m = stretches[n]
            was, rest = self.commands[n:m], self.commands[m:]
            # the stretch as it is, in a copy: how long it takes, and where each command ends
            as_is, ends = sim.fork(), []
            for command in was:
                ends.append(self._along(as_is.run(command).at, ends[-1] if ends else k, far=True))
            took, last = as_is.state.frame - sim.state.frame, as_is.state.finished
            k = self._along(sim.state.at, k)
            began, deaths = sim.state.frame, sim.state.deaths
            start = sim.fork() if took >= LEAST else None
            # where the keys may hand back to the stretch's own last commands, which end as the
            # way's next command expects: (how far along, the first command handed back to)
            hands = [(max(ends[-2] if len(was) > 1 else k, ends[-1] - HAND), len(was) - 1)]
            if len(was) > 2:
                hands.insert(0, (ends[-3], len(was) - 2))
            keys, found = [], None  # found: frame the way arrives at, keys, command handed to
            why, handed = 'ran out of frames', []
            while start is not None and sim.state.frame - began < took - HOLD:
                at = next((q for q, e in enumerate(ends) if e > k + 1), len(was) - 1)
                roads = [self._seen(k, True), self._seen(k, False)]
                if was[at].startswith('steer'):
                    roads.append(was[at].split(' ', 3)[3])  # as the way itself steered here
                tries = [
                    p for road_ in roads for p in sim.probe(HOLD, AFTER, KEYS, road_)
                    if p.deaths == deaths
                ]
                self.probes += 1
                if not tries:
                    why = 'every choice lost the ball'
                    break
                pick = max(
                    tries,
                    key=lambda p: (
                        p.finished, -p.frame if p.finished else self._along(p.at, k), p.speed
                    ),
                )
                state = sim.step(HOLD, pick.keys)
                keys.append(f'step {HOLD} {pick.keys}')
                if state.deaths != deaths:
                    break
                k = self._along(state.at, k)
                if state.finished:
                    if state.frame < (found[0] if found else best):
                        found = (state.frame, list(keys), len(was))
                    break
                at_end = not last and k >= ends[-1] - 0.5
                while hands and (k >= hands[0][0] or at_end):
                    _, back = hands.pop(0)
                    arrives = self._arrives(sim, was[back:] + rest)
                    handed.append(arrives)
                    if arrives is not None and arrives < (found[0] if found else best):
                        found = (arrives, list(keys), back)
                if at_end:
                    if math.dist(state.at, as_is.state.at) < NEAR:
                        arrives = self._arrives(sim, rest)
                        handed.append(arrives)
                        if arrives is not None and arrives < (found[0] if found else best):
                            found = (arrives, list(keys), len(was))
                    why = 'reached its end'
                    break
            sim.close()
            if found is None:
                sim, taken = as_is, was
                if start is not None:
                    start.close()
            else:
                as_is.close()
                sim, taken = start, found[1] + was[found[2]:]
                for command in taken:
                    sim.run(command)
                gained += best - found[0]
                best = found[0]
            if took >= LEAST:
                self.log(
                    f'    stretch of {took} frames from {began}: '
                    + (
                        f'{sim.state.frame - began} now' if found else
                        f'kept ({why} at {k - ends[0]:.0f} of {ends[-1] - ends[0]:.0f} points, '
                        f'{len(keys) * HOLD} frames; handed back: {handed})'
                    )
                )
            out += taken
            k = self._along(sim.state.at, k, far=True)
            n = m
        sim.close()
        self.log(f'  refined: {gained} frames gained with {self.probes} choices; arrives at {best}')
        return out, best
