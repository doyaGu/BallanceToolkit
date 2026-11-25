"""The game held between frames, and copied there.

A Sim is one `nmo behavior run --control` process, waiting for its next
command.  It runs frames with arrow keys held (step) or rolling the ball
through points as --steer does (steer), and answers with the State the game
is in then.  fork() makes a second process of it at that very frame: the two
go on apart, and with the same commands come to the same states, bit for bit.
A search keeps the states it may go on from as waiting processes, so that
trying something from one costs only the frames tried.

Commands are sent with send() and their answers taken with receive(), so
many processes can run their frames at once: send to each, then receive from
each.
"""

from __future__ import annotations

import json
import os
import shutil
import subprocess
from dataclasses import dataclass
from pathlib import Path

try:
    import resource
except ImportError:  # pragma: no cover - non-POSIX
    resource = None  # type: ignore[assignment]

from ..core.nmo import Nmo
from ..verify import harness
from ..verify.play import BALLS, steer_from
from .steer import SteerPoint, format_points

Point3 = tuple[float, float, float]
UP, DOWN, LEFT, RIGHT = 1, 2, 4, 8  # step's keys
MOST = 10000  # frames a command may run


@dataclass(frozen=True)
class State:
    frame: int
    deaths: int
    checkpoints: int
    finished: bool
    ball: str  # 'Wood', 'Stone', 'Paper'; '' while none is shown (a trafo at work)
    at: Point3
    velocity: Point3  # a frame's move
    bodies: dict[int, tuple[str, Point3]] | None  # the movable physical bodies, by id
    next: int | None  # the point a steer command was heading for when it ended
    turns: dict[int, tuple] | None = None  # the bodies' axes, three rows of three (bodies 2)
    grounded: Point3 | None = None  # last grounded ball position before free fall
    camera: tuple[float, float, float, float] | None = None  # flat unit (fx, fz, rx, rz)
    keys: int = 0  # arrow key bitmask held on the last stepped frame

    @property
    def speed(self) -> float:
        return (self.velocity[0] ** 2 + self.velocity[2] ** 2) ** 0.5


@dataclass(frozen=True)
class Probe:
    """Where holding keys and steering on left a copy of the game."""

    keys: int
    frame: int
    deaths: int
    checkpoints: int
    finished: bool
    at: Point3
    speed: float
    velocity: Point3 = (0.0, 0.0, 0.0)


def _state(line: str) -> State:
    doc = json.loads(line)
    play, ball = doc['gameplay'], doc.get('ball')
    bodies = doc.get('bodies')
    grounded = play.get('grounded')
    camera = doc.get('camera')
    return State(
        frame=doc['frame'],
        deaths=play['deaths'],
        checkpoints=play['checkpoints'],
        finished=play['finished'],
        ball=ball['name'].replace('Ball_', '') if ball else '',
        at=tuple(ball['position']) if ball else (0.0, 0.0, 0.0),
        velocity=tuple(ball['velocity']) if ball else (0.0, 0.0, 0.0),
        bodies=(
            None if bodies is None else {b[0]: (b[1], (b[2], b[3], b[4])) for b in bodies}
        ),
        next=doc['steer']['next'] if 'steer' in doc else None,
        turns=(
            {b[0]: tuple(b[5:14]) for b in bodies}
            if bodies and len(bodies[0]) >= 14 else None
        ),
        grounded=tuple(grounded) if grounded is not None else None,
        camera=tuple(camera) if camera is not None and len(camera) == 4 else None,
        keys=int(doc.get('keys', 0)),
    )


class Sim:
    """A game waiting between frames; state is what its last command left."""

    def __init__(self, stdin, stdout, pipes: Path, process=None) -> None:
        self.stdin, self.stdout, self.pipes, self.process = stdin, stdout, pipes, process
        self.state: State | None = None
        self.opening: list[str] = []  # the commands start() gave it
        self.waiting = 1  # answers not yet received
        self.receive()

    @classmethod
    def start(
        cls, nmo: Nmo, game: Path, level: int, work: Path, sector: int = 1, ball: str = 'Wood',
        trace: Path | None = None, steer_log: Path | None = None,
    ) -> Sim:
        """The level's sector begun with ball, at the first frame the ball
        takes keys; what the game writes goes to work.  With trace, every
        movable body's place is written there each frame (--physics-log),
        complete once the game is closed."""
        if resource is not None:
            try:
                soft, hard = resource.getrlimit(resource.RLIMIT_NOFILE)
                want = min(4096, hard) if hard != resource.RLIM_INFINITY else 4096
                if soft < want:
                    resource.setrlimit(resource.RLIMIT_NOFILE, (want, hard))
            except (OSError, ValueError):
                pass
        source = game / '3D Entities' / 'Level' / f'Level_{level:02d}.NMO'
        work.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(source, work / 'Level_01.NMO')
        base = harness.ensure(nmo, sector, ball)
        env = dict(os.environ)
        env.setdefault('NMO_DATA_DIR', str(harness.DATA_DIR))
        process = subprocess.Popen(
            [
                nmo.executable, 'behavior', 'run', '--control', '--physics', 'ivp',
                '--write', str(work), '--path', str(game), '--observe', 'Ball_Wood',
                '--steer-object', BALLS,
                *(['--physics-log', str(trace)] if trace else []),
                *(['--steer-log', str(steer_log)] if steer_log else []),
                str(base),
            ],
            cwd=game, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL, text=True, env=env,
        )
        sim = cls(process.stdin, process.stdout, work, process)
        sim.opening = ['bodies 2']
        while sim.state.frame < steer_from(sector):  # the harness's own checkpoints end a step
            sim.opening.append(f'step {steer_from(sector) - sim.state.frame} 0')
            sim.run(sim.opening[-1])
        sim.run(sim.opening[0])
        return sim

    def send(self, command: str) -> None:
        self.stdin.write(command + '\n')
        self.stdin.flush()
        self.waiting += 1

    def receive(self) -> State:
        line = self.stdout.readline()
        if not line:
            raise RuntimeError('the game ended')
        self.waiting -= 1
        self.state = _state(line)
        return self.state

    def send_step(self, frames: int, keys: int = 0) -> None:
        self.send(f'step {min(frames, MOST)} {keys}')

    def send_steer(self, points: list[SteerPoint], frames: int, passing: bool = False) -> None:
        """Rolls the ball through points for up to frames: till it is at the
        last, or, passing, till it has passed the last but one."""
        self.send(f'steer {min(frames, MOST)} {int(passing)} {format_points(points)}')

    def step(self, frames: int, keys: int = 0) -> State:
        self.send_step(frames, keys)
        return self.receive()

    def steer(self, points: list[SteerPoint], frames: int, passing: bool = False) -> State:
        self.send_steer(points, frames, passing)
        return self.receive()

    def run(self, command: str) -> State:
        self.send(command)
        return self.receive()

    def probe(self, hold: int, after: int, keys: tuple[int, ...], points: str) -> list[Probe]:
        """What each of keys comes to, held for hold frames in a copy of the
        game that then steers on through points for up to after: one Probe
        for each, in their order.  The game itself stays where it is."""
        self.stdin.write(f'probe {hold} {after} {",".join(str(k) for k in keys)} {points}\n')
        self.stdin.flush()
        found: list[Probe | None] = [None] * len(keys)
        while True:
            line = self.stdout.readline()
            if not line:
                raise RuntimeError('the game ended')
            doc = json.loads(line)
            if 'probe' not in doc:
                self.state = _state(line)
                return [p for p in found if p is not None]
            found[doc['probe']] = Probe(
                keys[doc['probe']], doc['frame'], doc['deaths'], doc['checkpoints'],
                doc['finished'], tuple(doc['at']), doc['speed'],
                tuple(doc['velocity']) if 'velocity' in doc else (0.0, 0.0, 0.0),
            )

    def fork(self) -> Sim:
        """A copy of the game as it waits now."""
        Sim.count += 1
        stem = self.pipes / f'{os.getpid()}_{Sim.count}'
        into, out = f'{stem}.in', f'{stem}.out'
        os.mkfifo(into)
        os.mkfifo(out)
        self.send(f'fork {into} {out}')
        stdin, stdout = open(into, 'w', encoding='utf-8'), open(out, encoding='utf-8')
        os.unlink(into)
        os.unlink(out)
        copy = Sim(stdin, stdout, self.pipes)
        self.receive()
        return copy

    count = 0

    def close(self) -> None:
        """Ends the game (its copies go on)."""
        for stream in (self.stdin, self.stdout):
            try:
                stream.close()
            except OSError:
                pass
        if self.process is not None:
            self.process.wait()
