"""A game advanced between frames through the controlled CLI.

The default POSIX backend forks a waiting process for each branch. The native
pool keeps immutable checkpoint handles in one process and schedules candidate
commands on its workers. Both backends return replies to a branch in send order.
"""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import threading
import time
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

    @classmethod
    def from_reply(cls, keys, doc):
        return cls(
            keys, doc['frame'], doc['deaths'], doc['checkpoints'], doc['finished'],
            tuple(doc['at']), doc['speed'], tuple(doc.get('velocity', (0.0, 0.0, 0.0))),
        )


def read_state(line: str | dict) -> State:
    doc = json.loads(line) if isinstance(line, str) else line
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
        bodies=(None if bodies is None else {b[0]: (b[1], (b[2], b[3], b[4])) for b in bodies}),
        next=doc['steer']['next'] if 'steer' in doc else None,
        turns=({b[0]: tuple(b[5:14]) for b in bodies} if bodies and len(bodies[0]) >= 14 else None),
        grounded=tuple(grounded) if grounded is not None else None,
        camera=tuple(camera) if camera is not None and len(camera) == 4 else None,
        keys=int(doc.get('keys', 0)),
    )


_state = read_state


def launch_control(
    nmo: Nmo,
    game: Path,
    level: int | Path,
    work: Path,
    sector: int,
    ball: str = 'Wood',
    trace: Path | None = None,
    steer_log: Path | None = None,
    *,
    region: bool = False,
    pool: int = 0,
    pool_cache: int | None = None,
) -> subprocess.Popen:
    """Stage the same level and harness for either control protocol."""
    if resource is not None:
        try:
            soft, hard = resource.getrlimit(resource.RLIMIT_NOFILE)
            want = min(4096, hard) if hard != resource.RLIM_INFINITY else 4096
            if soft < want:
                resource.setrlimit(resource.RLIMIT_NOFILE, (want, hard))
        except (OSError, ValueError):
            pass
    source = (
        Path(level)
        if isinstance(level, (Path, str))
        else game / '3D Entities' / 'Level' / f'Level_{level:02d}.NMO'
    )
    work.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(source, work / 'Level_01.NMO')
    base = harness.ensure(nmo, sector, ball)
    env = dict(os.environ)
    env.setdefault('NMO_DATA_DIR', str(harness.DATA_DIR))
    return subprocess.Popen(
        [
            nmo.executable,
            'behavior',
            'run',
            '--control',
            *(['--pool', str(int(pool))] if pool else []),
            *(['--pool-cache', str(pool_cache)] if pool_cache is not None else []),
            '--physics',
            'ivp-region' if region or pool else 'ivp',
            '--write',
            str(work.resolve()),
            '--path',
            str(game.resolve()),
            '--observe',
            'Ball_Wood',
            '--steer-object',
            BALLS,
            *(['--physics-log', str(trace.resolve())] if trace else []),
            *(['--steer-log', str(steer_log.resolve())] if steer_log else []),
            str(base),
        ],
        cwd=game,
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.DEVNULL,
        text=True,
        encoding='utf-8',
        env=env,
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
    def open(
        cls,
        nmo: Nmo,
        game: Path,
        level: int,
        work: Path,
        sector: int = 1,
        ball: str = 'Wood',
        trace: Path | None = None,
        steer_log: Path | None = None,
        *,
        region: bool = False,
        backend: str = 'fork',
        workers: int = 1,
    ) -> Sim:
        """Open the control session at frame zero, before the harness starts the level."""
        if (
            backend not in ('fork', 'pool')
            or isinstance(workers, bool)
            or not isinstance(workers, int)
            or not (1 <= workers <= 32)
        ):
            raise ValueError('use the fork or pool backend and 1 to 32 workers')
        if workers != 1 and backend != 'pool':
            raise ValueError('multiple workers require the pool backend')
        if backend == 'pool':
            from .pool import PoolSim, SimPool

            if trace or steer_log:
                raise ValueError('record a continuous control replay to produce a trace')
            process = launch_control(nmo, game, level, work, sector, ball, pool=workers)
            pool = SimPool(process, workers)
            try:
                return PoolSim(pool, pool.request('setup')['state'])
            except BaseException:
                if process.poll() is None:
                    process.kill()
                process.__exit__(None, None, None)
                raise
        process = launch_control(
            nmo, game, level, work, sector, ball, trace, steer_log, region=region
        )
        try:
            return cls(process.stdin, process.stdout, work.resolve(), process)
        except BaseException:
            if process.poll() is None:
                process.kill()
            process.__exit__(None, None, None)
            raise

    @classmethod
    def start(
        cls,
        nmo: Nmo,
        game: Path,
        level: int,
        work: Path,
        sector: int = 1,
        ball: str = 'Wood',
        trace: Path | None = None,
        steer_log: Path | None = None,
        *,
        region: bool = False,
        backend: str = 'fork',
        workers: int = 1,
    ) -> Sim:
        """The level's sector begun with ball, at the first frame the ball takes keys."""
        sim = cls.open(
            nmo, game, level, work, sector, ball, trace, steer_log,
            region=region, backend=backend, workers=workers,
        )
        try:
            sim.opening = ['bodies 2']
            while sim.state.frame < steer_from(sector):  # the harness's own checkpoints end a step
                sim.opening.append(f'step {steer_from(sector) - sim.state.frame} 0')
                sim.run(sim.opening[-1])
            sim.run(sim.opening[0])
        except BaseException:
            sim.close()
            raise
        return sim

    @property
    def response_fd(self) -> int | None:
        """Descriptor for waiting on this branch's private response pipe."""
        try:
            return self.stdout.fileno()
        except (AttributeError, OSError, ValueError):
            return None

    def send(self, command: str) -> None:
        self.stdin.write(command + '\n')
        self.stdin.flush()
        self.waiting += 1

    def receive_snapshot(self) -> dict:
        """Read one control reply, including any optional diagnostic fields."""
        line = self.stdout.readline()
        if not line:
            raise RuntimeError('the game ended')
        self.waiting -= 1
        doc = json.loads(line)
        self.state = _state(doc)
        return doc

    def receive(self) -> State:
        self.receive_snapshot()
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
        if not keys:
            return []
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
                missing = [i for i, result in enumerate(found) if result is None]
                if missing:
                    raise RuntimeError(
                        f'incomplete probe batch at frame {self.state.frame}: missing {missing}'
                    )
                return [p for p in found if p is not None]
            index = doc['probe']
            if type(index) is not int or not 0 <= index < len(found) or found[index] is not None:
                raise RuntimeError(f'invalid or repeated probe index {index!r}')
            found[index] = Probe.from_reply(keys[index], doc)

    def rebase(self) -> None:
        """Hint that later copies descend from this state. Only the native pool uses it."""

    def fork(self) -> Sim:
        """A copy of the game as it waits now."""
        Sim.count += 1
        stem = self.pipes / f'{os.getpid()}_{Sim.count}'
        into, out = f'{stem}.in', f'{stem}.out'
        os.mkfifo(into)
        try:
            os.mkfifo(out)
        except BaseException:
            Path(into).unlink(missing_ok=True)
            raise
        try:
            self.send(f'fork {into} {out}')
            aborted = threading.Event()
            opened: dict[str, object] = {}

            def open_fifos() -> None:
                try:
                    stdin = open(into, 'w', encoding='utf-8')
                    if aborted.is_set():
                        stdin.close()
                        return
                    opened['stdin'] = stdin
                    stdout = open(out, encoding='utf-8')
                    if aborted.is_set():
                        stdout.close()
                        stdin.close()
                        opened.clear()
                        return
                    opened['stdout'] = stdout
                except BaseException as exc:
                    opened['error'] = exc

            opener = threading.Thread(target=open_fifos, daemon=True)
            opener.start()
            deadline = time.monotonic() + 10.0
            while opener.is_alive():
                if self.process is not None and self.process.poll() is not None:
                    aborted.set()
                    break
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    aborted.set()
                    break
                opener.join(min(0.05, remaining))
            if opener.is_alive():
                for path, flags in (
                    (into, os.O_RDONLY | os.O_NONBLOCK),
                    (out, os.O_WRONLY | os.O_NONBLOCK),
                    (out, os.O_RDONLY | os.O_NONBLOCK),
                ):
                    try:
                        fd = os.open(path, flags)
                    except OSError:
                        pass
                    else:
                        os.close(fd)
                opener.join(1.0)
                for key in ('stdout', 'stdin'):
                    stream = opened.pop(key, None)
                    if stream is not None:
                        stream.close()  # type: ignore[union-attr]
                if self.process is not None and self.process.poll() is not None:
                    raise RuntimeError('control process exited during fork')
                raise TimeoutError('timed out waiting for forked child')
            if 'error' in opened:
                for key in ('stdout', 'stdin'):
                    stream = opened.pop(key, None)
                    if stream is not None:
                        stream.close()  # type: ignore[union-attr]
                raise opened['error']  # type: ignore[misc]
            stdin = opened['stdin']
            stdout = opened['stdout']
        finally:
            Path(into).unlink(missing_ok=True)
            Path(out).unlink(missing_ok=True)
        copy = Sim(stdin, stdout, self.pipes)  # type: ignore[arg-type]
        try:
            self.receive()
        except BaseException:
            copy.close()
            raise
        return copy

    count = 0

    def close(self) -> None:
        """Ends the game (its copies go on)."""
        if self.process is None:
            # A forked world's process is owned and reaped by the CLI.
            self.stdin.close()
            self.stdout.close()
            return
        if not self.stdout.closed:
            # Drain the final CLI result before closing stdout, including when a
            # caller releases a world with a step response still outstanding.
            self.process.communicate()
        status = self.process.wait()
        if status:
            raise RuntimeError(f'control process exited with status {status}')
