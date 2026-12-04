"""A game advanced between frames through the controlled CLI.

The default POSIX backend forks a waiting process for each branch. The native
pool keeps immutable checkpoint handles in one process and schedules candidate
commands on its workers. Both backends return replies to a branch in send order.
"""

from __future__ import annotations

from collections.abc import Callable, Sequence
import json
import os
import threading
import time
from pathlib import Path

from ..core.nmo import Nmo
from ..runtime.run_input import ResolvedRunInput
from ..runtime.control import (
    BALLS,
    DOWN,
    LEFT,
    MOST,
    Point3,
    Probe,
    RIGHT,
    State,
    UP,
    launch_control,
    read_state,
    steer_from,
)
from .pool import PoolSim, SimPool
from .steer import SteerPoint, format_points

_state = read_state

__all__ = [
    'BALLS',
    'DOWN',
    'LEFT',
    'MOST',
    'Point3',
    'Probe',
    'RIGHT',
    'Sim',
    'State',
    'UP',
    '_state',
    'launch_control',
    'read_state',
    'steer_from',
]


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
        level: int | Path,
        work: Path,
        sector: int = 1,
        ball: str = 'Wood',
        trace: Path | None = None,
        steer_log: Path | None = None,
        *,
        region: bool = False,
        backend: str = 'fork',
        workers: int = 1,
        runtime_files: Sequence[tuple[str, Path]] = (),
        run_input: ResolvedRunInput | None = None,
    ) -> Sim | PoolSim:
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
            if trace or steer_log:
                raise ValueError('record a continuous control replay to produce a trace')
            process = launch_control(
                nmo,
                game,
                level,
                work,
                sector,
                ball,
                pool=workers,
                runtime_files=runtime_files,
                run_input=run_input,
            )
            pool = SimPool(process, workers)
            try:
                return PoolSim(pool, pool.request('setup')['state'])
            except BaseException:
                if process.poll() is None:
                    process.kill()
                process.__exit__(None, None, None)
                raise
        process = launch_control(
            nmo,
            game,
            level,
            work,
            sector,
            ball,
            trace,
            steer_log,
            region=region,
            runtime_files=runtime_files,
            run_input=run_input,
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
        level: int | Path,
        work: Path,
        sector: int = 1,
        ball: str = 'Wood',
        trace: Path | None = None,
        steer_log: Path | None = None,
        *,
        region: bool = False,
        backend: str = 'fork',
        workers: int = 1,
        runtime_files: Sequence[tuple[str, Path]] = (),
        run_input: ResolvedRunInput | None = None,
        observe_opening: Callable[[State], bool] | None = None,
    ) -> Sim | PoolSim:
        """The level's sector begun with ball, at the first frame the ball takes keys."""
        sim = cls.open(
            nmo,
            game,
            level,
            work,
            sector,
            ball,
            trace,
            steer_log,
            region=region,
            backend=backend,
            workers=workers,
            runtime_files=runtime_files,
            run_input=run_input,
        )
        try:
            sim.opening = ['bodies 2']
            sampling = False
            if observe_opening is not None:
                sampling = observe_opening(sim.run('bodies 2'))
            while sim.state.frame < steer_from(sector):  # the harness's own checkpoints end a step
                sim.opening.append(
                    f'step {1 if sampling else steer_from(sector) - sim.state.frame} 0'
                )
                before = sim.state.frame
                state = sim.run(sim.opening[-1])
                if state.frame <= before:
                    raise RuntimeError('opening made no frame progress')
                if sampling and observe_opening is not None:
                    sampling = observe_opening(state)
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
