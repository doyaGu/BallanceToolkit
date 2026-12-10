"""A run of the autopilot in the game, headless, and what came of it.

A level (an original's number, a level file or a built project) is played
in the harness (ballance.runtime.harness), which loads "Level_01.NMO" by
name: each run gets a folder of its own (nmo's --write folder, where the
resolver looks first) holding the level under that name, with the runtime
files a built project brings, so any level can be played, from any of its
sectors.  The run's log and
trace are read back into an Outcome: the checkpoints reached and the balls
lost, with their frames; how far along the points the ball got and when it
reached each; where it stood still; and the ball it ended as.
"""

from __future__ import annotations

import csv
import math
import re
import shutil
import subprocess
from dataclasses import dataclass, field
from pathlib import Path

from ..core.nmo import Nmo
from ..runtime import BALLS, harness, steer_from
from ..runtime.control import stage_runtime_files
from ..runtime.run_input import ResolvedRunInput, resolve_run_input
from .steer import SteerPoint, format_points

SENT = re.compile(r'^\[(\d+)\]\s+Send Message#\d+ sends "([^"]+)" to All_Gameplay')
CHECKPOINT, FINISH, BALL_OFF = 'Checkpoint reached', 'Level_Finish', 'Ball Off'
STUCK = 240  # frames within STUCK_REACH of where it ended, at the end of a run: stuck
STUCK_REACH = 1.0


@dataclass
class Outcome:
    sector: int
    frames: int
    start: int  # the frame the autopilot took over
    checkpoints: list[int] = field(default_factory=list)
    finished: int | None = None
    falls: list[tuple[int, tuple[float, float, float], int]] = field(default_factory=list)
    reached: dict[int, int] = field(default_factory=dict)  # point -> first frame heading past it
    trace: list[tuple[int, tuple[float, float, float], int, str]] = field(default_factory=list)
    stuck: tuple[int, tuple[float, float, float], int] | None = None  # frame, where, point

    @property
    def done(self) -> bool:
        """The sector passed: a checkpoint reached, or the level finished."""
        return bool(self.checkpoints) or self.finished is not None

    @property
    def furthest(self) -> int:
        """The furthest point the ball was heading for."""
        return max((p for _, _, p, _ in self.trace), default=0)

    @property
    def ball(self) -> str:
        return self.trace[-1][3] if self.trace else ''

    @property
    def kind(self) -> str:
        """The ball it ended with, as the explorer names balls ('Wood')."""
        return self.ball.replace('Ball_', '')

    @property
    def failure(self) -> tuple[tuple[float, float, float], int]:
        """Where it went wrong and the point the ball was heading for: its
        first fall, else where it got stuck, else where it ended."""
        if self.falls:
            return self.falls[0][1], self.falls[0][2]
        if self.stuck:
            return self.stuck[1], self.stuck[2]
        return self.trace[-1][1], self.furthest

    def __str__(self) -> str:
        parts = [f'sector {self.sector}']
        if self.finished is not None:
            parts.append(f'finished at {self.finished}')
        if self.checkpoints:
            parts.append(f'checkpoint at {self.checkpoints[0]}')
        for frame, (x, y, z), point in self.falls:
            parts.append(f'fell at {frame} near ({x:.1f}, {y:.1f}, {z:.1f}) heading for {point}')
        if self.stuck:
            frame, (x, y, z), point = self.stuck
            parts.append(f'stuck from {frame} at ({x:.1f}, {y:.1f}, {z:.1f}) heading for {point}')
        parts.append(f'furthest point {self.furthest}, {self.ball}')
        return '; '.join(parts)


class Runner:
    """Runs of one level, each in a folder of its own under work."""

    def __init__(
        self,
        nmo: Nmo,
        game: Path,
        level: int | Path,
        work: Path,
        run_input: ResolvedRunInput | None = None,
    ) -> None:
        self.nmo, self.game, self.level, self.work = nmo, game, level, work
        self.run_input = run_input or resolve_run_input(level, nmo, game)
        self.source = self.run_input.level_nmo
        self.count = 0

    def folder(self, name: str | None = None, moves: list | tuple = ()) -> Path:
        """A new folder for a run, holding the level as Level_01.NMO, with
        moves ((object name, x, y, z), ...) made to it: a reset point moved
        is where the ball starts."""
        self.count += 1
        folder = self.work / (name or f'run{self.count:04d}')
        if folder.exists():
            shutil.rmtree(folder)
        folder.mkdir(parents=True)
        level = folder / 'Level_01.NMO'
        shutil.copyfile(self.source, level)
        stage_runtime_files(folder, self.run_input.runtime_files)
        env = harness.run_env(self.nmo)
        for name_, x, y, z in moves:
            moved = folder / 'moved.nmo'
            result = subprocess.run(
                [self.nmo.executable, 'entity', 'set-position', '--name', name_,
                 f'{x:.3f}', f'{y:.3f}', f'{z:.3f}', str(level), '-o', str(moved)],
                capture_output=True, text=True, env=env, check=False,
             encoding='utf-8', errors='replace')
            if result.returncode != 0:
                raise RuntimeError(f'moving {name_}: {(result.stderr or result.stdout).strip()}')
            moved.replace(level)
        return folder

    def run(
        self,
        points: list[SteerPoint],
        sector: int = 1,
        ball: str = 'Wood',
        frames: int = 6000,
        name: str | None = None,
        moves: list | tuple = (),
    ) -> Outcome:
        folder = self.folder(name, moves)
        base = harness.ensure(self.nmo, sector, ball)
        start = steer_from(sector)
        env = harness.run_env(self.nmo)
        (folder / 'points.txt').write_text(format_points(points) + '\n', encoding='utf-8')
        with open(folder / 'run.log', 'wb') as log:
            subprocess.run(
                [
                    self.nmo.executable,
                    'behavior',
                    'run',
                    '--physics',
                    'ivp',
                    '--write',
                    str(folder),
                    '--path',
                    str(self.game),
                    '-n',
                    str(frames),
                    '--steer',
                    f'{format_points(points)}@{start}',
                    '--steer-object',
                    BALLS,
                    '--steer-log',
                    str(folder / 'steer.csv'),
                    str(base),
                ],
                cwd=self.game,
                stdout=log,
                stderr=subprocess.STDOUT,
                env=env,
                check=False,
            )
        return read(folder, sector, frames, start)


def read(folder: Path, sector: int, frames: int, start: int) -> Outcome:
    """What the run in folder came to, up to its first checkpoint or finish."""
    outcome = Outcome(sector=sector, frames=frames, start=start)
    events = []
    with open(folder / 'run.log', encoding='utf-8', errors='replace') as log:
        for line in log:
            sent = SENT.match(line)
            if sent and sent.group(2) in (CHECKPOINT, FINISH, BALL_OFF):
                events.append((int(sent.group(1)), sent.group(2)))
    trace_path = folder / 'steer.csv'
    if trace_path.is_file():
        with trace_path.open(encoding='utf-8', newline='') as stream:
            for row in csv.DictReader(stream):
                where = (float(row['x']), float(row['y']), float(row['z']))
                if all(math.isfinite(v) for v in where):
                    outcome.trace.append(
                        (int(row['frame']), where, int(row['next']), row.get('object_name', ''))
                    )
    # A sector ends at its first checkpoint (two objects send it at once) or the finish
    end = None
    for frame, what in events:
        if frame < start:
            continue
        if what == CHECKPOINT and not outcome.checkpoints:
            outcome.checkpoints.append(frame)
            end = frame
            break
        if what == FINISH:
            outcome.finished = frame
            end = frame
            break
    if end is not None:
        outcome.trace = [t for t in outcome.trace if t[0] <= end]
    for frame, what in events:
        if what == BALL_OFF and frame >= start and (end is None or frame < end):
            near = min(outcome.trace, key=lambda t: abs(t[0] - frame), default=None)
            if near:
                outcome.falls.append((frame, near[1], near[2]))
    for frame, _, point, _ in outcome.trace:
        outcome.reached.setdefault(point, frame)
    if end is None and len(outcome.trace) > STUCK:
        last = outcome.trace[-1]
        still = len(outcome.trace) - 1
        while still > 0 and math.dist(outcome.trace[still - 1][1], last[1]) < STUCK_REACH:
            still -= 1
        if last[0] - outcome.trace[still][0] >= STUCK:
            outcome.stuck = (outcome.trace[still][0], outcome.trace[still][1], last[2])
    return outcome
