"""A trial run of a built level: the autopilot plays it through headless
(ballance.verify.play) in a copy of the build, and what came of it is told
as a player would want it: the time to each checkpoint and to the balloon,
and where the ball fell, stood still or passed a reward by, each with the
piece it was nearest.

`ballance try` prints it; `ballance dev --try` does after every build.  The
run's summary and the ball's path go to test-run/trial.json beside the
build, where the live preview draws them.
"""

from __future__ import annotations

import bisect
import json
import math
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

from .core.nmo import Nmo
from .game.death_zone_timing import DEFAULT_FRAME_MS
from .gallery import piece_places
from .verify.play import Play, play

FRAMES = 36_000  # ten minutes of play: more than any level needs
PATH_STEP = 2  # every second frame of the ball's path is kept
LOG_TAIL = 12  # lines of a failed run's log told
RESULT = 'trial.json'


def clock(frames: int) -> str:
    """Frames as the game's clock shows time: m:ss.s."""
    seconds = frames * DEFAULT_FRAME_MS / 1000.0
    return f'{int(seconds // 60)}:{seconds % 60:04.1f}'


def in_seconds(text: str) -> str:
    """'400 frames' in a sentence, said as the seconds they last."""
    return re.sub(
        r'(\d+) frames?', lambda m: f'{int(m[1]) * DEFAULT_FRAME_MS / 1000.0:.1f} s', text
    )


def clone_tree(source: Path, target: Path) -> None:
    """Copies a folder, as a copy-on-write clone where the file system can."""
    shutil.rmtree(target, ignore_errors=True)
    target.parent.mkdir(parents=True, exist_ok=True)
    flags = {'darwin': ['-c'], 'linux': ['--reflink=auto']}.get(sys.platform)
    if flags is not None:
        done = subprocess.run(
            ['cp', *flags, '-R', str(source), str(target)], capture_output=True, check=False
        )
        if done.returncode == 0:
            return
        shutil.rmtree(target, ignore_errors=True)
    shutil.copytree(source, target)


def piece_name(pointer: str) -> str:
    """A piece's JSON pointer as a map maker counts: sector 2's piece 5, and
    inside a branch, sector 4's piece 8, branch 1, piece 2."""
    parts = pointer.strip('/').split('/')
    if len(parts) < 3 or parts[0] != 'sectors' or not (parts[1] + parts[2]).isdigit():
        return pointer
    said = [f"sector {int(parts[1]) + 1}'s piece {int(parts[2]) + 1}"]
    words = {'branches': 'branch', 'route': 'piece'}
    rest = parts[3:]
    for key, index in zip(rest[::2], rest[1::2]):
        if not index.isdigit():
            return pointer
        said.append(f'{words.get(key, key)} {int(index) + 1}')
    return ', '.join(said)


def summarize(result: Play, sector: int) -> tuple[dict[str, Any], dict[str, Any]]:
    """What a run came to, and the ball's path with the sector of each point."""
    frames = [frame for frame, _ in result.trace]
    first = frames[0] if frames else 0
    finish = result.finished
    # from a later sector the harness passes the checkpoints before it while
    # setting up, before the ball is steered: those are not the run's
    reached = [
        frame
        for frame, what in result.events
        if what == 'Checkpoint reached' and frame >= first and (finish is None or frame <= finish)
    ]

    def sector_at(frame: int) -> int:
        return sector + bisect.bisect_right(reached, frame)

    def place(frame: int) -> list[float]:
        index = max(bisect.bisect_right(frames, frame) - 1, 0)
        return [round(v, 2) for v in result.trace[index][1]]

    ends = [*reached, finish] if finish is not None else reached
    sectors = []
    began = first
    for number, end in enumerate(ends, start=sector):
        sectors.append({'sector': number, 'frames': end - began, 'time': clock(end - began)})
        began = end
    summary = {
        'finished': finish is not None,
        'sector': sector,
        'time': clock(finish - first) if finish is not None else None,
        'frames': (finish if finish is not None else (frames[-1] if frames else 0)) - first,
        'sectors': sectors,
        'falls': [
            {'frame': f, 'time': clock(f - first), 'at': place(f), 'sector': sector_at(f)}
            for f in result.falls
        ],
        'stalls': [
            {
                'frame': s.start,
                'time': clock(s.start - first),
                'seconds': round((s.end - s.start) * DEFAULT_FRAME_MS / 1000.0, 1),
                'at': [round(v, 2) for v in s.where],
                'waits': in_seconds(s.waits),
                'sector': sector_at(s.start),
            }
            for s in result.stalls
        ],
        'missed': [
            {'name': name, 'at': [round(v, 2) for v in at], 'near': round(near, 1)}
            for name, at, near in result.missed
        ],
        'ball': result.finish_ball,
    }
    points: list[list[float]] = []
    sector_of: list[int] = []
    for index, (frame, where) in enumerate(result.trace):
        if index % PATH_STEP and index != len(result.trace) - 1:
            continue
        points.append([round(v, 2) for v in where])
        sector_of.append(sector_at(frame))
    return summary, {'points': points, 'sectors': sector_of}


def name_places(summary: dict[str, Any], project: Path) -> None:
    """Gives each fall, stop and missed reward the piece it was nearest."""
    if not (project / 'source_map.json').is_file():
        return
    places = list(piece_places(project).values())
    if not places:
        return

    def gap(at: list[float], place: dict[str, Any]) -> tuple[float, float]:
        # how far from the piece's run from entry to end; at a tie (a trafo where
        # two roads meet it) the shorter piece, which the ball was most likely at
        a, b = place['entry'], place['end']
        length = math.dist(a, b)
        if length == 0:
            return round(math.dist(at, a), 1), 0.0
        t = sum((p - q) * (r - q) for p, q, r in zip(at, a, b)) / length**2
        t = min(max(t, 0.0), 1.0)
        nearest = [q + t * (r - q) for q, r in zip(a, b)]
        return round(math.dist(at, nearest), 1), length

    for item in [*summary['falls'], *summary['stalls'], *summary['missed']]:
        place = min(places, key=lambda p: gap(item['at'], p))
        item['piece'] = {
            'pointer': place['pointer'],
            'kind': place['kind'],
            'name': piece_name(place['pointer']),
        }


def unavailable(project: Path, nmo: str | None, game: Path | None) -> str | None:
    """Why a trial cannot run, if it cannot."""
    if game is None or not (game / '3D Entities').is_dir():
        return 'a trial plays in the game: set it with `ballance config set game DIR`'
    if not nmo:
        return 'a trial needs the nmo CLI: set it with `ballance config set nmo PATH`'
    if not (project / 'route_points.json').is_file():
        return f'{project} holds no built level: build it first (`ballance dev --once`)'
    return None


def run_trial(project: Path, nmo: str, game: Path, sector: int = 1) -> dict[str, Any]:
    """Plays the level built in project from sector, in a copy of it beside it,
    and returns the summary with the ball's path under 'path'; writes it to
    test-run/trial.json.  A run that cannot play to the end raises
    RuntimeError with the end of its log."""
    if sector < 1:
        raise ValueError('sectors count from 1')
    folder = project.parent / 'test-run'
    clone_tree(project, folder)
    started = time.monotonic()
    try:
        result = play(folder, FRAMES, Nmo(nmo), game, sector)
    except (RuntimeError, ValueError, OSError, subprocess.SubprocessError) as error:
        log = folder / 'run.log'
        tail = (
            log.read_text(encoding='utf-8', errors='replace').splitlines()[-LOG_TAIL:]
            if log.is_file()
            else []
        )
        raise RuntimeError('\n'.join([str(error), *tail])) from error
    summary, path = summarize(result, sector)
    name_places(summary, project)
    summary['seconds'] = round(time.monotonic() - started, 1)
    trial = {**summary, 'path': path}
    (folder / RESULT).write_text(json.dumps(trial), encoding='utf-8')
    return trial


def trial_lines(trial: dict[str, Any]) -> list[str]:
    """A trial as lines for the terminal."""
    start = f' from sector {trial["sector"]}' if trial['sector'] > 1 else ''
    if trial['finished']:
        ball = f' as {trial["ball"].lower()}' if trial.get('ball') else ''
        head = f'trial: finished in {trial["time"]}{start}{ball}'
    else:
        falls = len(trial['falls'])
        why = f'fell {"once" if falls == 1 else f"{falls} times"}' if falls else 'no balloon'
        head = f'trial: did not finish{start} ({why})'
    lines = [f'{head} (the run took {trial["seconds"]} s)']
    lines += [f'  sector {s["sector"]:<2} {s["time"]:>7}' for s in trial['sectors']]

    def near(item: dict[str, Any]) -> str:
        piece = item.get('piece')
        return f', near {piece["name"]} ({piece["kind"]})' if piece else ''

    for fall in trial['falls']:
        lines.append(f'  fell at {fall["time"]} in sector {fall["sector"]}{near(fall)}')
    for stall in trial['stalls']:
        waits = f', waiting {stall["waits"]}' if stall['waits'] else ''
        lines.append(f'  stood still {stall["seconds"]} s at {stall["time"]}{waits}{near(stall)}')
    for miss in trial['missed']:
        lines.append(f'  passed {miss["name"]} by, {miss["near"]} units away{near(miss)}')
    return lines


def last_trial(project: Path) -> dict[str, Any] | None:
    """The last trial run on the level built in project, if any."""
    found = project.parent / 'test-run' / RESULT
    if not found.is_file():
        return None
    try:
        return json.loads(found.read_text(encoding='utf-8'))
    except (OSError, ValueError):
        return None
