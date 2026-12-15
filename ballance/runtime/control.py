"""Thin low-level Ballance control runtime primitives shared by `autoplay` and `verify`.

This module stays strictly at the `runtime` layer (depends only on `core`, `game`,
and `runtime.harness`) so `autoplay` never imports `verify` and every higher-level
verifier retains ownership of its own acceptance predicates and evidence digests.
"""

from __future__ import annotations

from collections.abc import Callable, Sequence
import csv
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
from typing import Any

try:
    import resource
except ImportError:  # pragma: no cover - non-POSIX
    resource = None  # type: ignore[assignment]

from ..core.nmo import Nmo
from ..core.types import BALL_ENTITY_NAMES
from ..game.death_zone_timing import DEFAULT_FRAME_MS
from . import harness
from .run_input import ResolvedRunInput

Point3 = tuple[float, float, float]
UP, DOWN, LEFT, RIGHT = 1, 2, 4, 8  # step's keys
MOST = 10000  # frames a command may run

STEER_FROM = 360  # past the camera's flight in (the ball takes no keys before about 280)
FRAME_MS = f'{DEFAULT_FRAME_MS:g}'  # the time a frame steps, as headless runs step it
BALLS = ','.join(BALL_ENTITY_NAMES.values())


def steer_from(sector: int) -> int:
    """The frame the autopilot/control starts at: past the harness's setup of sector."""
    return STEER_FROM + math.ceil(harness.setup_ms(sector) / float(FRAME_MS))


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


_decode_json = json.JSONDecoder().decode


def non_ball_bodies_key(state: State) -> str | None:
    """Return a canonical raw-JSON key for all non-Ball bodies if raw JSON is available."""
    d = state.__dict__
    cached = d.get('_non_ball_raw')
    if cached is not None:
        return cached
    raw = d.get('_raw_bodies')
    if not isinstance(raw, str):
        return None
    marker = ',"Ball_'
    pos = raw.find(marker)
    if pos < 0:
        d['_non_ball_raw'] = raw
        return raw
    parts: list[str] = []
    cur = 0
    n = len(raw)
    while pos >= 0:
        open_br = raw.rfind('[', cur, pos)
        close_br = raw.find(']', pos)
        if open_br < 0 or close_br < 0:
            return None
        if open_br > cur and raw[open_br - 1] == ',':
            parts.append(raw[cur : open_br - 1])
            cur = close_br + 1
        elif close_br + 1 < n and raw[close_br + 1] == ',':
            parts.append(raw[cur:open_br])
            cur = close_br + 2
        else:
            parts.append(raw[cur:open_br])
            cur = close_br + 1
        pos = raw.find(marker, cur)
    parts.append(raw[cur:])
    key = ''.join(parts)
    d['_non_ball_raw'] = key
    return key


class _LazyBodies:
    """Non-data descriptor: decodes State.bodies once on first access and caches in __dict__."""

    def __get__(self, obj: State | None, owner: type | None = None):
        if obj is None:
            return None
        d = obj.__dict__
        raw = d.get('_raw_bodies')
        if isinstance(raw, str):
            non_ball_bodies_key(obj)
            raw = _decode_json(raw)
            d['_raw_bodies'] = raw
        val = None if raw is None else {b[0]: (b[1], (b[2], b[3], b[4])) for b in raw}
        d['bodies'] = val
        if 'turns' in d:
            d.pop('_raw_bodies', None)
        return val


class _LazyTurns:
    """Non-data descriptor: decodes State.turns once on first access and caches in __dict__."""

    def __get__(self, obj: State | None, owner: type | None = None):
        if obj is None:
            return None
        d = obj.__dict__
        raw = d.get('_raw_bodies')
        if isinstance(raw, str):
            non_ball_bodies_key(obj)
            raw = _decode_json(raw)
            d['_raw_bodies'] = raw
        if raw and len(raw[0]) >= 14:
            val = {
                b[0]: (b[5], b[6], b[7], b[8], b[9], b[10], b[11], b[12], b[13])
                for b in raw
            }
        else:
            val = None
        d['turns'] = val
        if 'bodies' in d:
            d.pop('_raw_bodies', None)
        return val


State.bodies = _LazyBodies()  # type: ignore[assignment]
State.turns = _LazyTurns()  # type: ignore[assignment]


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
    def from_reply(cls, keys: int, doc: dict[str, Any]) -> Probe:
        return cls(
            keys,
            doc['frame'],
            doc['deaths'],
            doc['checkpoints'],
            doc['finished'],
            tuple(doc['at']),
            doc['speed'],
            tuple(doc.get('velocity', (0.0, 0.0, 0.0))),
        )


def read_state(line: str | dict[str, Any]) -> State:
    doc = json.loads(line) if isinstance(line, str) else line
    play, ball = doc['gameplay'], doc.get('ball')
    raw_bodies = doc.get('bodies')
    grounded = play.get('grounded')
    camera = doc.get('camera')
    st = State.__new__(State)
    d = st.__dict__
    d['frame'] = doc['frame']
    d['deaths'] = play['deaths']
    d['checkpoints'] = play['checkpoints']
    d['finished'] = play['finished']
    d['ball'] = ball['name'].replace('Ball_', '') if ball else ''
    d['at'] = tuple(ball['position']) if ball else (0.0, 0.0, 0.0)
    d['velocity'] = tuple(ball['velocity']) if ball else (0.0, 0.0, 0.0)
    d['next'] = doc['steer']['next'] if 'steer' in doc else None
    d['grounded'] = tuple(grounded) if grounded is not None else None
    d['camera'] = tuple(camera) if camera is not None and len(camera) == 4 else None
    d['keys'] = int(doc.get('keys', 0))
    if raw_bodies is None:
        d['bodies'] = None
        d['turns'] = None
    else:
        d['_raw_bodies'] = raw_bodies
    return st


def stage_runtime_files(work: Path, runtime_files: Sequence[tuple[str, Path]]) -> None:
    """Copy custom runtime files (e.g. Levelinit.nmo, PH/*.nmo) into a staged `--write` folder."""
    for rel_name, src_path in runtime_files:
        target = work / rel_name
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(src_path, target)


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
    runtime_files: Sequence[tuple[str, Path]] = (),
    run_input: ResolvedRunInput | None = None,
) -> subprocess.Popen:
    """Stage the level, optional custom PH/Levelinit runtime files, and harness for control."""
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
    if run_input is not None:
        if (source.resolve(), game.resolve()) != (run_input.level_nmo, run_input.game):
            raise ValueError('control launch differs from pinned run input')
        base = run_input.at(sector, ball).stage(work.resolve())
    else:
        shutil.copyfile(source, work / 'Level_01.NMO')
        stage_runtime_files(work, runtime_files)
        base = harness.ensure(nmo, sector, ball)
    env = harness.run_env(nmo)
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


@dataclass(frozen=True)
class ControlReplayResult:
    """Raw + parsed boundary snapshots from an independent `--physics ivp` frame-0 replay."""

    opening_raw: dict[str, Any]
    opening_state: State
    post_setup_raw: dict[str, Any]
    post_setup_state: State
    final_raw: dict[str, Any]
    final_state: State
    executed_opening: tuple[str, ...]
    steps_executed: int
    exit_code: int | None


def replay_control_commands(
    nmo: Nmo,
    game: Path,
    level: int | Path,
    commands: Sequence[str],
    *,
    sector: int = 1,
    ball: str = 'Wood',
    setup_commands: Sequence[str] = (),
    enable_bodies: bool = True,
    extra_opening: Sequence[str] = (),
    runtime_files: Sequence[tuple[str, Path]] = (),
    run_input: ResolvedRunInput | None = None,
    trace: Path | None = None,
    steer_log: Path | None = None,
    observe_opening: Callable[[State], bool] | None = None,
    on_opening: Callable[[dict[str, Any], State], bool | None] | None = None,
    on_setup_step: Callable[[int, str, dict[str, Any], State], bool | None] | None = None,
    on_step: Callable[[int, str, dict[str, Any], State], bool | None] | None = None,
) -> ControlReplayResult:
    """Run commands in a brand-new `--physics ivp` frame-0 process and deliver raw + parsed replies.

    This helper handles process isolation, opening verification, setup/episode separation,
    and clean exit checking while leaving all domain acceptance predicates to the caller.
    """
    game_path = Path(game).resolve()
    level_arg: int | Path = Path(level).resolve() if isinstance(level, (Path, str)) else int(level)
    with tempfile.TemporaryDirectory(prefix='control-replay-') as td:
        with launch_control(
            nmo,
            game_path,
            level_arg,
            Path(td),
            sector,
            ball=ball,
            trace=trace,
            steer_log=steer_log,
            region=False,
            pool=0,
            runtime_files=runtime_files,
            run_input=run_input,
        ) as proc:
            assert proc.stdin is not None and proc.stdout is not None

            def _send(cmd: str) -> tuple[dict[str, Any], State]:
                proc.stdin.write(cmd + '\n')
                proc.stdin.flush()
                line = proc.stdout.readline()
                if not line:
                    raise RuntimeError(f'control replay ended unexpectedly on {cmd!r}')
                raw = json.loads(line)
                return raw, read_state(raw)

            exit_code: int | None = None
            executed_opening: list[str] = []
            steps_executed = 0
            try:
                first_line = proc.stdout.readline()
                if not first_line:
                    raise RuntimeError('control replay exited before initial state')
                raw = json.loads(first_line)
                state = read_state(raw)
                target = steer_from(sector)
                if observe_opening is not None:
                    executed_opening.append('bodies 2')
                    raw, state = _send('bodies 2')
                sampling = observe_opening is not None and observe_opening(state)
                while state.frame < target:
                    prev_frame = state.frame
                    step_cmd = f'step {1 if sampling else target - state.frame} 0'
                    executed_opening.append(step_cmd)
                    raw, state = _send(step_cmd)
                    if sampling and observe_opening is not None:
                        sampling = observe_opening(state)
                    if state.frame <= prev_frame:
                        raise RuntimeError(
                            f'control replay opening stalled at frame {state.frame} (< {target})'
                        )
                if enable_bodies:
                    executed_opening.append('bodies 2')
                    raw, state = _send('bodies 2')
                for extra_cmd in extra_opening:
                    executed_opening.append(extra_cmd)
                    raw, state = _send(extra_cmd)

                opening_raw, opening_state = raw, state
                stop = False
                if on_opening is not None and on_opening(opening_raw, opening_state) is False:
                    stop = True

                if not stop:
                    for s_idx, cmd in enumerate(setup_commands):
                        raw, state = _send(cmd)
                        if on_setup_step is not None and on_setup_step(s_idx, cmd, raw, state) is False:
                            stop = True
                            break
                post_setup_raw, post_setup_state = raw, state

                if not stop:
                    for c_idx, cmd in enumerate(commands):
                        raw, state = _send(cmd)
                        steps_executed += 1
                        if on_step is not None and on_step(c_idx, cmd, raw, state) is False:
                            break

                proc.communicate(timeout=10)
                exit_code = proc.returncode
            finally:
                if proc.poll() is None:
                    proc.kill()
                    proc.wait()

    return ControlReplayResult(
        opening_raw=opening_raw,
        opening_state=opening_state,
        post_setup_raw=post_setup_raw,
        post_setup_state=post_setup_state,
        final_raw=raw,
        final_state=state,
        executed_opening=tuple(executed_opening),
        steps_executed=steps_executed,
        exit_code=exit_code,
    )


_POOL_CAPABILITY_CACHE: dict[tuple[str, int, int], bool] = {}
_EARLY_STOP_CAPABILITY_CACHE: dict[tuple[str, int, int], bool] = {}


def clear_capability_cache() -> None:
    """Clear the per-executable CLI capability caches (primarily for tests)."""
    _POOL_CAPABILITY_CACHE.clear()
    _EARLY_STOP_CAPABILITY_CACHE.clear()


def _executable_cache_key(executable: str) -> tuple[str, int, int] | None:
    exe = Path(executable)
    try:
        if not exe.is_file():
            return None
        st = exe.stat()
        return (str(exe.resolve()), int(st.st_mtime_ns), int(st.st_size))
    except OSError:
        return None


def supports_checkpoint_pool(nmo: Nmo, *, timeout: float = 5.0) -> bool:
    """Cache only a frame-zero setup reply or the CLI's explicit disabled-build result."""
    cache_key = _executable_cache_key(nmo.executable)
    if cache_key is not None and cache_key in _POOL_CAPABILITY_CACHE:
        return _POOL_CAPABILITY_CACHE[cache_key]
    try:
        scene = harness.ensure(nmo)
        with tempfile.TemporaryDirectory(prefix='pool-capability-') as td:
            proc = subprocess.run(
                [
                    nmo.executable,
                    'behavior',
                    'run',
                    '--control',
                    '--pool',
                    '1',
                    '--physics',
                    'ivp-region',
                    '--observe',
                    'Ball_Wood',
                    str(scene),
                ],
                input='{"id":1,"op":"setup"}\n{"id":2,"op":"close"}\n',
                cwd=td,
                capture_output=True,
                text=True,
                encoding='utf-8',
                errors='replace',
                timeout=timeout,
                check=False,
            )
        if (
            proc.returncode
            and 'Error: --pool requires native IVP checkpoints' in proc.stderr.splitlines()
        ):
            supported = False
        else:
            if proc.returncode != 0:
                return False
            first, last = (json.loads(line) for line in proc.stdout.splitlines())
            if not (
                first['id'] == 1
                and first['ok'] is True
                and first['state']['frame'] == 0
                and first['state']['probe_backend'] == 'checkpoint'
                and last['id'] == 2
                and last['ok'] is True
            ):
                return False
            supported = True
    except (OSError, RuntimeError, subprocess.SubprocessError, KeyError, TypeError, ValueError):
        return False
    if cache_key is not None:
        _POOL_CAPABILITY_CACHE[cache_key] = supported
    return supported


def supports_steer_early_stop(nmo: Nmo, *, timeout: float = 5.0) -> bool:
    """Whether the nmo CLI control parser accepts optional miny= and stall= steer modifiers."""
    cache_key = _executable_cache_key(nmo.executable)
    if cache_key is not None and cache_key in _EARLY_STOP_CAPABILITY_CACHE:
        return _EARLY_STOP_CAPABILITY_CACHE[cache_key]
    try:
        scene = harness.ensure(nmo)
        with tempfile.TemporaryDirectory(prefix='steer-capability-') as td:
            proc = subprocess.run(
                [
                    nmo.executable,
                    'behavior',
                    'run',
                    '--control',
                    '--physics',
                    'ivp',
                    '--observe',
                    'Ball_Wood',
                    str(scene),
                ],
                input='steer 0 0\nquit\n',
                cwd=td,
                capture_output=True,
                text=True,
                encoding='utf-8',
                errors='replace',
                timeout=timeout,
                check=False,
            )
        supported = '[miny=Y]' in proc.stderr and '[stall=N' in proc.stderr
    except (OSError, RuntimeError, subprocess.SubprocessError, ValueError):
        return False
    if cache_key is not None:
        _EARLY_STOP_CAPABILITY_CACHE[cache_key] = supported
    return supported


def resolve_backend(nmo: Nmo, backend: str = 'auto') -> str:
    """Resolve `'auto' | 'pool' | 'fork'` into a concrete backend without silent pool downgrade."""
    if backend == 'auto':
        if supports_checkpoint_pool(nmo):
            return 'pool'
        backend = 'fork'
    if backend == 'pool':
        if not supports_checkpoint_pool(nmo):
            raise RuntimeError(
                f'requested backend="pool", but {nmo.executable!r} does not support native IVP checkpoints'
            )
        return 'pool'
    if backend == 'fork':
        if not hasattr(os, 'mkfifo'):
            raise RuntimeError('this platform requires an nmo with checkpoint pool support')
        return 'fork'
    raise ValueError(f'unsupported backend {backend!r} (expected "auto", "pool", or "fork")')


def validate_camera_axes(
    camera: Sequence[float] | None,
) -> tuple[float, float, float, float] | None:
    """Validate and unit-normalize flat camera axes `(fx, fz, rx, rz)`, or return `None`."""
    if camera is None or len(camera) != 4:
        return None
    try:
        fx, fz, rx, rz = (float(camera[0]), float(camera[1]), float(camera[2]), float(camera[3]))
    except (TypeError, ValueError):
        return None
    if not (math.isfinite(fx) and math.isfinite(fz) and math.isfinite(rx) and math.isfinite(rz)):
        return None
    fl = math.hypot(fx, fz)
    rl = math.hypot(rx, rz)
    if fl <= 1e-6 or rl <= 1e-6:
        return None
    fx, fz = fx / fl, fz / fl
    rx, rz = rx / rl, rz / rl
    # Reject collinear or degenerate forward/right basis vectors.
    if abs(fx * rz - fz * rx) < 0.25:
        return None
    return (fx, fz, rx, rz)


def world_dir_to_key(
    dx: float,
    dz: float,
    camera: Sequence[float] | None,
    *,
    fallback: Sequence[float] | None = None,
    threshold: float = 0.25,
) -> int:
    """Project desired world `(dx, dz)` direction onto Ballance key bitmask using validated camera axes.

    Returns `0` when neither `camera` nor `fallback` provides valid non-degenerate axes
    (allowing callers to fall back to the last valid camera frame or directionless actions).
    """
    axes = validate_camera_axes(camera)
    if axes is None and fallback is not None:
        axes = validate_camera_axes(fallback)
    if axes is None:
        return 0
    ln = math.hypot(dx, dz)
    if not math.isfinite(ln) or ln <= 1e-9:
        return 0
    ux, uz = dx / ln, dz / ln
    fx, fz, rx, rz = axes
    fwd = ux * fx + uz * fz
    rgt = ux * rx + uz * rz
    mask = 0
    if fwd > threshold:
        mask |= UP
    elif fwd < -threshold:
        mask |= DOWN
    if rgt > threshold:
        mask |= RIGHT
    elif rgt < -threshold:
        mask |= LEFT
    return mask


def extract_ball_trace_csv(
    physics_log: Path,
    out_csv: Path,
    *,
    min_frame: int = 0,
) -> int:
    """Extract canonical per-frame `frame,x,y,z,speed,ball` CSV from `--physics-log` output.

    Preserves exact continuous-replay command boundaries (no command splitting) and
    produces the `(frame, x, y, z, speed, ball)` schema consumed by `export-scene --trace`
    and `view.overlays.trace_overlays`. Returns the number of written frames.
    """
    ball_names = set(BALL_ENTITY_NAMES.values())
    by_frame: dict[int, tuple[float, float, float, str]] = {}
    with Path(physics_log).open(encoding='utf-8', newline='') as stream:
        for row in csv.DictReader(stream):
            name = (row.get('name') or '').strip()
            if name not in ball_names:
                continue
            try:
                frame = int(row['frame'])
                if frame < min_frame:
                    continue
                x = float(row['m12'])
                y = float(row['m13'])
                z = float(row['m14'])
            except (TypeError, ValueError, KeyError):
                continue
            if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
                continue
            by_frame[frame] = (x, y, z, name.replace('Ball_', ''))

    out_path = Path(out_csv)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    ordered_frames = sorted(by_frame)
    if not ordered_frames:
        raise ValueError('replay physics log contains no ball frames')
    with tempfile.TemporaryDirectory(dir=out_path.parent) as td:
        staged = Path(td) / 'trace.csv'
        with staged.open('w', encoding='utf-8', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['frame', 'x', 'y', 'z', 'speed', 'ball'])
            prev: tuple[float, float, float] | None = None
            for frame in ordered_frames:
                x, y, z, ball = by_frame[frame]
                speed = 0.0 if prev is None else math.hypot(x - prev[0], z - prev[2])
                writer.writerow([frame, f'{x:.4f}', f'{y:.4f}', f'{z:.4f}', f'{speed:.4f}', ball])
                prev = (x, y, z)
        staged.replace(out_path)
    return len(ordered_frames)


__all__ = [
    'BALLS',
    'ControlReplayResult',
    'DOWN',
    'FRAME_MS',
    'LEFT',
    'MOST',
    'Point3',
    'Probe',
    'RIGHT',
    'STEER_FROM',
    'State',
    'UP',
    'clear_capability_cache',
    'extract_ball_trace_csv',
    'launch_control',
    'read_state',
    'replay_control_commands',
    'resolve_backend',
    'stage_runtime_files',
    'steer_from',
    'supports_checkpoint_pool',
    'validate_camera_axes',
    'world_dir_to_key',
]
