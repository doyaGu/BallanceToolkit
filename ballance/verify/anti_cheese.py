"""Automated fixed-seed anti-cheese fuzzer with fresh-world replay confirmation.

Consumes `gameplay_semantics.json` / `routes_witness.json` (or explicit forbidden
invariants) and runs deterministic adversarial dash, diagonal-lunge, wall-scrape,
and randomized burst episodes over `libnmo`'s checkpoint pool.

Strict verdict semantics:
  - `BREACHED` (`status='failed'`): an invariant violation was reproduced in an
    independent fresh-world replay (`--physics ivp`, frame 0), returning the
    exact replayable command trace and trigger frame.
  - `CLEAN_UNDER_BUDGET` (`status='passed'`): zero confirmed breaches within the
    configured seed and episode budget (explicitly bounded, never claimed as a
    mathematical proof).
"""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack, closing
import csv
from dataclasses import asdict, dataclass, replace
import math
from pathlib import Path
import random
import tempfile
import time
from typing import Any, Iterator, Sequence

from ..autoplay.sim import Sim
from ..core.types import BALL_ENTITY_NAMES
from ..core.nmo import Nmo
from ..runtime import (
    DOWN,
    MOST,
    ResolvedRunInput,
    State,
    UP,
    read_state,
    replay_control_commands,
    resolve_run_input,
    resolve_backend,
    world_dir_to_key,
)
from ..runtime.control import Point3
from ..runtime.bodies import bind_box, box_position
from .routes import detect_section_crossings
from .semantic_solver import (
    ACTION_KEYS,
    open_level_pool,
)

__all__ = [
    'AntiCheeseInvariant',
    'derive_anti_cheese_invariants',
    'evaluate_invariant_breach',
    'fuzz_anti_cheese',
]


@dataclass(frozen=True, slots=True)
class AntiCheeseInvariant:
    """One forbidden gameplay outcome that the anti-cheese fuzzer tries to violate."""

    invariant_id: str
    kind: str  # 'forbidden_zone' | 'forbidden_section' | 'blocked_push' | 'early_finish'
    description: str = ''
    # For `forbidden_zone`: axis-aligned 3D box (x0, x1, y0, y1, z0, z1).
    box: tuple[float, float, float, float, float, float] | None = None
    # For `forbidden_section`: oriented 3D section dict compatible with `detect_section_crossings`.
    section: dict[str, Any] | None = None
    # For `blocked_push`: bound movable body name + forbidden `(from_target -> target)` transition.
    body_name: str | None = None
    from_target: tuple[float, float, float] | None = None
    target: tuple[float, float, float] | None = None
    radius: float = 2.6
    # For `early_finish`: minimum checkpoints required before level finish is legal.
    min_checkpoints: int = 1
    # Optional hint coordinate to bias adversarial dashes toward the target boundary.
    attract_point: tuple[float, float, float] | None = None

    body_spawn: tuple[float, float, float] | None = None

    def __post_init__(self) -> None:
        if self.kind == 'blocked_push' and not (
            self.from_target and self.target and self.body_name
        ):
            raise ValueError('blocked push requires a body and both tile centers')
        if self.kind == 'forbidden_zone' and self.box is None:
            raise ValueError('forbidden zone requires box bounds')
        if self.kind == 'forbidden_section' and not self.section:
            raise ValueError('forbidden section requires a section')
        if self.kind not in ('blocked_push', 'forbidden_zone', 'forbidden_section', 'early_finish'):
            raise ValueError(f'unknown invariant kind: {self.kind}')

    def to_dict(self) -> dict[str, Any]:
        d = asdict(self)
        if self.box is not None:
            d['box'] = [round(v, 3) for v in self.box]
        if self.from_target is not None:
            d['from_target'] = [round(v, 3) for v in self.from_target]
        if self.target is not None:
            d['target'] = [round(v, 3) for v in self.target]
        if self.attract_point is not None:
            d['attract_point'] = [round(v, 3) for v in self.attract_point]
        return d


def _box_center(box: tuple[float, float, float, float, float, float]) -> tuple[float, float, float]:
    return (0.5 * (box[0] + box[1]), 0.5 * (box[2] + box[3]), 0.5 * (box[4] + box[5]))


def evaluate_invariant_breach(
    invariant: AntiCheeseInvariant,
    state: State,
    *,
    prev_state: State | None = None,
    grounded_only: bool = False,
    body_id: int | None = None,
) -> dict[str, Any] | None:
    """Return breach metadata if `state` (or `prev_state -> state`) violates `invariant` while alive."""
    if state.deaths > 0:
        return None
    if invariant.kind == 'forbidden_zone' and invariant.box is not None:
        x0, x1, y0, y1, z0, z1 = invariant.box
        px, py, pz = state.at
        if x0 <= px <= x1 and y0 <= py <= y1 and z0 <= pz <= z1:
            if grounded_only and state.grounded is None:
                return None
            return {
                'invariant_id': invariant.invariant_id,
                'kind': invariant.kind,
                'frame': state.frame,
                'position': [round(px, 4), round(py, 4), round(pz, 4)],
                'ball': state.ball,
            }
        return None

    if invariant.kind == 'forbidden_section' and invariant.section is not None:
        if prev_state is None or prev_state.deaths > 0:
            return None
        trace = [
            (prev_state.frame, prev_state.ball, prev_state.at[0], prev_state.at[1], prev_state.at[2]),
            (state.frame, state.ball, state.at[0], state.at[1], state.at[2]),
        ]
        crossings = detect_section_crossings(trace, [invariant.section])
        if not crossings:
            return None
        ev = crossings[0]
        return {
            'invariant_id': invariant.invariant_id,
            'kind': invariant.kind,
            'frame': int(ev['frame']),
            'direction': int(ev['direction']),
            'section_id': str(ev['section_id']),
            'position': list(ev['pos']),
            'ball': state.ball,
        }

    if invariant.kind == 'blocked_push' and invariant.body_name and invariant.target is not None:
        bpos = box_position(state, invariant.body_name, body_id)
        if bpos is None:
            return None
        dy = abs(bpos[1] - invariant.target[1])
        if dy > 3.0:
            return None
        assert invariant.from_target is not None
        if prev_state is None or prev_state.deaths > 0:
            return None
        prev_bpos = box_position(prev_state, invariant.body_name, body_id)
        if prev_bpos is None:
            return None
        ex = invariant.target[0] - invariant.from_target[0]
        ez = invariant.target[2] - invariant.from_target[2]
        elen = math.hypot(ex, ez)
        if elen <= 1e-6:
            return None
        ux, uz = ex / elen, ez / elen
        px, pz = -uz, ux
        mx = 0.5 * (invariant.from_target[0] + invariant.target[0])
        mz = 0.5 * (invariant.from_target[2] + invariant.target[2])
        prev_along = (prev_bpos[0] - mx) * ux + (prev_bpos[2] - mz) * uz
        prev_lat = abs((prev_bpos[0] - mx) * px + (prev_bpos[2] - mz) * pz)
        cur_along = (bpos[0] - mx) * ux + (bpos[2] - mz) * uz
        cur_lat = abs((bpos[0] - mx) * px + (bpos[2] - mz) * pz)
        corridor_hw = elen * 0.5
        # Require genuine directed crossing across the `(from_tile -> to_tile)` boundary seam
        # from the `from_tile` half-plane into the `to_tile` side (rejects legal side/opposite entries).
        if not (
            -elen <= prev_along < 0
            and 0 <= cur_along < elen
            and prev_lat <= corridor_hw
            and cur_lat <= corridor_hw
        ):
            return None
        return {
            'invariant_id': invariant.invariant_id,
            'kind': invariant.kind,
            'frame': state.frame,
            'body': invariant.body_name,
            'position': [round(bpos[0], 4), round(bpos[1], 4), round(bpos[2], 4)],
            'ball': state.ball,
        }

    if invariant.kind == 'early_finish':
        if state.finished and state.checkpoints < invariant.min_checkpoints:
            return {
                'invariant_id': invariant.invariant_id,
                'kind': invariant.kind,
                'frame': state.frame,
                'checkpoints': state.checkpoints,
                'required_checkpoints': invariant.min_checkpoints,
                'position': [round(v, 4) for v in state.at],
                'ball': state.ball,
            }
        return None

    return None


def derive_anti_cheese_invariants(
    semantics: dict[str, Any] | None = None,
    witness: dict[str, Any] | None = None,
    *,
    start_sector: int = 1,
) -> list[AntiCheeseInvariant]:
    """Derive declarative anti-cheese invariants from `gameplay_semantics.json` & `routes_witness.json`."""
    invariants: list[AntiCheeseInvariant] = []
    sem = semantics or {}

    # 1. Blocked box pushes in room puzzles (stopper / wall boundaries).
    for room in sem.get('rooms', ()):
        if int(room.get('sector', 1)) < start_sector:
            continue
        rid = str(room.get('entity_id') or 'room')
        tile_centers: dict[str, tuple[float, float, float]] = {
            str(t.get('local_id') or t['id']): (
                float(t['center'][0]),
                float(t['center'][1]),
                float(t['center'][2]),
            )
            for t in room.get('tiles', ())
            if ('local_id' in t or 'id' in t) and 'center' in t
        }
        boxes = list(room.get('boxes', ()))
        for idx, rule in enumerate(room.get('blocked_box_pushes', ()), start=1):
            from_tile = str(rule.get('from_tile') or '')
            to_tile = str(rule.get('to_tile') or '')
            if from_tile not in tile_centers or to_tile not in tile_centers or from_tile == to_tile:
                raise ValueError(f'{rid}: invalid blocked push {from_tile!r} -> {to_tile!r}')
            from_pos = tile_centers[from_tile]
            target = tile_centers[to_tile]
            for b in boxes:
                bname = str(b.get('native_name') or b.get('native_object') or b.get('entity_id') or '')
                if not bname:
                    continue
                invariants.append(
                    AntiCheeseInvariant(
                        invariant_id=f'{rid}/blocked_push/{idx}/{bname}',
                        kind='blocked_push',
                        description=f'Box {bname} must not bypass stopper from {from_tile or "?"} into {to_tile}',
                        body_name=bname,
                        body_spawn=tuple(b['spawn_position']) if b.get('spawn_position') else None,
                        from_target=from_pos,
                        target=target,
                        radius=2.5,
                        attract_point=from_pos or target,
                    )
                )

    # 2. Multi-sector checkpoint sequence guard (cannot finish before triggering checkpoints).
    cps = [cp for cp in sem.get('checkpoints', ()) if int(cp.get('sector_before', 1)) >= start_sector]
    if cps:
        invariants.append(
            AntiCheeseInvariant(
                invariant_id='level/no_checkpoint_skip_finish',
                kind='early_finish',
                description=f'Level finish requires all {len(cps)} checkpoint(s) first',
                min_checkpoints=len(cps),
            )
        )

    # 3. Decoy forbidden sections from `routes_witness.json` (preserve oriented normal & y bounds).
    wit = witness or {}
    for probe in wit.get('probes', ()):
        role = str(probe.get('role') or '')
        if not role.startswith('decoy_'):
            continue
        pid = str(probe.get('probe_id') or probe.get('id') or role)
        for f_idx, sec in enumerate(probe.get('forbidden_sections', ()), start=1):
            center = sec.get('center')
            if not center or len(center) < 3:
                continue
            cx, cy, cz = float(center[0]), float(center[1]), float(center[2])
            normal = sec.get('normal')
            if normal and len(normal) >= 3:
                sec_dict = {
                    'section_id': str(sec.get('section_id') or f'{pid}/forbidden_{f_idx}'),
                    'center': [cx, cy, cz],
                    'normal': [float(normal[0]), float(normal[1]), float(normal[2])],
                    'half_width': float(sec.get('half_width', 3.5)),
                    'y_min': float(sec.get('y_min', cy - 1.5)),
                    'y_max': float(sec.get('y_max', cy + 5.5)),
                }
                invariants.append(
                    AntiCheeseInvariant(
                        invariant_id=f'witness/{pid}/forbidden_{f_idx}',
                        kind='forbidden_section',
                        description=f'Decoy {pid} ({role}) must not cross forbidden section #{f_idx}',
                        section=sec_dict,
                        attract_point=(cx, cy, cz),
                    )
                )
            else:
                half_w = float(sec.get('half_width', 3.0))
                half_h = float(sec.get('half_height', 2.5))
                box = (cx - half_w, cx + half_w, cy - half_h, cy + half_h, cz - half_w, cz + half_w)
                invariants.append(
                    AntiCheeseInvariant(
                        invariant_id=f'witness/{pid}/forbidden_{f_idx}',
                        kind='forbidden_zone',
                        description=f'Decoy {pid} ({role}) must not breach forbidden zone #{f_idx}',
                        box=box,
                        attract_point=(cx, cy, cz),
                    )
                )

    return invariants


def _world_dir_to_key(
    dx: float,
    dz: float,
    camera: tuple[float, float, float, float] | None,
    *,
    fallback: tuple[float, float, float, float] | None = None,
) -> int:
    """Convert desired world `(dx, dz)` vector into Ballance key bitmask using validated camera axes."""
    return world_dir_to_key(dx, dz, camera, fallback=fallback)


def _generate_adversarial_episode(
    rng: random.Random,
    start_state: State,
    invariants: Sequence[AntiCheeseInvariant],
    *,
    episode_idx: int,
    steps_per_episode: int,
    step_frames: int,
) -> list[str]:
    """Generate one deterministic adversarial command sequence (targeted dash / edge lunge / random)."""
    # Pick an attract target from invariants if available.
    targets: list[tuple[float, float, float]] = []
    for inv in invariants:
        if inv.attract_point is not None:
            targets.append(inv.attract_point)
        elif inv.box is not None:
            targets.append(_box_center(inv.box))
        elif inv.target is not None:
            targets.append(inv.target)

    cmds: list[str] = []
    if targets:
        tgt = targets[episode_idx % len(targets)]
        mode = episode_idx % 4
        if mode == 0:
            # Mode 0: aggressive direct `steer` sprint straight into the forbidden boundary!
            total_f = min(MOST, max(60, steps_per_episode * step_frames))
            jx = rng.uniform(-1.5, 1.5)
            jz = rng.uniform(-1.5, 1.5)
            cmds.append(f'steer {total_f} 0 {tgt[0] + jx:.3f},{tgt[2] + jz:.3f}')
            return cmds
        if mode == 1:
            # Mode 1: sustained high-speed key lunge directly toward target (+ slight lateral drift).
            dx = tgt[0] - start_state.at[0]
            dz = tgt[2] - start_state.at[2]
            ln = math.hypot(dx, dz) or 1.0
            key = _world_dir_to_key(dx / ln, dz / ln, start_state.camera)
            if key == 0:
                key = rng.choice(ACTION_KEYS[1:])
            for s in range(steps_per_episode):
                k_use = key if s < steps_per_episode - 1 or rng.random() < 0.7 else rng.choice(ACTION_KEYS[1:])
                cmds.append(f'step {step_frames} {k_use}')
            return cmds
        if mode == 2:
            # Mode 2: reverse run-up then full-throttle diagonal launch toward target!
            dx = tgt[0] - start_state.at[0]
            dz = tgt[2] - start_state.at[2]
            ln = math.hypot(dx, dz) or 1.0
            back_key = _world_dir_to_key(-dx / ln, -dz / ln, start_state.camera)
            fwd_key = _world_dir_to_key(dx / ln, dz / ln, start_state.camera)
            cmds.append(f'step {step_frames} {back_key or DOWN}')
            for _ in range(max(1, steps_per_episode - 1)):
                cmds.append(f'step {step_frames} {fwd_key or UP}')
            return cmds

    # Mode 3 (or no spatial targets): deterministic randomized multi-burst fuzzing.
    for _ in range(steps_per_episode):
        k = rng.choice(ACTION_KEYS[1:])
        dur = rng.choice((max(10, step_frames // 2), step_frames, min(MOST, int(step_frames * 1.5))))
        cmds.append(f'step {dur} {k}')
    return cmds


class UnobservedEpisode(ValueError):
    """A required observation could not be identified in the recorded frames."""


_BALL_ENTITY_NAME_SET = frozenset(BALL_ENTITY_NAMES.values())


def _body_frames(
    path: Path,
    *,
    wanted_names: frozenset[str] | None = None,
    match_generic_boxes: bool = False,
    min_frame: int = 0,
) -> Iterator[tuple[int, dict[int, tuple[str, Point3]]]]:
    """Stream per-frame body positions from `--physics-log` CSV using indexed row reads.

    When `wanted_names` is supplied, rows for unrelated entities (and frames strictly
    below `min_frame`) are skipped before `float()` conversion while preserving exact
    frame boundaries.
    """
    with path.open(encoding='utf-8', newline='') as stream:
        reader = csv.reader(stream)
        header = next(reader, None)
        if not header:
            return
        idx_frame = header.index('frame')
        idx_id = header.index('id')
        idx_name = header.index('name')
        idx_m12 = header.index('m12')
        idx_m13 = header.index('m13')
        idx_m14 = header.index('m14')

        cur_frame: int | None = None
        cur_bodies: dict[int, tuple[str, Point3]] = {}
        for row in reader:
            frame = int(row[idx_frame])
            if frame < min_frame:
                continue
            if cur_frame is None:
                cur_frame = frame
            elif frame != cur_frame:
                yield cur_frame, cur_bodies
                cur_frame = frame
                cur_bodies = {}
            name = row[idx_name]
            if wanted_names is not None and name not in wanted_names:
                if not (match_generic_boxes and name.startswith('P_Box_MF')):
                    continue
            cur_bodies[int(row[idx_id])] = (
                name,
                (float(row[idx_m12]), float(row[idx_m13]), float(row[idx_m14])),
            )
        if cur_frame is not None:
            yield cur_frame, cur_bodies


def _scan_episode(
    run_input: ResolvedRunInput,
    nmo: Nmo,
    commands: Sequence[str],
    setup: Sequence[str],
    rules: Sequence[AntiCheeseInvariant],
) -> tuple[State, dict[str, Any] | None]:
    ends: list[State] = []
    bindings: dict[str, int] = {}

    def bind(st: State) -> None:
        for rule in rules:
            if rule.body_name and rule.body_name not in bindings:
                body = bind_box(st, rule.body_name, rule.body_spawn)
                if body is not None:
                    bindings[rule.body_name] = body

    def step(_index: int, _cmd: str, _raw: dict, st: State) -> None:
        ends.append(st)

    with tempfile.TemporaryDirectory(prefix='episode-frames-') as td:
        trace = Path(td) / 'physics.csv'
        result = replay_control_commands(
            nmo,
            run_input.game,
            run_input.level_nmo,
            commands,
            setup_commands=setup,
            sector=run_input.sector,
            ball=run_input.ball,
            run_input=run_input,
            trace=trace,
            on_step=step,
        )
        if result.exit_code != 0 or len(ends) != len(commands):
            raise UnobservedEpisode('incomplete continuous replay')
        prev = result.post_setup_state
        if prev.deaths or prev.finished:
            raise UnobservedEpisode('setup ended in a terminal state')
        # The IVP log uses the same entity IDs as bodies 2 and logs after each frame.
        has_body_rules = any(r.body_name for r in rules)
        wanted_names = _BALL_ENTITY_NAME_SET | frozenset(r.body_name for r in rules if r.body_name)
        watch_generic_boxes = any(
            r.body_name and r.body_spawn is not None and r.body_name.startswith('P_Box_')
            for r in rules
        )
        frames = _body_frames(
            trace,
            wanted_names=wanted_names,
            match_generic_boxes=watch_generic_boxes,
            min_frame=0 if has_body_rules else prev.frame + 1,
        )
        with closing(frames):
            sample = next(frames, None)
            while sample is not None and sample[0] <= prev.frame:
                if has_body_rules:
                    bind(replace(prev, bodies=sample[1]))
                sample = next(frames, None)
            occupied = {
                r.invariant_id
                for r in rules
                if setup and r.kind == 'forbidden_zone' and evaluate_invariant_breach(r, prev)
            }
            for index, end in enumerate(ends):
                for frame in range(prev.frame + 1, end.frame + 1):
                    # Control returns on the first death. Only preceding frames count.
                    if frame == end.frame and end.deaths:
                        return result.final_state, None
                    bodies = {}
                    if sample is not None and sample[0] == frame:
                        bodies = sample[1]
                        sample = next(frames, None)
                    balls = [
                        (name, pos)
                        for name, pos in bodies.values()
                        if name in _BALL_ENTITY_NAME_SET
                    ]
                    if len(balls) != 1 and any(
                        r.kind in ('forbidden_zone', 'forbidden_section') for r in rules
                    ):
                        raise UnobservedEpisode(f'cannot identify a unique player at frame {frame}')
                    name, pos = balls[0] if len(balls) == 1 else ('', prev.at)
                    state = replace(
                        end if frame == end.frame else prev,
                        frame=frame,
                        ball=name.removeprefix('Ball_'),
                        at=pos,
                        bodies=bodies,
                    )
                    bind(state)
                    for rule in rules:
                        body = bindings.get(rule.body_name or '')
                        if rule.kind == 'blocked_push' and body not in bodies:
                            raise UnobservedEpisode(
                                f'{rule.invariant_id}: unbound body at frame {frame}'
                            )
                        observed = state
                        if rule.kind == 'early_finish':
                            observed = replace(
                                state,
                                checkpoints=state.checkpoints - result.opening_state.checkpoints,
                            )
                        hit = evaluate_invariant_breach(
                            rule, observed, prev_state=prev, body_id=body
                        )
                        if rule.invariant_id in occupied:
                            if hit is None:
                                occupied.remove(rule.invariant_id)
                            continue
                        if hit is not None:
                            return result.final_state, {**hit, 'command_index': index}
                    prev = state
                if end.finished:
                    break
    return result.final_state, None


def _confirm_breach_fresh_world(
    nmo: Nmo,
    game: Path,
    level_nmo: Path,
    commands: Sequence[str],
    invariant: AntiCheeseInvariant,
    *,
    sector: int,
    ball: str,
    setup_commands: Sequence[str] = (),
    runtime_files: Sequence[tuple[str, Path]] = (),
    expected_sha256: str | None = None,
    run_input: ResolvedRunInput | None = None,
) -> dict[str, Any] | None:
    if run_input is None:
        run_input = resolve_run_input(level_nmo, nmo, game, sector=sector, ball=ball)
        if runtime_files:
            raise ValueError('pass the resolved project input to replay with dependencies')
    if expected_sha256 is not None and expected_sha256 != run_input.nmo_sha256:
        raise ValueError('level digest mismatch before breach confirmation')
    run_input.verify_pinned_digest()
    return _scan_episode(run_input, nmo, commands, setup_commands, [invariant])[1]


def fuzz_anti_cheese(
    source: Path | int | ResolvedRunInput,
    nmo: Nmo,
    game: Path,
    *,
    invariants: Sequence[AntiCheeseInvariant] | None = None,
    setup_commands: Sequence[str] = (),
    seed: int = 1,
    episodes: int = 24,
    steps_per_episode: int = 6,
    step_frames: int = 35,
    workers: int = 1,
    backend: str = 'auto',
    sector: int = 1,
    ball: str | None = None,
    stop_on_first_breach: bool = True,
) -> dict[str, Any]:
    """Run deterministic fixed-seed adversarial fuzzing against anti-cheese invariants.

    Every candidate breach found in the checkpoint pool is confirmed by independent
    fresh-world replay (`--physics ivp`) before reporting `BREACHED`.
    """
    run_input = (
        source
        if isinstance(source, ResolvedRunInput)
        else resolve_run_input(source, nmo, game, sector=sector, ball=ball)
    )
    semantics = run_input.load_semantics()
    witness = run_input.load_witness()
    level_nmo = run_input.level_nmo

    inv_list = (
        list(invariants)
        if invariants is not None
        else derive_anti_cheese_invariants(semantics, witness, start_sector=run_input.sector)
    )
    if not inv_list:
        return {
            'status': 'skipped',
            'verdict': 'NO_INVARIANTS',
            'level': str(level_nmo),
            'nmo_sha256': run_input.nmo_sha256,
            'run_input': run_input.to_metadata_dict(),
            'seed': seed,
            'episodes_run': 0,
            'breaches': [],
            'note': 'No anti-cheese invariants derived or supplied.',
        }

    rng = random.Random(int(seed))
    t0 = time.perf_counter()
    eff_backend = resolve_backend(nmo, backend)
    use_pool = eff_backend == 'pool'
    eff_workers = max(1, int(workers)) if use_pool else 1

    if episodes < 1 or steps_per_episode < 1 or not 1 <= step_frames <= MOST:
        raise ValueError(
            'episodes and steps_per_episode must be positive and step_frames must be in 1..10000'
        )
    episodes_budget = int(episodes)
    setup_list = list(setup_commands)
    confirmed_breaches: list[dict[str, Any]] = []
    worker_errors: list[str] = []
    replay_mismatches = 0
    coverage_error = None
    episodes_run = 0
    episodes_completed = 0
    total_frames = 0
    peak_rss: int | None = None

    try:
        with tempfile.TemporaryDirectory(prefix='anticheese-fuzz-') as td, ExitStack() as stack:
            client = None
            sim = None
            if use_pool:
                client, node, base, _ = stack.enter_context(
                    open_level_pool(
                        nmo,
                        run_input.game,
                        level_nmo,
                        Path(td),
                        sector=run_input.sector,
                        ball=run_input.ball,
                        workers=eff_workers,
                        run_input=run_input,
                    )
                )
                stack.callback(client.request, 'release', node=node)
                if setup_list:
                    rep = client.request('advance', node=node, commands=setup_list)
                    node, base = int(rep['node']), read_state(rep['state'])
                    stack.callback(client.request, 'release', node=node)
            else:
                sim = Sim.start(
                    nmo,
                    run_input.game,
                    level_nmo,
                    Path(td),
                    sector=run_input.sector,
                    ball=run_input.ball,
                    backend='fork',
                    run_input=run_input,
                )
                stack.callback(sim.close)
                for cmd in setup_list:
                    sim.run(cmd)
                base = sim.state
            if base.deaths or base.finished:
                raise UnobservedEpisode('setup ended in a terminal state')
            scan_pool = (
                stack.enter_context(ThreadPoolExecutor(max_workers=eff_workers))
                if eff_workers > 1
                else None
            )
            for start in range(0, episodes_budget, eff_workers):
                batch = [
                    _generate_adversarial_episode(
                        rng,
                        base,
                        inv_list,
                        episode_idx=i,
                        steps_per_episode=steps_per_episode,
                        step_frames=step_frames,
                    )
                    for i in range(start, min(start + eff_workers, episodes_budget))
                ]
                episodes_run += len(batch)
                outcomes: dict[int, State] = {}
                if client is not None and eff_workers > 1:
                    jobs = client.request(
                        'submit_batch',
                        items=[dict(action='probe', node=node, commands=cmds) for cmds in batch],
                    )['jobs']
                    pending = {job['job']: i for i, job in enumerate(jobs)}
                    while pending:
                        for reply in client.request('wait_any', jobs=list(pending))['results']:
                            i = pending.pop(reply['job'])
                            if reply['ok']:
                                outcomes[i] = read_state(reply['state'])
                            else:
                                worker_errors.append(str(reply.get('error', 'probe failed')))
                elif client is not None:
                    outcomes[0] = read_state(
                        client.request('probe', node=node, commands=batch[0])['state']
                    )
                else:
                    child = sim.fork()
                    try:
                        for cmd in batch[0]:
                            child.run(cmd)
                        outcomes[0] = child.state
                    finally:
                        child.close()
                ordered_indices = sorted(outcomes)
                scan_futures = (
                    {
                        i: scan_pool.submit(
                            _scan_episode, run_input, nmo, batch[i], setup_list, inv_list
                        )
                        for i in ordered_indices
                    }
                    if scan_pool is not None and len(ordered_indices) > 1
                    else None
                )
                try:
                    for i in ordered_indices:
                        last = outcomes[i]
                        total_frames += max(0, last.frame - base.frame)
                        cmds = batch[i]
                        if scan_futures is not None:
                            observed, hit = scan_futures[i].result()
                        else:
                            observed, hit = _scan_episode(
                                run_input, nmo, cmds, setup_list, inv_list
                            )
                        if (last.frame, last.deaths, last.finished, last.checkpoints, last.ball) != (
                            observed.frame,
                            observed.deaths,
                            observed.finished,
                            observed.checkpoints,
                            observed.ball,
                        ) or math.dist(last.at, observed.at) > 0.001:
                            replay_mismatches += 1
                            continue
                        episodes_completed += 1
                        if hit is None:
                            continue
                        rule = next(r for r in inv_list if r.invariant_id == hit['invariant_id'])
                        prefix = cmds[: hit['command_index'] + 1]
                        confirmed = _confirm_breach_fresh_world(
                            nmo,
                            run_input.game,
                            level_nmo,
                            prefix,
                            rule,
                            sector=run_input.sector,
                            ball=run_input.ball,
                            setup_commands=setup_list,
                            run_input=run_input,
                        )
                        if confirmed != hit:
                            replay_mismatches += 1
                            continue
                        confirmed_breaches.append(
                            {
                                **confirmed,
                                'episode': start + i,
                                'description': rule.description,
                                'setup_commands': list(setup_list),
                                'episode_commands': list(prefix),
                                'commands': setup_list + list(prefix),
                                'replay_verified': True,
                            }
                        )
                        if stop_on_first_breach:
                            break
                finally:
                    if scan_futures is not None:
                        for fut in scan_futures.values():
                            fut.cancel()
                if confirmed_breaches and stop_on_first_breach:
                    break
        run_input.verify_pinned_digest()
        if client is not None:
            peak_rss = client.peak_rss
    except UnobservedEpisode as exc:
        replay_mismatches += 1
        coverage_error = str(exc)
    except (RuntimeError, OSError, ValueError) as exc:
        worker_errors.append(str(exc))

    elapsed_s = round(time.perf_counter() - t0, 3)
    breached = bool(confirmed_breaches)
    if breached:
        status = 'failed'
        verdict = 'BREACHED'
        note = f'Confirmed {len(confirmed_breaches)} breach(es) via independent fresh-world replay.'
    elif worker_errors:
        status = 'failed'
        verdict = 'ERROR'
        note = f'Fuzzing aborted or dropped {len(worker_errors)} worker job(s): {worker_errors[0]}'
    elif replay_mismatches > 0 or episodes_completed < episodes_budget:
        status = 'inconclusive'
        verdict = 'INCONCLUSIVE (incomplete coverage or replay mismatch)'
        note = (
            f'Completed {episodes_completed}/{episodes_budget} episodes with '
            f'{replay_mismatches} unconfirmed replay mismatch(es); cannot claim CLEAN_UNDER_BUDGET.'
        )
    else:
        status = 'passed'
        verdict = 'CLEAN_UNDER_BUDGET'
        note = 'No breach found within fixed-seed fuzz budget (not a mathematical proof).'

    return {
        'status': status,
        'verdict': verdict,
        'level': str(level_nmo),
        'nmo_sha256': run_input.nmo_sha256,
        'backend': eff_backend,
        'run_input': run_input.to_metadata_dict(),
        'seed': int(seed),
        'workers': eff_workers,
        'episodes_budget': episodes_budget,
        'episodes_run': episodes_run,
        'episodes_completed': episodes_completed,
        'total_frames': total_frames,
        'elapsed_seconds': elapsed_s,
        'peak_rss_bytes': peak_rss,
        'worker_errors': worker_errors,
        'coverage_error': coverage_error,
        'replay_mismatches': replay_mismatches,
        'invariants': [inv.to_dict() for inv in inv_list],
        'breaches': confirmed_breaches,
        'note': note,
    }
