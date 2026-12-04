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

from dataclasses import asdict, dataclass
import math
from pathlib import Path
import random
import tempfile
import time
from typing import Any, Sequence

from ..autoplay.sim import Sim
from ..core import project
from ..core.nmo import Nmo
from ..runtime import (
    DOWN,
    ResolvedRunInput,
    State,
    UP,
    read_state,
    replay_control_commands,
    resolve_run_input,
    supports_checkpoint_pool,
    world_dir_to_key,
)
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


def _find_exact_body_pos(state: State, body_name: str) -> tuple[float, float, float] | None:
    if not state.bodies:
        return None
    for _bid, (name, bpos) in state.bodies.items():
        if name == body_name:
            return bpos
    return None


def evaluate_invariant_breach(
    invariant: AntiCheeseInvariant,
    state: State,
    *,
    prev_state: State | None = None,
    grounded_only: bool = False,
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
        bpos = _find_exact_body_pos(state, invariant.body_name)
        if bpos is None:
            return None
        dy = abs(bpos[1] - invariant.target[1])
        if dy > 3.0:
            return None
        if invariant.from_target is not None:
            if prev_state is None or prev_state.deaths > 0:
                return None
            prev_bpos = _find_exact_body_pos(prev_state, invariant.body_name)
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
            corridor_hw = max(invariant.radius, 2.5)
            # Require genuine directed crossing across the `(from_tile -> to_tile)` boundary seam
            # from the `from_tile` half-plane into the `to_tile` side (rejects legal side/opposite entries).
            if not (
                -elen <= prev_along <= 0.25
                and 0.25 < cur_along <= elen
                and prev_lat <= corridor_hw
                and cur_lat <= corridor_hw
            ):
                return None
        else:
            dx = bpos[0] - invariant.target[0]
            dz = bpos[2] - invariant.target[2]
            if math.hypot(dx, dz) > invariant.radius:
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
) -> list[AntiCheeseInvariant]:
    """Derive declarative anti-cheese invariants from `gameplay_semantics.json` & `routes_witness.json`."""
    invariants: list[AntiCheeseInvariant] = []
    sem = semantics or {}

    # 1. Blocked box pushes in room puzzles (stopper / wall boundaries).
    for room in sem.get('rooms', ()):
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
            if to_tile not in tile_centers:
                continue
            from_pos = tile_centers.get(from_tile)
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
                        from_target=from_pos,
                        target=target,
                        radius=2.5,
                        attract_point=from_pos or target,
                    )
                )

    # 2. Multi-sector checkpoint sequence guard (cannot finish before triggering checkpoints).
    cps = list(sem.get('checkpoints', ()))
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
            total_f = max(60, steps_per_episode * step_frames)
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
        dur = rng.choice((max(10, step_frames // 2), step_frames, int(step_frames * 1.5)))
        cmds.append(f'step {dur} {k}')
    return cmds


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
) -> dict[str, Any] | None:
    """Replay `setup_commands` then `commands` from frame 0 in a brand-new `nmo` process.

    Invariants are evaluated ONLY during `commands` (after `setup_commands` complete) so
    setup transitions cannot mask or falsely confirm an episode breach.
    """
    level_path = Path(level_nmo).resolve()
    if expected_sha256 is not None:
        actual_sha = project.digest(level_path)
        if actual_sha != expected_sha256:
            raise ValueError(
                f'level NMO changed before breach confirmation ({level_path}): '
                f'expected {expected_sha256[:12]}, got {actual_sha[:12]}'
            )

    setup_died = False
    prev_state: list[State | None] = [None]
    breach_hit: list[dict[str, Any] | None] = [None]

    def _on_opening(_raw: dict[str, Any], st: State) -> bool | None:
        prev_state[0] = st
        return None

    def _on_setup(_idx: int, _cmd: str, _raw: dict[str, Any], st: State) -> bool | None:
        nonlocal setup_died
        prev_state[0] = st
        if st.deaths > 0:
            setup_died = True
            return False
        return None

    def _on_step(cmd_idx: int, _cmd: str, _raw: dict[str, Any], st: State) -> bool | None:
        hit = evaluate_invariant_breach(invariant, st, prev_state=prev_state[0])
        if hit is not None:
            breach_hit[0] = {**hit, 'command_index': cmd_idx}
            return False
        prev_state[0] = st
        if st.deaths > 0:
            return False
        return None

    try:
        res = replay_control_commands(
            nmo,
            game,
            level_path,
            commands,
            sector=sector,
            ball=ball,
            setup_commands=setup_commands,
            enable_bodies=True,
            runtime_files=runtime_files,
            on_opening=_on_opening,
            on_setup_step=_on_setup,
            on_step=_on_step,
        )
    except RuntimeError:
        return None
    if setup_died or res.exit_code not in (0, None):
        return None
    return breach_hit[0]


def _resolve_fuzz_backend(nmo: Nmo, backend: str) -> str:
    if backend == 'auto':
        return 'pool' if supports_checkpoint_pool(nmo) else 'fork'
    if backend == 'pool':
        if not supports_checkpoint_pool(nmo):
            raise RuntimeError(
                f'requested backend="pool", but {nmo.executable!r} does not support native IVP checkpoints'
            )
        return 'pool'
    if backend == 'fork':
        return 'fork'
    raise ValueError(f'unsupported backend {backend!r} (expected "auto", "pool", or "fork")')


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
        else derive_anti_cheese_invariants(semantics, witness)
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
    eff_backend = _resolve_fuzz_backend(nmo, backend)
    use_pool = eff_backend == 'pool'
    eff_workers = max(1, int(workers)) if use_pool else 1

    episodes_budget = max(1, int(episodes))
    setup_list = list(setup_commands)
    confirmed_breaches: list[dict[str, Any]] = []
    worker_errors: list[str] = []
    replay_mismatches = 0
    episodes_run = 0
    episodes_completed = 0
    total_frames = 0
    peak_rss: int | None = None

    def _confirm_candidate(
        inv: AntiCheeseInvariant,
        ep_idx: int,
        ep_cmds: list[str],
        pool_hit: dict[str, Any],
    ) -> bool:
        nonlocal replay_mismatches
        run_input.verify_pinned_digest()
        replay_hit = _confirm_breach_fresh_world(
            nmo,
            run_input.game,
            level_nmo,
            ep_cmds,
            inv,
            sector=run_input.sector,
            ball=run_input.ball,
            setup_commands=setup_list,
            runtime_files=run_input.runtime_files,
            expected_sha256=run_input.nmo_sha256,
        )
        if replay_hit is None:
            replay_mismatches += 1
            return False
        confirmed_breaches.append(
            {
                **replay_hit,
                'description': inv.description,
                'episode': ep_idx,
                'setup_commands': list(setup_list),
                'episode_commands': list(ep_cmds),
                'commands': list(setup_list) + list(ep_cmds),
                'pool_frame': pool_hit['frame'],
                'replay_verified': True,
            }
        )
        return True

    with tempfile.TemporaryDirectory(prefix='anticheese-fuzz-') as td:
        if use_pool:
            with open_level_pool(
                nmo,
                run_input.game,
                level_nmo,
                Path(td),
                sector=run_input.sector,
                ball=run_input.ball,
                workers=eff_workers,
                runtime_files=run_input.runtime_files,
            ) as (client, root_node, root_state, _opening):
                base_node = root_node
                base_state = root_state
                extra_nodes: list[int] = []
                if setup_list:
                    rep = client.request('advance', node=root_node, commands=setup_list)
                    base_node = int(rep['node'])
                    extra_nodes.append(base_node)
                    base_state = read_state(rep['state'])

                # Pre-generate all deterministic episode scripts from `seed`.
                ep_scripts = [
                    (
                        ep_i,
                        _generate_adversarial_episode(
                            rng,
                            base_state,
                            inv_list,
                            episode_idx=ep_i,
                            steps_per_episode=steps_per_episode,
                            step_frames=step_frames,
                        ),
                    )
                    for ep_i in range(episodes_budget)
                ]

                # Single-command episodes safely use handle-free `probe` (prev_state == base_state).
                # Multi-command episodes ALWAYS use step-by-step `advance` (releasing superseded
                # parent handles immediately) so NO transient mid-episode breach can be missed.
                batch_sz = max(1, eff_workers)
                for b_start in range(0, len(ep_scripts), batch_sz):
                    batch = ep_scripts[b_start : b_start + batch_sz]
                    batch_candidates: list[tuple[AntiCheeseInvariant, int, list[str], dict[str, Any]]] = []
                    if eff_workers <= 1:
                        for ep_i, ep_cmds in batch:
                            episodes_run += 1
                            if len(ep_cmds) == 1:
                                rep = client.request('probe', node=base_node, commands=ep_cmds)
                                st = read_state(rep['state'])
                                total_frames += max(0, st.frame - base_state.frame)
                                for inv in inv_list:
                                    hit = evaluate_invariant_breach(inv, st, prev_state=base_state)
                                    if hit is not None:
                                        batch_candidates.append((inv, ep_i, list(ep_cmds), hit))
                                        break
                                episodes_completed += 1
                            else:
                                cur_n = base_node
                                prev_st = base_state
                                run_cmds: list[str] = []
                                hit_found = False
                                for cmd in ep_cmds:
                                    run_cmds.append(cmd)
                                    rep = client.request('advance', node=cur_n, commands=[cmd])
                                    if cur_n != base_node:
                                        client.request('release', node=cur_n)
                                    child_n = int(rep['node'])
                                    st = read_state(rep['state'])
                                    total_frames += max(0, st.frame - prev_st.frame)
                                    cur_n = child_n
                                    for inv in inv_list:
                                        hit = evaluate_invariant_breach(inv, st, prev_state=prev_st)
                                        if hit is not None:
                                            batch_candidates.append((inv, ep_i, list(run_cmds), hit))
                                            hit_found = True
                                            break
                                    prev_st = st
                                    if hit_found or st.deaths > 0:
                                        break
                                if cur_n != base_node:
                                    client.request('release', node=cur_n)
                                episodes_completed += 1
                            for inv, c_ep, c_cmds, c_hit in batch_candidates:
                                _confirm_candidate(inv, c_ep, c_cmds, c_hit)
                            batch_candidates.clear()
                            if confirmed_breaches and stop_on_first_breach:
                                break
                    else:
                        # Lockstep concurrent execution across pool workers: single-command
                        # episodes submit `probe` (no handle capture/release), while multi-command
                        # episodes advance step-by-step so EVERY intermediate command is checked.
                        active: list[dict[str, Any]] = [
                            {
                                'ep_idx': ep_i,
                                'node': base_node,
                                'prev_state': base_state,
                                'cmds': ep_cmds,
                                'idx': 0,
                                'ran': [],
                            }
                            for ep_i, ep_cmds in batch
                        ]
                        episodes_run += len(active)
                        while active:
                            rpc_items: list[dict[str, Any]] = []
                            item_owners: list[tuple[dict[str, Any], bool]] = []
                            for ep in active:
                                cmd = ep['cmds'][ep['idx']]
                                is_terminal_step = ep['idx'] + 1 == len(ep['cmds'])
                                action = 'probe' if is_terminal_step else 'advance'
                                rpc_items.append(
                                    {'action': action, 'node': ep['node'], 'commands': [cmd]}
                                )
                                item_owners.append((ep, is_terminal_step))
                            job_entries = client.request('submit_batch', items=rpc_items)['jobs']
                            job_map = {
                                entry['job']: (order_i, ep, is_term)
                                for order_i, (entry, (ep, is_term)) in enumerate(
                                    zip(job_entries, item_owners)
                                )
                            }
                            pending = list(job_map.keys())
                            round_done: list[tuple[int, dict[str, Any], bool, dict[str, Any]]] = []
                            while pending:
                                done = client.request('wait_any', jobs=pending)['results']
                                done_ids = {r['job'] for r in done}
                                pending = [j for j in pending if j not in done_ids]
                                for r in done:
                                    order_i, ep, is_term = job_map[r['job']]
                                    round_done.append((order_i, ep, is_term, r))
                            round_done.sort(key=lambda row: row[0])

                            to_release: list[int] = []
                            next_active: list[dict[str, Any]] = []
                            for _order_i, ep, is_term, r in round_done:
                                old_node = ep['node']
                                if old_node != base_node:
                                    to_release.append(old_node)
                                if not r.get('ok'):
                                    worker_errors.append(
                                        f'episode {ep["ep_idx"]} cmd {ep["idx"]}: {r.get("error", r)}'
                                    )
                                    continue
                                st = read_state(r['state'])
                                prev_st = ep['prev_state']
                                cmd_used = ep['cmds'][ep['idx']]
                                ep['ran'].append(cmd_used)
                                ep['prev_state'] = st
                                ep['idx'] += 1
                                total_frames += max(0, st.frame - prev_st.frame)
                                hit_found = False
                                for inv in inv_list:
                                    hit = evaluate_invariant_breach(inv, st, prev_state=prev_st)
                                    if hit is not None:
                                        batch_candidates.append(
                                            (inv, ep['ep_idx'], list(ep['ran']), hit)
                                        )
                                        hit_found = True
                                        break
                                if is_term:
                                    episodes_completed += 1
                                else:
                                    child_n = int(r['node'])
                                    ep['node'] = child_n
                                    if not hit_found and st.deaths == 0 and ep['idx'] < len(ep['cmds']):
                                        next_active.append(ep)
                                    else:
                                        episodes_completed += 1
                                        to_release.append(child_n)
                            if to_release:
                                client.request('release_batch', nodes=list(dict.fromkeys(to_release)))
                            if batch_candidates:
                                for inv, c_ep, c_cmds, c_hit in batch_candidates:
                                    if _confirm_candidate(inv, c_ep, c_cmds, c_hit) and stop_on_first_breach:
                                        break
                                batch_candidates.clear()
                            if confirmed_breaches and stop_on_first_breach:
                                rem_nodes = [
                                    ep['node'] for ep in next_active if ep['node'] != base_node
                                ]
                                if rem_nodes:
                                    client.request('release_batch', nodes=list(dict.fromkeys(rem_nodes)))
                                break
                            active = next_active
                    if confirmed_breaches and stop_on_first_breach:
                        break

                for n_id in extra_nodes:
                    client.request('release', node=n_id)
                client.request('release', node=root_node)
            peak_rss = client.peak_rss
        else:
            # Fallback for non-checkpoint `nmo` binaries using POSIX `fork`.
            sim = Sim.start(
                nmo,
                run_input.game,
                level_nmo,
                Path(td),
                sector=run_input.sector,
                ball=run_input.ball,
                backend='fork',
                runtime_files=run_input.runtime_files,
            )
            try:
                for cmd in setup_list:
                    sim.run(cmd)
                assert sim.state is not None
                base_state = sim.state
                for ep_i in range(episodes_budget):
                    ep_cmds = _generate_adversarial_episode(
                        rng,
                        base_state,
                        inv_list,
                        episode_idx=ep_i,
                        steps_per_episode=steps_per_episode,
                        step_frames=step_frames,
                    )
                    episodes_run += 1
                    child = sim.fork()
                    ep_candidates: list[tuple[AntiCheeseInvariant, int, list[str], dict[str, Any]]] = []
                    try:
                        run_cmds = []
                        prev_st = base_state
                        for cmd in ep_cmds:
                            run_cmds.append(cmd)
                            st = child.run(cmd)
                            total_frames += max(0, st.frame - prev_st.frame)
                            hit_found = False
                            for inv in inv_list:
                                hit = evaluate_invariant_breach(inv, st, prev_state=prev_st)
                                if hit is not None:
                                    ep_candidates.append((inv, ep_i, list(run_cmds), hit))
                                    hit_found = True
                                    break
                            prev_st = st
                            if hit_found or st.deaths > 0:
                                break
                        episodes_completed += 1
                    finally:
                        child.close()
                    for inv, c_ep, c_cmds, c_hit in ep_candidates:
                        if _confirm_candidate(inv, c_ep, c_cmds, c_hit) and stop_on_first_breach:
                            break
                    if confirmed_breaches and stop_on_first_breach:
                        break
            finally:
                sim.close()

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
        'replay_mismatches': replay_mismatches,
        'invariants': [inv.to_dict() for inv in inv_list],
        'breaches': confirmed_breaches,
        'note': note,
    }
