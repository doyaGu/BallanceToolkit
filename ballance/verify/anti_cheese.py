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
import json
import math
from pathlib import Path
import random
import tempfile
import time
from typing import Any, Sequence

from ..autoplay.sim import (
    DOWN,
    LEFT,
    RIGHT,
    UP,
    Sim,
    State,
    launch_control,
    read_state,
)
from ..core import project
from ..core.nmo import Nmo
from .play import steer_from
from .semantic_solver import (
    ACTION_KEYS,
    open_level_pool,
    supports_checkpoint_pool,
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
    kind: str  # 'forbidden_zone' | 'blocked_push' | 'early_finish'
    description: str = ''
    # For `forbidden_zone`: axis-aligned 3D box (x0, x1, y0, y1, z0, z1).
    box: tuple[float, float, float, float, float, float] | None = None
    # For `blocked_push`: movable body name + forbidden destination center + radius.
    body_name: str | None = None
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
    grounded_only: bool = False,
) -> dict[str, Any] | None:
    """Return breach metadata if `state` violates `invariant` while alive, else None."""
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

    if invariant.kind == 'blocked_push' and invariant.body_name and invariant.target is not None:
        if not state.bodies:
            return None
        for _bid, (name, bpos) in state.bodies.items():
            if name == invariant.body_name or name.startswith(invariant.body_name):
                dx = bpos[0] - invariant.target[0]
                dz = bpos[2] - invariant.target[2]
                dy = abs(bpos[1] - invariant.target[1])
                if math.hypot(dx, dz) <= invariant.radius and dy <= 3.0:
                    return {
                        'invariant_id': invariant.invariant_id,
                        'kind': invariant.kind,
                        'frame': state.frame,
                        'body': name,
                        'position': [round(bpos[0], 4), round(bpos[1], 4), round(bpos[2], 4)],
                        'ball': state.ball,
                    }
        return None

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
            to_tile = str(rule.get('to_tile') or '')
            if to_tile not in tile_centers:
                continue
            target = tile_centers[to_tile]
            for b in boxes:
                bname = str(b.get('native_name') or b.get('native_object') or b.get('entity_id') or '')
                if not bname:
                    continue
                invariants.append(
                    AntiCheeseInvariant(
                        invariant_id=f'{rid}/blocked_push/{idx}/{bname}',
                        kind='blocked_push',
                        description=f'Box {bname} must not bypass stopper into tile {to_tile}',
                        body_name=bname,
                        target=target,
                        radius=2.5,
                        attract_point=tile_centers.get(str(rule.get('from_tile') or ''), target),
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

    # 3. Decoy forbidden sections from `routes_witness.json` (if present).
    wit = witness or {}
    for probe in wit.get('probes', ()):
        role = str(probe.get('role') or '')
        if not role.startswith('decoy_'):
            continue
        pid = str(probe.get('id') or role)
        for f_idx, sec in enumerate(probe.get('forbidden_sections', ()), start=1):
            center = sec.get('center')
            if not center or len(center) < 3:
                continue
            half_w = float(sec.get('half_width', 3.0))
            half_h = float(sec.get('half_height', 2.5))
            cx, cy, cz = float(center[0]), float(center[1]), float(center[2])
            box = (cx - half_w, cx + half_w, cy - half_h, cy + half_h, cz - half_w, cz + half_w)
            invariants.append(
                AntiCheeseInvariant(
                    invariant_id=f'witness/{pid}/forbidden_{f_idx}',
                    kind='forbidden_zone',
                    description=f'Decoy {pid} ({role}) must not breach forbidden section #{f_idx}',
                    box=box,
                    attract_point=(cx, cy, cz),
                )
            )

    return invariants


def _world_dir_to_key(dx: float, dz: float, camera: tuple[float, float, float, float] | None) -> int:
    """Convert desired world `(dx, dz)` vector into Ballance key bitmask given camera axes."""
    if camera is not None and len(camera) == 4:
        fx, fz, rx, rz = camera
    else:
        # Retail default InGameCam at (+22, +35, 0) looks along (-1, 0, 0) with right=(0, 0, +1).
        fx, fz, rx, rz = -1.0, 0.0, 0.0, 1.0
    fwd = dx * fx + dz * fz
    rgt = dx * rx + dz * rz
    mask = 0
    if fwd > 0.25:
        mask |= UP
    elif fwd < -0.25:
        mask |= DOWN
    if rgt > 0.25:
        mask |= RIGHT
    elif rgt < -0.25:
        mask |= LEFT
    return mask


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
) -> dict[str, Any] | None:
    """Replay `commands` from frame 0 in a brand-new `nmo` process to confirm `invariant` breach."""
    with tempfile.TemporaryDirectory(prefix='anticheese-replay-') as td:
        with launch_control(
            nmo,
            game,
            level_nmo,
            Path(td),
            sector,
            ball=ball,
            region=False,
            pool=0,
        ) as proc:
            assert proc.stdin is not None and proc.stdout is not None

            def _send(cmd: str) -> State:
                proc.stdin.write(cmd + '\n')
                proc.stdin.flush()
                line = proc.stdout.readline()
                if not line:
                    raise RuntimeError(f'anti-cheese fresh replay exited early on {cmd!r}')
                return read_state(line)

            breach_hit: dict[str, Any] | None = None
            try:
                first_line = proc.stdout.readline()
                if not first_line:
                    return None
                state = read_state(first_line)
                target_f = steer_from(sector)
                while state.frame < target_f:
                    state = _send(f'step {target_f - state.frame} 0')
                state = _send('bodies 2')

                for cmd in commands:
                    state = _send(cmd)
                    hit = evaluate_invariant_breach(invariant, state)
                    if hit is not None:
                        breach_hit = hit
                        break
                    if state.deaths > 0:
                        break
                proc.communicate(timeout=10)
            finally:
                if proc.poll() is None:
                    proc.kill()
                    proc.wait()
            return breach_hit


def fuzz_anti_cheese(
    source: Path,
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
    sector: int = 1,
    ball: str = 'Wood',
    stop_on_first_breach: bool = True,
) -> dict[str, Any]:
    """Run deterministic fixed-seed adversarial fuzzing against anti-cheese invariants.

    Every candidate breach found in the checkpoint pool is confirmed by independent
    fresh-world replay (`--physics ivp`) before reporting `BREACHED`.
    """
    source = Path(source).resolve()
    game = Path(game).resolve()
    semantics: dict[str, Any] | None = None
    witness: dict[str, Any] | None = None

    if source.is_dir():
        sem_p = source / 'gameplay_semantics.json'
        if sem_p.is_file():
            semantics = json.loads(sem_p.read_text(encoding='utf-8'))
        wit_p = source / 'routes_witness.json'
        if wit_p.is_file():
            witness = json.loads(wit_p.read_text(encoding='utf-8'))
        level_nmo = project.pack(source, nmo)
    else:
        level_nmo = source
        if (source.parent / 'gameplay_semantics.json').is_file():
            semantics = json.loads((source.parent / 'gameplay_semantics.json').read_text(encoding='utf-8'))
        if (source.parent / 'routes_witness.json').is_file():
            witness = json.loads((source.parent / 'routes_witness.json').read_text(encoding='utf-8'))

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
            'seed': seed,
            'episodes_run': 0,
            'breaches': [],
            'note': 'No anti-cheese invariants derived or supplied.',
        }

    rng = random.Random(int(seed))
    t0 = time.perf_counter()
    use_pool = supports_checkpoint_pool(nmo)
    eff_workers = max(1, int(workers)) if use_pool else 1

    candidate_breaches: list[tuple[AntiCheeseInvariant, list[str], dict[str, Any]]] = []
    episodes_run = 0
    total_frames = 0
    peak_rss: int | None = None

    with tempfile.TemporaryDirectory(prefix='anticheese-fuzz-') as td:
        if use_pool:
            with open_level_pool(
                nmo, game, level_nmo, Path(td), sector=sector, ball=ball, workers=eff_workers
            ) as (client, root_node, root_state, _opening):
                base_node = root_node
                base_state = root_state
                extra_nodes: list[int] = []
                if setup_commands:
                    rep = client.request('advance', node=root_node, commands=list(setup_commands))
                    base_node = int(rep['node'])
                    extra_nodes.append(base_node)
                    base_state = read_state(rep['state'])

                # Pre-generate all deterministic episode scripts from `seed`.
                ep_scripts = [
                    _generate_adversarial_episode(
                        rng,
                        base_state,
                        inv_list,
                        episode_idx=ep_i,
                        steps_per_episode=steps_per_episode,
                        step_frames=step_frames,
                    )
                    for ep_i in range(max(1, episodes))
                ]

                # Execute in batches of `eff_workers` using speculative `probe` (instant rollback!).
                batch_sz = max(1, eff_workers)
                for b_start in range(0, len(ep_scripts), batch_sz):
                    batch = ep_scripts[b_start : b_start + batch_sz]
                    if eff_workers <= 1:
                        for ep_cmds in batch:
                            episodes_run += 1
                            cur_n = base_node
                            run_cmds: list[str] = []
                            ep_alloc: list[int] = []
                            hit_found = False
                            for cmd in ep_cmds:
                                run_cmds.append(cmd)
                                rep = client.request('advance', node=cur_n, commands=[cmd])
                                child_n = int(rep['node'])
                                ep_alloc.append(child_n)
                                st = read_state(rep['state'])
                                total_frames += max(0, st.frame - base_state.frame) if len(run_cmds) == 1 else step_frames
                                cur_n = child_n
                                for inv in inv_list:
                                    hit = evaluate_invariant_breach(inv, st)
                                    if hit is not None:
                                        candidate_breaches.append((inv, list(setup_commands) + run_cmds, hit))
                                        hit_found = True
                                        break
                                if hit_found or st.deaths > 0:
                                    break
                            for n_id in ep_alloc:
                                client.request('release', node=n_id)
                            if hit_found and stop_on_first_breach:
                                break
                    else:
                        # Lockstep concurrent step-by-step advance across pool workers so EVERY
                        # intermediate step is checked against invariants and dead branches stop early.
                        active: list[dict[str, Any]] = [
                            {'node': base_node, 'cmds': ep_cmds, 'idx': 0, 'ran': []}
                            for ep_cmds in batch
                        ]
                        batch_alloc: list[int] = []
                        episodes_run += len(active)
                        while active:
                            rpc_items: list[dict[str, Any]] = []
                            item_owners: list[dict[str, Any]] = []
                            for ep in active:
                                cmd = ep['cmds'][ep['idx']]
                                rpc_items.append(
                                    {'action': 'advance', 'node': ep['node'], 'commands': [cmd]}
                                )
                                item_owners.append(ep)
                            job_entries = client.request('submit_batch', items=rpc_items)['jobs']
                            job_map = {
                                entry['job']: ep for entry, ep in zip(job_entries, item_owners)
                            }
                            pending = list(job_map.keys())
                            next_active: list[dict[str, Any]] = []
                            while pending:
                                done = client.request('wait_any', jobs=pending)['results']
                                done_ids = {r['job'] for r in done}
                                pending = [j for j in pending if j not in done_ids]
                                for r in done:
                                    ep = job_map[r['job']]
                                    if not r.get('ok'):
                                        continue
                                    child_n = int(r['node'])
                                    batch_alloc.append(child_n)
                                    st = read_state(r['state'])
                                    cmd_used = ep['cmds'][ep['idx']]
                                    ep['ran'].append(cmd_used)
                                    ep['node'] = child_n
                                    ep['idx'] += 1
                                    total_frames += step_frames
                                    hit_found = False
                                    for inv in inv_list:
                                        hit = evaluate_invariant_breach(inv, st)
                                        if hit is not None:
                                            candidate_breaches.append(
                                                (inv, list(setup_commands) + list(ep['ran']), hit)
                                            )
                                            hit_found = True
                                            break
                                    if not hit_found and st.deaths == 0 and ep['idx'] < len(ep['cmds']):
                                        next_active.append(ep)
                            if candidate_breaches and stop_on_first_breach:
                                break
                            active = next_active
                        if batch_alloc:
                            client.request('release_batch', nodes=batch_alloc)
                    if candidate_breaches and stop_on_first_breach:
                        break

                for n_id in extra_nodes:
                    client.request('release', node=n_id)
                client.request('release', node=root_node)
            peak_rss = client.peak_rss
        else:
            # Fallback for non-checkpoint `nmo` binaries using POSIX `fork`.
            sim = Sim.start(nmo, game, level_nmo, Path(td), sector=sector, ball=ball, backend='fork')
            try:
                for cmd in setup_commands:
                    sim.run(cmd)
                assert sim.state is not None
                base_state = sim.state
                for ep_i in range(max(1, episodes)):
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
                    try:
                        run_cmds = []
                        for cmd in ep_cmds:
                            run_cmds.append(cmd)
                            st = child.run(cmd)
                            total_frames += step_frames
                            hit_found = False
                            for inv in inv_list:
                                hit = evaluate_invariant_breach(inv, st)
                                if hit is not None:
                                    candidate_breaches.append((inv, list(setup_commands) + run_cmds, hit))
                                    hit_found = True
                                    break
                            if hit_found or st.deaths > 0:
                                break
                    finally:
                        child.close()
                    if candidate_breaches and stop_on_first_breach:
                        break
            finally:
                sim.close()

    # Mandatory independent fresh-world replay confirmation for every candidate breach!
    confirmed_breaches: list[dict[str, Any]] = []
    for inv, full_cmds, pool_hit in candidate_breaches:
        replay_hit = _confirm_breach_fresh_world(
            nmo, game, level_nmo, full_cmds, inv, sector=sector, ball=ball
        )
        if replay_hit is not None:
            confirmed_breaches.append(
                {
                    **replay_hit,
                    'description': inv.description,
                    'commands': full_cmds,
                    'pool_frame': pool_hit['frame'],
                    'replay_verified': True,
                }
            )
            if stop_on_first_breach:
                break

    elapsed_s = round(time.perf_counter() - t0, 3)
    breached = bool(confirmed_breaches)
    return {
        'status': 'failed' if breached else 'passed',
        'verdict': 'BREACHED' if breached else 'CLEAN_UNDER_BUDGET',
        'level': str(level_nmo),
        'seed': int(seed),
        'workers': eff_workers,
        'episodes_budget': max(1, episodes),
        'episodes_run': episodes_run,
        'total_frames': total_frames,
        'elapsed_seconds': elapsed_s,
        'peak_rss_bytes': peak_rss,
        'invariants': [inv.to_dict() for inv in inv_list],
        'breaches': confirmed_breaches,
        'note': (
            f'Confirmed {len(confirmed_breaches)} breach(es) via independent fresh-world replay.'
            if breached
            else 'No breach found within fixed-seed fuzz budget (not a mathematical proof).'
        ),
    }
