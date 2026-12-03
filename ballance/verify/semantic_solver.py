"""Hierarchical semantic solver, throughput benchmark, and fresh-world replay verifier.

Consumes `gameplay_semantics.json` (plus optional `route_points.json` / `Layout`) to
decompose a level into ordered subgoals (room tile navigation, box pushes, checkpoints,
finish balloon), solves each subgoal over `libnmo`'s native checkpoint pool
(`--control --pool N --physics ivp-region`), and strictly verifies every winning
command sequence by replaying from frame 0 in a brand-new independent `nmo` process.

Honest budget contract:
  - Exhausting `node_budget` or `max_frames` ALWAYS returns
    `status='inconclusive'` / `verdict='INCONCLUSIVE (budget exhausted)'`.
  - A route is marked `PASS` ONLY after fresh-world independent replay confirms
    zero deaths and exact completion of all subgoals / finish conditions.
"""

from __future__ import annotations

from collections import deque
from contextlib import contextmanager
from dataclasses import asdict, dataclass
import heapq
import json
import math
from pathlib import Path
import subprocess
import tempfile
import time
from typing import Any, Iterator, Sequence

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
from ..route.room_slice import solve_room_semantics
from .checkpoint_pool import Client
from .play import steer_from

__all__ = [
    'ACTION_KEYS',
    'SemanticSubgoal',
    'benchmark_room_solver_throughput',
    'derive_semantic_subgoals',
    'open_level_pool',
    'replay_commands_fresh_world',
    'solve_level_hierarchical',
    'supports_checkpoint_pool',
]


_POOL_SUPPORT_CACHE: dict[str, bool] = {}


def supports_checkpoint_pool(nmo: Nmo) -> bool:
    """Return True if the configured `nmo` binary was built with native IVP checkpoint pool support."""
    exe = str(nmo.executable)
    if exe in _POOL_SUPPORT_CACHE:
        return _POOL_SUPPORT_CACHE[exe]
    try:
        proc = subprocess.run(
            [
                exe,
                'behavior',
                'run',
                '--control',
                '--pool',
                '1',
                '--physics',
                'ivp-region',
                '--observe',
                'Ball_Wood',
                '__ballance_pool_probe_nonexistent__.nmo',
            ],
            capture_output=True,
            text=True,
            encoding='utf-8',
            errors='replace',
            timeout=5,
        )
    except (OSError, subprocess.SubprocessError):
        _POOL_SUPPORT_CACHE[exe] = False
        return False
    combined = proc.stdout + proc.stderr
    ok = ('requires native IVP checkpoints' not in combined) and ('Cannot load' in combined)
    _POOL_SUPPORT_CACHE[exe] = ok
    return ok

# 9 discrete player key masks: coast, 4 cardinals, 4 diagonals.
ACTION_KEYS: tuple[int, ...] = (
    0,
    UP,
    DOWN,
    LEFT,
    RIGHT,
    UP | LEFT,
    UP | RIGHT,
    DOWN | LEFT,
    DOWN | RIGHT,
)


@dataclass(frozen=True, slots=True)
class SemanticSubgoal:
    """One ordered subgoal derived from `gameplay_semantics.json` / route metadata."""

    subgoal_id: str
    kind: str  # 'reach' | 'push_box' | 'checkpoint' | 'finish'
    target: tuple[float, float, float]
    radius: float = 2.6
    box_name: str | None = None
    stand_target: tuple[float, float, float] | None = None
    required_ball: str | None = None
    sector: int = 1
    label: str = ''

    def to_dict(self) -> dict[str, Any]:
        d = asdict(self)
        d['target'] = [round(v, 3) for v in self.target]
        if self.stand_target is not None:
            d['stand_target'] = [round(v, 3) for v in self.stand_target]
        return d


def _dist3(a: Sequence[float], b: Sequence[float]) -> float:
    return math.sqrt(
        (float(a[0]) - float(b[0])) ** 2
        + (float(a[1]) - float(b[1])) ** 2
        + (float(a[2]) - float(b[2])) ** 2
    )


def _dist_xz(a: Sequence[float], b: Sequence[float]) -> float:
    return math.hypot(float(a[0]) - float(b[0]), float(a[2]) - float(b[2]))


def _find_body_pos(state: State, body_name: str) -> tuple[float, float, float] | None:
    if not state.bodies:
        return None
    for _bid, (name, pos) in state.bodies.items():
        if name == body_name or name.startswith(body_name):
            return pos
    return None


def _subgoal_satisfied(subgoal: SemanticSubgoal, state: State, base_checkpoints: int) -> bool:
    if state.deaths > 0:
        return False
    if subgoal.required_ball and state.ball and state.ball != subgoal.required_ball:
        return False
    if subgoal.kind == 'finish':
        return bool(state.finished)
    if subgoal.kind == 'checkpoint':
        return state.checkpoints >= base_checkpoints + 1 or _dist3(state.at, subgoal.target) <= subgoal.radius
    if subgoal.kind == 'push_box' and subgoal.box_name:
        bpos = _find_body_pos(state, subgoal.box_name)
        if bpos is None:
            return False
        return _dist_xz(bpos, subgoal.target) <= subgoal.radius and abs(bpos[1] - subgoal.target[1]) <= 3.0
    return _dist_xz(state.at, subgoal.target) <= subgoal.radius and abs(state.at[1] - subgoal.target[1]) <= 3.5


def _subgoal_heuristic(subgoal: SemanticSubgoal, state: State) -> float:
    if subgoal.kind == 'push_box' and subgoal.box_name:
        bpos = _find_body_pos(state, subgoal.box_name)
        if bpos is None:
            return 1e6
        box_dist = _dist3(bpos, subgoal.target)
        ref = subgoal.stand_target if subgoal.stand_target is not None else bpos
        ball_dist = _dist3(state.at, ref)
        return box_dist * 3.0 + ball_dist * 0.5
    return _dist3(state.at, subgoal.target)


def _bfs_room_tiles(room: dict[str, Any], start_tile: str, goal_tile: str) -> list[str]:
    if start_tile == goal_tile:
        return [start_tile]
    adj: dict[str, list[str]] = {}
    for edge in room.get('player_edges', ()):
        adj.setdefault(str(edge['from_tile']), []).append(str(edge['to_tile']))
    q: deque[tuple[str, list[str]]] = deque([(start_tile, [start_tile])])
    seen = {start_tile}
    while q:
        cur, path = q.popleft()
        for nxt in adj.get(cur, ()):
            if nxt == goal_tile:
                return path + [nxt]
            if nxt not in seen:
                seen.add(nxt)
                q.append((nxt, path + [nxt]))
    return [start_tile, goal_tile]


def derive_semantic_subgoals(
    semantics: dict[str, Any] | None,
    *,
    route_points: Sequence[Sequence[Any]] | None = None,
    room_goals: Sequence[dict[str, str]] | None = None,
    include_finish: bool = True,
) -> list[SemanticSubgoal]:
    """Build ordered world-space subgoals from `gameplay_semantics.json` and route metadata."""
    subgoals: list[SemanticSubgoal] = []
    sem = semantics or {}
    goal_by_room: dict[str, dict[str, str]] = {
        str(g['room_id']): dict(g) for g in (room_goals or ()) if 'room_id' in g
    }

    # 1. Room-level symbolic plans (never reverse-engineered from triangles).
    for room in sem.get('rooms', ()):
        rid = str(room['entity_id'])
        tile_centers: dict[str, tuple[float, float, float]] = {
            str(t.get('local_id') or t['id']): (
                float(t['center'][0]),
                float(t['center'][1]),
                float(t['center'][2]),
            )
            for t in room.get('tiles', ())
            if ('local_id' in t or 'id' in t) and 'center' in t
        }
        box_native: dict[str, str] = {
            str(b['entity_id']): str(b.get('native_name') or b.get('native_object') or b['entity_id'])
            for b in room.get('boxes', ())
        }
        r_sector = int(room.get('sector', 1))
        if rid in goal_by_room:
            rg = goal_by_room[rid]
            plan = solve_room_semantics(
                sem,
                room_id=rid,
                goal_box_id=rg['goal_box_id'],
                goal_tile=rg['goal_tile'],
                start_tile=rg.get('start_tile'),
            )
            if not plan['solvable']:
                raise ValueError(
                    f'room {rid!r}: symbolic goal {rg["goal_box_id"]} -> {rg["goal_tile"]} is unsolvable'
                )
            for idx, step in enumerate(plan['path'], start=1):
                if step['action'] == 'move':
                    to_t = str(step['to'])
                    if to_t in tile_centers:
                        subgoals.append(
                            SemanticSubgoal(
                                subgoal_id=f'{rid}/move/{idx}',
                                kind='reach',
                                target=tile_centers[to_t],
                                radius=2.5,
                                sector=r_sector,
                                label=f'{rid}:{to_t}',
                            )
                        )
                elif step['action'] == 'push':
                    stand_t = str(step['stand'])
                    to_t = str(step['to'])
                    bid = str(step['box_id'])
                    if stand_t in tile_centers:
                        subgoals.append(
                            SemanticSubgoal(
                                subgoal_id=f'{rid}/align/{idx}',
                                kind='reach',
                                target=tile_centers[stand_t],
                                radius=2.2,
                                sector=r_sector,
                                label=f'{rid}:stand:{stand_t}',
                            )
                        )
                    if to_t in tile_centers:
                        subgoals.append(
                            SemanticSubgoal(
                                subgoal_id=f'{rid}/push/{idx}',
                                kind='push_box',
                                target=tile_centers[to_t],
                                radius=2.4,
                                box_name=box_native.get(bid, bid),
                                stand_target=tile_centers.get(stand_t),
                                sector=r_sector,
                                label=f'{rid}:push:{bid}->{to_t}',
                            )
                        )
        else:
            entry_t = str(room.get('entry_tile') or '')
            exit_t = str(room.get('exit_tile') or '')
            if entry_t and exit_t and entry_t in tile_centers and exit_t in tile_centers:
                for idx, tid in enumerate(_bfs_room_tiles(room, entry_t, exit_t), start=1):
                    if tid in tile_centers:
                        subgoals.append(
                            SemanticSubgoal(
                                subgoal_id=f'{rid}/tile/{idx}',
                                kind='reach',
                                target=tile_centers[tid],
                                radius=2.6,
                                sector=r_sector,
                                label=f'{rid}:{tid}',
                            )
                        )

    # 2. Checkpoints from gameplay_semantics.json
    for cp in sem.get('checkpoints', ()):
        pos = cp.get('position')
        if pos and len(pos) >= 3:
            subgoals.append(
                SemanticSubgoal(
                    subgoal_id=str(cp.get('entity_id') or cp.get('native_name') or 'checkpoint'),
                    kind='checkpoint',
                    target=(float(pos[0]), float(pos[1]), float(pos[2])),
                    radius=5.0,
                    sector=int(cp.get('sector_before', 1)),
                    label=str(cp.get('native_name') or 'checkpoint'),
                )
            )

    # 3. Route waypoints / final finish balloon from `route_points.json`
    pts = list(route_points or ())
    if pts:
        # Insert sparse route guide milestones if no rooms/checkpoints covered the run.
        if not subgoals and len(pts) > 2:
            stride = max(1, len(pts) // 4)
            for idx in range(stride, len(pts) - 1, stride):
                p = pts[idx]
                if len(p) >= 3:
                    subgoals.append(
                        SemanticSubgoal(
                            subgoal_id=f'route/wp/{idx}',
                            kind='reach',
                            target=(float(p[0]), float(p[2]), float(p[1])),
                            radius=3.2,
                            label=f'wp_{idx}',
                        )
                    )
        if include_finish:
            last = pts[-1]
            # route_points entries are [x, z, y, ...] (2D XZ + Y in slot 2).
            if len(last) >= 3:
                end_pos = (float(last[0]), float(last[2]), float(last[1]))
            else:
                end_pos = (float(last[0]), 0.0, float(last[1]))
            subgoals.append(
                SemanticSubgoal(
                    subgoal_id='level/finish',
                    kind='finish',
                    target=end_pos,
                    radius=4.0,
                    label='PE_Balloon',
                )
            )

    return subgoals


@contextmanager
def open_level_pool(
    nmo: Nmo,
    game: Path,
    level_nmo: Path,
    work_dir: Path,
    *,
    sector: int = 1,
    ball: str = 'Wood',
    workers: int = 1,
    cache: int | None = None,
) -> Iterator[tuple[Client, int, State, list[str]]]:
    """Launch `nmo behavior run --control --pool <workers> --physics ivp-region` for `level_nmo`."""
    level_nmo = Path(level_nmo).resolve()
    game = Path(game).resolve()
    with launch_control(
        nmo,
        game,
        level_nmo,
        work_dir,
        sector,
        ball=ball,
        region=True,
        pool=max(1, int(workers)),
        pool_cache=cache,
    ) as process:
        client = Client(process)
        try:
            target = steer_from(sector)
            opening: list[str] = []
            frame = client.request('setup')['state']['frame']
            while frame < target:
                cmd = f'step {target - frame} 0'
                opening.append(cmd)
                state_doc = client.request('setup', command=cmd)['state']
                if state_doc['frame'] <= frame:
                    raise ValueError('level pool opening made no progress')
                frame = state_doc['frame']
            client.request('setup', command='bodies 2', observe=False)
            opening.append('bodies 2')
            root_reply = client.request('root')
            root_node = int(root_reply['node'])
            root_state = read_state(root_reply['state'])
            yield client, root_node, root_state, opening
            client.close()
        finally:
            if process.poll() is None:
                process.kill()
                process.wait()


def _percentile(values: Sequence[float], pct: float) -> float:
    if not values:
        return 0.0
    ordered = sorted(values)
    idx = min(len(ordered) - 1, max(0, int(math.ceil((pct / 100.0) * len(ordered))) - 1))
    return float(ordered[idx])


def benchmark_room_solver_throughput(
    nmo: Nmo,
    game: Path,
    level_nmo: Path,
    *,
    workers_list: Sequence[int] = (1, 4),
    batches: int = 3,
    step_frames: int = 30,
    sector: int = 1,
    ball: str = 'Wood',
) -> dict[str, Any]:
    """Measure single-room/level solver throughput on `libnmo` checkpoint pool."""
    level_nmo = Path(level_nmo).resolve()
    runs: list[dict[str, Any]] = []
    base_fps: float | None = None

    for workers in workers_list:
        w_count = max(1, int(workers))
        restore_us: list[float] = []
        nodes_expanded = 0
        probes_run = 0
        total_frames = 0
        with tempfile.TemporaryDirectory(prefix=f'solver-bench-w{w_count}-') as td:
            t0 = time.perf_counter()
            with open_level_pool(
                nmo, game, level_nmo, Path(td), sector=sector, ball=ball, workers=w_count
            ) as (client, root_node, _root_state, _opening):
                frontier = [root_node]
                all_nodes = [root_node]
                for _b in range(max(1, batches)):
                    parent = frontier[-1]
                    # 1. Batch advance across 8 directional keys.
                    keys_batch = ACTION_KEYS[1:]
                    if w_count == 1:
                        children: list[int] = []
                        for k in keys_batch:
                            rep = client.request(
                                'advance', node=parent, commands=[f'step {step_frames} {k}']
                            )
                            restore_us.append(float(rep.get('restore_ns', 0)) / 1000.0)
                            children.append(int(rep['node']))
                            nodes_expanded += 1
                            total_frames += step_frames
                    else:
                        items = [
                            {
                                'action': 'advance',
                                'node': parent,
                                'commands': [f'step {step_frames} {k}'],
                            }
                            for k in keys_batch
                        ]
                        jobs = [j['job'] for j in client.request('submit_batch', items=items)['jobs']]
                        children = []
                        pending = list(jobs)
                        while pending:
                            res_list = client.request('wait_any', jobs=pending)['results']
                            done_ids = {r['job'] for r in res_list}
                            pending = [j for j in pending if j not in done_ids]
                            for r in res_list:
                                if not r.get('ok'):
                                    raise RuntimeError(f'benchmark batch job failed: {r}')
                                restore_us.append(float(r.get('restore_ns', 0)) / 1000.0)
                                children.append(int(r['node']))
                                nodes_expanded += 1
                                total_frames += step_frames
                    all_nodes.extend(children)
                    frontier = children

                    # 2. Speculative rollback probes from the newest child.
                    probe_node = children[0]
                    for k in (UP, DOWN, LEFT, RIGHT):
                        prep = client.request(
                            'probe', node=probe_node, commands=[f'step {step_frames} {k}']
                        )
                        restore_us.append(float(prep.get('restore_ns', 0)) / 1000.0)
                        probes_run += 1
                        total_frames += step_frames

                stats_rep = client.exchange('stats')
                stats = stats_rep if stats_rep.get('ok') else None
                if len(all_nodes) > 1:
                    if w_count > 1:
                        client.request('release_batch', nodes=all_nodes[1:])
                    else:
                        for n_id in all_nodes[1:]:
                            client.request('release', node=n_id)
                client.request('release', node=root_node)
            wall_s = max(time.perf_counter() - t0, 1e-6)
            fps = total_frames / wall_s
            if base_fps is None:
                base_fps = fps
            runs.append(
                {
                    'workers': w_count,
                    'wall_s': round(wall_s, 4),
                    'total_frames': total_frames,
                    'frames_per_sec': round(fps, 1),
                    'nodes_expanded': nodes_expanded,
                    'nodes_per_sec': round(nodes_expanded / wall_s, 1),
                    'probes_run': probes_run,
                    'probes_per_sec': round(probes_run / wall_s, 1),
                    'median_restore_us': round(_percentile(restore_us, 50.0), 2),
                    'p95_restore_us': round(_percentile(restore_us, 95.0), 2),
                    'peak_rss_bytes': client.peak_rss,
                    'speedup_vs_first': round(fps / base_fps, 2) if base_fps else 1.0,
                    'pool_stats': stats,
                }
            )

    return {
        'level': str(level_nmo),
        'sector': sector,
        'ball': ball,
        'batches': batches,
        'step_frames': step_frames,
        'runs': runs,
    }


def replay_commands_fresh_world(
    nmo: Nmo,
    game: Path,
    level_nmo: Path,
    commands: Sequence[str],
    *,
    sector: int = 1,
    ball: str = 'Wood',
    subgoals: Sequence[SemanticSubgoal] = (),
    require_finish: bool = False,
    expected_final_position: Sequence[float] | None = None,
    position_tolerance: float = 0.25,
) -> dict[str, Any]:
    """Replay `commands` from frame 0 in a brand-new independent `nmo` process (`--physics ivp`)."""
    level_nmo = Path(level_nmo).resolve()
    game = Path(game).resolve()
    with tempfile.TemporaryDirectory(prefix='fresh-world-replay-') as td:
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
                    raise RuntimeError(f'fresh replay ended unexpectedly on {cmd!r}')
                return read_state(line)

            try:
                # Read initial greeting state on stdout.
                first_line = proc.stdout.readline()
                if not first_line:
                    raise RuntimeError('fresh replay exited before initial state')
                state = read_state(first_line)
                target = steer_from(sector)
                while state.frame < target:
                    state = _send(f'step {target - state.frame} 0')
                state = _send('bodies 2')

                sg_idx = 0
                sg_base_cp = state.checkpoints
                completed_ids: list[str] = []
                for cmd in commands:
                    state = _send(cmd)
                    if state.deaths > 0:
                        break
                    while sg_idx < len(subgoals) and _subgoal_satisfied(
                        subgoals[sg_idx], state, sg_base_cp
                    ):
                        completed_ids.append(subgoals[sg_idx].subgoal_id)
                        sg_idx += 1
                        sg_base_cp = state.checkpoints

                proc.communicate(timeout=10)
            finally:
                if proc.poll() is None:
                    proc.kill()
                    proc.wait()

    reasons: list[str] = []
    if state.deaths > 0:
        reasons.append(f'replay died ({state.deaths} death(s) by frame {state.frame})')
    if sg_idx < len(subgoals):
        reasons.append(
            f'replay completed {sg_idx}/{len(subgoals)} subgoals '
            f'(missed {subgoals[sg_idx].subgoal_id!r})'
        )
    if require_finish and not state.finished:
        reasons.append(f'replay did not finish level by frame {state.frame}')
    if expected_final_position is not None:
        drift = _dist3(state.at, expected_final_position)
        if drift > position_tolerance:
            reasons.append(
                f'replay final position drifted by {drift:.3f}u > {position_tolerance:.3f}u'
            )

    return {
        'replay_verified': not reasons,
        'reasons': reasons,
        'final_frame': state.frame,
        'final_position': [round(v, 4) for v in state.at],
        'final_ball': state.ball,
        'checkpoints': state.checkpoints,
        'finished': bool(state.finished),
        'deaths': state.deaths,
        'completed_subgoals': completed_ids,
    }


def _solve_one_subgoal(
    client: Client,
    start_node: int,
    start_state: State,
    subgoal: SemanticSubgoal,
    *,
    workers: int,
    node_budget: int,
    max_frames: int,
    step_frames: int,
    beam_width: int = 8,
) -> tuple[int | None, State, list[str], int, float, list[int]]:
    """Solve one `SemanticSubgoal` from `start_node` within `node_budget` & `max_frames`.

    Returns `(win_node_or_None, best_state, win_commands, nodes_used, best_dist, allocated_nodes)`.
    """
    base_cp = start_state.checkpoints
    allocated: list[int] = []
    nodes_used = 0

    if _subgoal_satisfied(subgoal, start_state, base_cp):
        return start_node, start_state, [], 0, 0.0, allocated

    best_dist = _subgoal_heuristic(subgoal, start_state)
    best_state = start_state

    # 1. Fast macro-action: native C PD `steer` straight toward target when not a complex push.
    if subgoal.kind in ('reach', 'checkpoint', 'finish'):
        rem_frames = max(0, max_frames - start_state.frame)
        steer_frames = min(rem_frames, max(240, int(_dist3(start_state.at, subgoal.target) * 18)))
        if steer_frames >= 30 and nodes_used < node_budget:
            tx, _ty, tz = subgoal.target
            steer_cmd = f'steer {steer_frames} 0 {tx:.3f},{tz:.3f}'
            rep = client.request('advance', node=start_node, commands=[steer_cmd])
            n_id = int(rep['node'])
            allocated.append(n_id)
            nodes_used += 1
            st = read_state(rep['state'])
            d = _subgoal_heuristic(subgoal, st)
            if st.deaths == 0 and d < best_dist:
                best_dist = d
                best_state = st
            if _subgoal_satisfied(subgoal, st, base_cp):
                return n_id, st, [steer_cmd], nodes_used, 0.0, allocated
            # If steer made strong safe progress, seed search from BOTH start_node and steered node!
            seed_candidates: list[tuple[float, int, int, State, list[str]]] = [
                (_subgoal_heuristic(subgoal, start_state), 0, start_node, start_state, [])
            ]
            if st.deaths == 0 and d < _subgoal_heuristic(subgoal, start_state) - 1.0:
                seed_candidates.append((d, 1, n_id, st, [steer_cmd]))
        else:
            seed_candidates = [(_subgoal_heuristic(subgoal, start_state), 0, start_node, start_state, [])]
    else:
        seed_candidates = [(_subgoal_heuristic(subgoal, start_state), 0, start_node, start_state, [])]

    # 2. Bounded best-first / checkpoint-pool search over discrete steering actions.
    heap: list[tuple[float, int, int, State, list[str]]] = []
    seq = 2
    for score, sid, nid, st, cmds in seed_candidates:
        heapq.heappush(heap, (round(score, 4), sid, nid, st, cmds))
    visited: set[tuple[int, int, int, int, int]] = set()

    def _state_bucket(st: State) -> tuple[int, int, int, int, int]:
        bx, bz = 0, 0
        if subgoal.kind == 'push_box' and subgoal.box_name:
            bp = _find_body_pos(st, subgoal.box_name)
            if bp is not None:
                bx, bz = round(bp[0] / 1.5), round(bp[2] / 1.5)
        return (round(st.at[0] / 1.5), round(st.at[1] / 2.0), round(st.at[2] / 1.5), bx, bz)

    while heap and nodes_used < node_budget:
        # Pop up to `min(beam_width, workers)` promising nodes to expand in parallel.
        parents: list[tuple[int, State, list[str]]] = []
        while heap and len(parents) < max(1, min(beam_width, workers)):
            _sc, _sid, nid, st, cmds = heapq.heappop(heap)
            if st.frame + step_frames > max_frames:
                continue
            bkt = _state_bucket(st)
            if bkt in visited:
                continue
            visited.add(bkt)
            parents.append((nid, st, cmds))
        if not parents:
            break

        # Build action batch respecting remaining node_budget.
        work_items: list[tuple[int, str, list[str]]] = []
        for nid, _st, cmds in parents:
            for k in ACTION_KEYS:
                if nodes_used + len(work_items) >= node_budget:
                    break
                work_items.append((nid, f'step {step_frames} {k}', cmds))
        if not work_items:
            break

        # Execute batch on pool (sequential on pool=1, concurrent `submit_batch` on pool>1).
        results: list[tuple[int, State, list[str]]] = []
        if workers <= 1:
            for nid, cmd, parent_cmds in work_items:
                rep = client.request('advance', node=nid, commands=[cmd])
                child_id = int(rep['node'])
                allocated.append(child_id)
                nodes_used += 1
                results.append((child_id, read_state(rep['state']), parent_cmds + [cmd]))
        else:
            rpc_items = [{'action': 'advance', 'node': nid, 'commands': [cmd]} for nid, cmd, _ in work_items]
            job_entries = client.request('submit_batch', items=rpc_items)['jobs']
            job_meta = {
                entry['job']: (parent_cmds + [cmd])
                for entry, (_nid, cmd, parent_cmds) in zip(job_entries, work_items)
            }
            pending = list(job_meta.keys())
            while pending:
                done = client.request('wait_any', jobs=pending)['results']
                done_ids = {r['job'] for r in done}
                pending = [j for j in pending if j not in done_ids]
                for r in done:
                    if not r.get('ok'):
                        continue
                    child_id = int(r['node'])
                    allocated.append(child_id)
                    nodes_used += 1
                    results.append((child_id, read_state(r['state']), job_meta[r['job']]))

        for child_id, st, cmds in results:
            if st.deaths > 0:
                continue
            dist = _subgoal_heuristic(subgoal, st)
            if dist < best_dist:
                best_dist = dist
                best_state = st
            if _subgoal_satisfied(subgoal, st, base_cp):
                return child_id, st, cmds, nodes_used, 0.0, allocated
            score = dist + 0.002 * st.frame
            heapq.heappush(heap, (round(score, 4), seq, child_id, st, cmds))
            seq += 1

    return None, best_state, [], nodes_used, best_dist, allocated


def _solve_one_subgoal_fork(
    start_sim: Sim,
    subgoal: SemanticSubgoal,
    *,
    node_budget: int,
    max_frames: int,
    step_frames: int,
) -> tuple[Sim | None, State, list[str], int, float]:
    """POSIX `fork` fallback for non-checkpoint `nmo` binaries."""
    assert start_sim.state is not None
    start_state = start_sim.state
    base_cp = start_state.checkpoints
    if _subgoal_satisfied(subgoal, start_state, base_cp):
        return start_sim, start_state, [], 0, 0.0

    best_dist = _subgoal_heuristic(subgoal, start_state)
    best_state = start_state
    nodes_used = 0
    opened: list[Sim] = []

    def _cleanup(keep: Sim | None) -> None:
        for s in opened:
            if s is not keep:
                s.close()

    try:
        heap: list[tuple[float, int, Sim, State, list[str]]] = []
        seq = 1
        heapq.heappush(heap, (round(best_dist, 4), 0, start_sim, start_state, []))
        if subgoal.kind in ('reach', 'checkpoint', 'finish') and nodes_used < node_budget:
            rem_frames = max(0, max_frames - start_state.frame)
            steer_frames = min(rem_frames, max(240, int(_dist3(start_state.at, subgoal.target) * 18)))
            if steer_frames >= 30:
                tx, _ty, tz = subgoal.target
                cmd = f'steer {steer_frames} 0 {tx:.3f},{tz:.3f}'
                child = start_sim.fork()
                opened.append(child)
                st = child.run(cmd)
                nodes_used += 1
                d = _subgoal_heuristic(subgoal, st)
                if st.deaths == 0 and d < best_dist:
                    best_dist = d
                    best_state = st
                if _subgoal_satisfied(subgoal, st, base_cp):
                    _cleanup(child)
                    return child, st, [cmd], nodes_used, 0.0
                if st.deaths == 0:
                    heapq.heappush(heap, (round(d, 4), seq, child, st, [cmd]))
                    seq += 1

        visited: set[tuple[int, int, int]] = set()
        while heap and nodes_used < node_budget:
            _sc, _sid, cur_s, cur_st, cmds = heapq.heappop(heap)
            if cur_st.frame + step_frames > max_frames:
                continue
            bkt = (round(cur_st.at[0] / 1.5), round(cur_st.at[1] / 2.0), round(cur_st.at[2] / 1.5))
            if bkt in visited:
                continue
            visited.add(bkt)
            for k in ACTION_KEYS:
                if nodes_used >= node_budget:
                    break
                cmd = f'step {step_frames} {k}'
                child = cur_s.fork()
                opened.append(child)
                st = child.run(cmd)
                nodes_used += 1
                if st.deaths > 0:
                    continue
                d = _subgoal_heuristic(subgoal, st)
                if d < best_dist:
                    best_dist = d
                    best_state = st
                if _subgoal_satisfied(subgoal, st, base_cp):
                    _cleanup(child)
                    return child, st, cmds + [cmd], nodes_used, 0.0
                heapq.heappush(heap, (round(d + 0.002 * st.frame, 4), seq, child, st, cmds + [cmd]))
                seq += 1
        _cleanup(None)
        return None, best_state, [], nodes_used, best_dist
    except BaseException:
        _cleanup(None)
        raise


def solve_level_hierarchical(
    source: Path,
    nmo: Nmo,
    game: Path,
    *,
    workers: int = 1,
    node_budget: int = 240,
    max_frames: int = 3600,
    step_frames: int = 20,
    sector: int = 1,
    ball: str = 'Wood',
    room_goals: Sequence[dict[str, str]] | None = None,
    subgoals: Sequence[SemanticSubgoal] | None = None,
    require_finish: bool = True,
) -> dict[str, Any]:
    """Solve a project folder or `.nmo` hierarchically from `gameplay_semantics.json`
    and verify the winning trace via fresh-world independent replay.
    """
    source = Path(source).resolve()
    game = Path(game).resolve()
    semantics: dict[str, Any] | None = None
    route_points: list[list[Any]] | None = None

    if source.is_dir():
        sem_path = source / 'gameplay_semantics.json'
        if sem_path.is_file():
            semantics = json.loads(sem_path.read_text(encoding='utf-8'))
        rp_path = source / 'route_points.json'
        if rp_path.is_file():
            rp_data = json.loads(rp_path.read_text(encoding='utf-8'))
            if isinstance(rp_data, list):
                route_points = rp_data
        level_nmo = project.pack(source, nmo)
    else:
        level_nmo = source
        sibling_sem = source.parent / 'gameplay_semantics.json'
        if sibling_sem.is_file():
            semantics = json.loads(sibling_sem.read_text(encoding='utf-8'))

    goal_list = (
        list(subgoals)
        if subgoals is not None
        else derive_semantic_subgoals(
            semantics,
            route_points=route_points,
            room_goals=room_goals,
            include_finish=require_finish,
        )
    )
    if not goal_list:
        raise ValueError(
            'no semantic subgoals derived (provide a project dir with gameplay_semantics.json/'
            'route_points.json or explicit subgoals)'
        )

    t0 = time.perf_counter()
    total_nodes = 0
    solved_commands: list[str] = []
    subgoal_reports: list[dict[str, Any]] = []
    all_solved = True
    final_state: State | None = None
    peak_rss: int | None = None

    use_pool = supports_checkpoint_pool(nmo)
    eff_workers = max(1, int(workers)) if use_pool else 1

    with tempfile.TemporaryDirectory(prefix='semantic-solver-') as td:
        if use_pool:
            with open_level_pool(
                nmo, game, level_nmo, Path(td), sector=sector, ball=ball, workers=eff_workers
            ) as (client, root_node, root_state, _opening):
                cur_node = root_node
                cur_state = root_state
                all_allocated = [root_node]

                for sg in goal_list:
                    remaining_budget = max(0, node_budget - total_nodes)
                    win_node, best_st, sg_cmds, used, best_dist, alloc = _solve_one_subgoal(
                        client,
                        cur_node,
                        cur_state,
                        sg,
                        workers=eff_workers,
                        node_budget=remaining_budget,
                        max_frames=max_frames,
                        step_frames=step_frames,
                    )
                    all_allocated.extend(alloc)
                    total_nodes += used
                    if win_node is None:
                        all_solved = False
                        subgoal_reports.append(
                            {
                                'subgoal_id': sg.subgoal_id,
                                'kind': sg.kind,
                                'status': 'inconclusive',
                                'nodes_used': used,
                                'best_distance': round(best_dist, 3),
                                'reached_frame': best_st.frame,
                            }
                        )
                        final_state = best_st
                        break
                    solved_commands.extend(sg_cmds)
                    cur_node = win_node
                    cur_state = best_st
                    final_state = best_st
                    subgoal_reports.append(
                        {
                            'subgoal_id': sg.subgoal_id,
                            'kind': sg.kind,
                            'status': 'solved',
                            'nodes_used': used,
                            'commands': len(sg_cmds),
                            'reached_frame': cur_state.frame,
                        }
                    )

                unique_extra = list(dict.fromkeys(all_allocated[1:]))
                if unique_extra:
                    if eff_workers > 1:
                        client.request('release_batch', nodes=unique_extra)
                    else:
                        for n_id in unique_extra:
                            client.request('release', node=n_id)
                client.request('release', node=root_node)
            peak_rss = client.peak_rss
        else:
            # Fallback for non-checkpoint `nmo` binaries using POSIX `fork` control backend.
            sim = Sim.start(nmo, game, level_nmo, Path(td), sector=sector, ball=ball, backend='fork')
            try:
                cur_sim = sim
                for sg in goal_list:
                    remaining_budget = max(0, node_budget - total_nodes)
                    win_sim, best_st, sg_cmds, used, best_dist = _solve_one_subgoal_fork(
                        cur_sim,
                        sg,
                        node_budget=remaining_budget,
                        max_frames=max_frames,
                        step_frames=step_frames,
                    )
                    total_nodes += used
                    if win_sim is None:
                        all_solved = False
                        subgoal_reports.append(
                            {
                                'subgoal_id': sg.subgoal_id,
                                'kind': sg.kind,
                                'status': 'inconclusive',
                                'nodes_used': used,
                                'best_distance': round(best_dist, 3),
                                'reached_frame': best_st.frame,
                            }
                        )
                        final_state = best_st
                        break
                    if win_sim is not cur_sim:
                        cur_sim.close()
                    cur_sim = win_sim
                    solved_commands.extend(sg_cmds)
                    final_state = best_st
                    subgoal_reports.append(
                        {
                            'subgoal_id': sg.subgoal_id,
                            'kind': sg.kind,
                            'status': 'solved',
                            'nodes_used': used,
                            'commands': len(sg_cmds),
                            'reached_frame': best_st.frame,
                        }
                    )
                cur_sim.close()
            except BaseException:
                sim.close()
                raise

    solve_s = round(time.perf_counter() - t0, 3)

    if not all_solved:
        return {
            'status': 'inconclusive',
            'verdict': 'INCONCLUSIVE (budget exhausted)',
            'level': str(level_nmo),
            'workers': max(1, int(workers)),
            'node_budget': node_budget,
            'nodes_expanded': total_nodes,
            'max_frames': max_frames,
            'solve_seconds': solve_s,
            'peak_rss_bytes': peak_rss,
            'subgoals': [sg.to_dict() for sg in goal_list],
            'subgoal_results': subgoal_reports,
            'commands': solved_commands,
            'replay': None,
        }

    # Mandatory Independent Fresh-World Replay verification (new process, `--physics ivp`).
    replay = replay_commands_fresh_world(
        nmo,
        game,
        level_nmo,
        solved_commands,
        sector=sector,
        ball=ball,
        subgoals=goal_list,
        require_finish=require_finish,
        expected_final_position=final_state.at if final_state is not None else None,
    )
    verified = bool(replay['replay_verified'])
    return {
        'status': 'passed' if verified else 'failed',
        'verdict': 'PASS' if verified else 'REPLAY_MISMATCH',
        'level': str(level_nmo),
        'workers': max(1, int(workers)),
        'node_budget': node_budget,
        'nodes_expanded': total_nodes,
        'max_frames': max_frames,
        'solve_seconds': solve_s,
        'peak_rss_bytes': peak_rss,
        'subgoals': [sg.to_dict() for sg in goal_list],
        'subgoal_results': subgoal_reports,
        'commands': solved_commands,
        'replay': replay,
    }
