"""Compile level objectives for autoplay.Solver, verify routes and benchmark checkpoint workers.

Both sector and authored routes are replayed from frame zero in an independent ordinary
IVP process before publication. The historical solve_level_hierarchical entry is retained.
"""

from __future__ import annotations

from collections import deque
from contextlib import contextmanager
from dataclasses import replace
import math
from pathlib import Path
import tempfile
import time
from typing import Any, Iterator, Sequence

from ..autoplay.objectives import (
    ACTION_KEYS,
    GoalPlan,
    SemanticSubgoal,
    bind_checkpoints,
    bind_goals,
    expand_batch,
    push_box_macro_commands,
    subgoal_satisfied,
    subgoal_state_bucket,
)
from ..autoplay.pool import MeasuredConnection
from ..autoplay.solve import SectorSearch, Solver
from ..core import project
from ..core.nmo import Nmo
from ..route.room_slice import solve_room_semantics
from ..runtime import (
    DOWN,
    LEFT,
    RIGHT,
    ResolvedRunInput,
    State,
    UP,
    extract_ball_trace_csv,
    launch_control,
    read_state,
    replay_control_commands,
    resolve_backend,
    resolve_run_input,
    steer_from,
    supports_checkpoint_pool,
)
from ..runtime.run_input import check_output_paths

__all__ = [
    'ACTION_KEYS',
    'SemanticSubgoal',
    'benchmark_room_solver_throughput',
    'derive_semantic_subgoals',
    'open_level_pool',
    'replay_commands_fresh_world',
    'solve_level',
    'solve_level_hierarchical',
    'supports_checkpoint_pool',
]

_expand_batch = expand_batch
_push_box_macro_commands = push_box_macro_commands
_subgoal_state_bucket = subgoal_state_bucket
_subgoal_satisfied = subgoal_satisfied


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
    rid = str(room.get('entity_id') or 'room')
    raise ValueError(f'room {rid!r}: exit tile {goal_tile!r} is unreachable from {start_tile!r}')


def derive_semantic_subgoals(
    semantics: dict[str, Any] | None,
    *,
    route_points: Sequence[Sequence[Any]] | None = None,
    room_goals: Sequence[dict[str, str]] | None = None,
    include_finish: bool = True,
    start_sector: int = 1,
) -> list[SemanticSubgoal]:
    """Build ordered world-space subgoals from `gameplay_semantics.json` and route metadata."""
    subgoals: list[SemanticSubgoal] = []
    sem = semantics or {}
    goal_by_room: dict[str, dict[str, str]] = {
        str(g['room_id']): dict(g) for g in (room_goals or ()) if 'room_id' in g
    }

    # 1. Room-level symbolic plans (never reverse-engineered from triangles).
    for room in sem.get('rooms', ()):
        if int(room.get('sector', 1)) < start_sector:
            continue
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
        box_spawns = {
            str(b['entity_id']): tuple(b['spawn_position'])
            for b in room.get('boxes', ())
            if b.get('spawn_position')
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
                                box_spawn=box_spawns.get(bid),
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
    cp_subgoals: list[SemanticSubgoal] = []
    for cp in sem.get('checkpoints', ()):
        if int(cp.get('sector_before', 1)) < start_sector:
            continue
        pos = cp.get('position')
        if pos and len(pos) >= 3:
            cp_subgoals.append(
                SemanticSubgoal(
                    subgoal_id=str(cp.get('entity_id') or cp.get('native_name') or 'checkpoint'),
                    kind='checkpoint',
                    target=(float(pos[0]), float(pos[1]), float(pos[2])),
                    radius=5.0,
                    sector=int(cp.get('sector_before', 1)),
                    checkpoint_sector=int(cp.get('sector_before', 1)),
                    label=str(cp.get('native_name') or 'checkpoint'),
                )
            )

    # Interleave room subgoals and checkpoints in sector order (rooms in sector S precede
    # the checkpoint exiting sector S, which precedes rooms in sector S + 1).
    if cp_subgoals:
        combined: list[tuple[int, int, int, SemanticSubgoal]] = [
            (sg.sector, 0, i, sg) for i, sg in enumerate(subgoals)
        ] + [
            (sg.sector, 1, i, sg) for i, sg in enumerate(cp_subgoals)
        ]
        combined.sort(key=lambda row: (row[0], row[1], row[2]))
        subgoals = [row[3] for row in combined]

    # 3. Route waypoints / final finish balloon from `route_points.json`
    pts = list(route_points or ())
    if pts:
        if start_sector == 1 and not subgoals and len(pts) > 2:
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
    runtime_files: Sequence[tuple[str, Path]] = (),
    run_input: ResolvedRunInput | None = None,
) -> Iterator[tuple[MeasuredConnection, int, State, list[str]]]:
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
        runtime_files=runtime_files,
        run_input=run_input,
    ) as process:
        client = MeasuredConnection(process)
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
    runtime_files: Sequence[tuple[str, Path]] = (),
    run_input: ResolvedRunInput | None = None,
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
                nmo,
                game,
                level_nmo,
                Path(td),
                sector=sector,
                ball=ball,
                workers=w_count,
                runtime_files=runtime_files,
                run_input=run_input,
            ) as (client, root_node, _root_state, _opening):
                frontier = [root_node]
                all_nodes = [root_node]
                for _b in range(max(1, batches)):
                    parent = frontier[-1]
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
    expected_state: State | None = None,
    position_tolerance: float = 0.25,
    max_frames: int | None = None,
    min_checkpoints: int = 0,
    runtime_files: Sequence[tuple[str, Path]] = (),
    run_input: ResolvedRunInput | None = None,
    expected_sha256: str | None = None,
    trace_csv: Path | None = None,
) -> dict[str, Any]:
    """Replay `commands` from frame 0 in a brand-new independent `nmo` process (`--physics ivp`)."""
    level_path = Path(level_nmo).resolve()
    game_path = Path(game).resolve()
    actual_sha = project.digest(level_path)
    if expected_sha256 is not None and actual_sha != expected_sha256:
        raise ValueError(
            f'level NMO changed before fresh replay ({level_path}): '
            f'expected {expected_sha256[:12]}, got {actual_sha[:12]}'
        )
    trace_path = Path(trace_csv).resolve() if trace_csv is not None else None
    if trace_path is not None:
        protected = (
            run_input.protected_paths()
            if run_input
            else [level_path, *(p for _, p in runtime_files)]
        )
        check_output_paths(protected, trace_path, game=game_path)
    subgoals = [replace(goal, body_id=None, event_count=None) for goal in subgoals]
    opening_cp = 0
    sg_idx = 0
    sg_base_cp = 0
    completed_ids: list[str] = []

    def _consume_satisfied(st: State) -> None:
        nonlocal sg_idx, sg_base_cp
        bind_goals(subgoals, st, sector + st.checkpoints - opening_cp)
        while sg_idx < len(subgoals) and _subgoal_satisfied(subgoals[sg_idx], st, sg_base_cp):
            completed_ids.append(subgoals[sg_idx].subgoal_id)
            sg_idx += 1
            sg_base_cp = st.checkpoints

    def _on_opening(_raw: dict[str, Any], st: State) -> bool | None:
        nonlocal sg_base_cp, opening_cp
        opening_cp = sg_base_cp = st.checkpoints
        bind_checkpoints(subgoals, st, sector)
        _consume_satisfied(st)
        return None

    def _on_step(_idx: int, _cmd: str, _raw: dict[str, Any], st: State) -> bool | None:
        if st.deaths > 0:
            return False
        _consume_satisfied(st)
        return None

    trace_rows = 0
    with tempfile.TemporaryDirectory(prefix='replay-trace-') as tdir:
        raw_phys_log = (Path(tdir) / 'physics.csv') if trace_path is not None else None
        res = replay_control_commands(
            nmo,
            game_path,
            level_path,
            commands,
            sector=sector,
            ball=ball,
            enable_bodies=True,
            runtime_files=runtime_files,
            run_input=run_input,
            trace=raw_phys_log,
            observe_opening=(lambda st: bind_goals(subgoals, st, sector))
            if any(g.box_name for g in subgoals)
            else None,
            on_opening=_on_opening,
            on_step=_on_step,
        )
        state = res.final_state
        exit_code = res.exit_code

        reasons: list[str] = []
        if exit_code not in (0, None):
            reasons.append(f'fresh replay process exited with code {exit_code}')
        if state.deaths > 0:
            reasons.append(f'replay died ({state.deaths} death(s) by frame {state.frame})')
        if sg_idx < len(subgoals):
            reasons.append(
                f'replay completed {sg_idx}/{len(subgoals)} subgoals '
                f'(missed {subgoals[sg_idx].subgoal_id!r})'
            )
        if max_frames is not None and state.frame > max_frames:
            reasons.append('replay exceeded frame horizon')
        if state.checkpoints - opening_cp < min_checkpoints:
            reasons.append('replay did not cross the required checkpoints')
        if require_finish and not state.finished:
            reasons.append(f'replay did not finish level by frame {state.frame}')
        if expected_state is not None and state != expected_state:
            reasons.append('final state differs from the search world')
        if expected_final_position is not None:
            drift = math.dist(state.at, expected_final_position)
            if drift > position_tolerance:
                reasons.append(
                    f'replay final position drifted by {drift:.3f}u > {position_tolerance:.3f}u'
                )

        verified = not reasons
        if trace_path is not None and verified and raw_phys_log is not None:
            trace_rows = extract_ball_trace_csv(raw_phys_log, trace_path, min_frame=steer_from(sector))

    sector_completed = verified and (state.checkpoints > opening_cp or state.finished)
    level_finished = bool(state.finished) and state.deaths == 0 and exit_code in (0, None)
    out: dict[str, Any] = {
        'replay_verified': verified,
        'reasons': reasons,
        'nmo_sha256': actual_sha,
        'final_frame': state.frame,
        'final_position': [round(v, 4) for v in state.at],
        'final_ball': state.ball,
        'checkpoints': state.checkpoints,
        'opening_checkpoints': opening_cp,
        'finished': bool(state.finished),
        'sector_completed': sector_completed,
        'level_finished': level_finished,
        'deaths': state.deaths,
        'exit_code': exit_code,
        'completed_subgoals': completed_ids,
        'subgoals_completed': sg_idx == len(subgoals),
    }
    if trace_rows:
        out['trace_csv'] = str(trace_path)
        out['trace_frames'] = trace_rows
    return out


def _level_goals(
    source: ResolvedRunInput,
    solver: Solver,
    room_goals: Sequence[dict[str, str]] | None,
    *,
    require_finish: bool,
) -> list[SemanticSubgoal]:
    markers = solver.markers
    if not source.sidecar_trusted:
        if room_goals:
            raise ValueError('room objectives require verified project semantics')
        return [
            g
            for g in markers
            if g.sector >= source.sector and (require_finish or g.kind != 'finish')
        ]

    semantics = dict(source.load_semantics() or {})
    if not semantics.get('checkpoints'):
        semantics['checkpoints'] = [
            {'native_name': g.subgoal_id, 'position': g.target, 'sector_before': g.sector}
            for g in markers
            if g.kind == 'checkpoint'
        ]
    if room_goals:
        rooms = {room['entity_id'] for room in semantics.get('rooms', ())}
        if any(g.get('room_id') not in rooms for g in room_goals):
            raise ValueError('room objective references a room absent from this project')
    goals = derive_semantic_subgoals(
        semantics,
        route_points=source.load_route_points(),
        room_goals=room_goals,
        include_finish=require_finish,
        start_sector=source.sector,
    )
    if require_finish:
        if goals and goals[-1].kind == 'finish':
            goals[-1] = replace(goals[-1], sector=markers[-1].sector)
        else:
            goals.append(markers[-1])
    return goals


def solve_level(
    source: Path | int | ResolvedRunInput,
    nmo: Nmo,
    game: Path,
    *,
    workers: int = 1,
    backend: str = 'auto',
    node_budget: int | None = None,
    max_frames: int | None = None,
    step_frames: int | None = None,
    sector: int = 1,
    ball: str | None = None,
    room_goals: Sequence[dict[str, str]] | None = None,
    sector_search: SectorSearch | None = None,
    subgoals: Sequence[SemanticSubgoal] | None = None,
    require_finish: bool = True,
    trace_csv: Path | None = None,
) -> dict[str, Any]:
    """Solve a project folder, `.nmo`, or `ResolvedRunInput` hierarchically and verify via fresh replay."""
    run_input = (
        source
        if isinstance(source, ResolvedRunInput)
        else resolve_run_input(source, nmo, game, sector=sector, ball=ball, outputs=(trace_csv,))
    )
    bounded = any(value is not None for value in (node_budget, max_frames, step_frames))
    if (
        sector_search is not None
        and bounded
        and (sector_search.tries != 20000 or sector_search.seeds != 1 or sector_search.beam != 1)
    ):
        raise ValueError('choose a per-sector trial budget or a global node/frame budget')
    last_sector = sector_search.last if sector_search else None
    if bounded:
        sector_search = None
    if (
        sector_search is None
        and not bounded
        and run_input.level_id is not None
        and subgoals is None
        and room_goals is None
    ):
        sector_search = SectorSearch()
    node_budget = 240 if node_budget is None else node_budget
    max_frames = None if sector_search else (3600 if max_frames is None else max_frames)
    step_frames = 20 if step_frames is None else step_frames
    eff_backend = resolve_backend(nmo, backend)
    eff_workers = max(1, int(workers)) if eff_backend == 'pool' else 1
    start = time.perf_counter()
    with tempfile.TemporaryDirectory(prefix='ballance-solve-') as td:
        solver = Solver(
            nmo,
            run_input.game,
            run_input.level_id or run_input.level_nmo,
            Path(td),
            log=lambda _: None,
            backend=eff_backend,
            workers=eff_workers,
            run_input=run_input,
        )
        if subgoals is not None:
            goals = list(subgoals)
            if not goals:
                raise ValueError('explicit goal plan is empty')
        elif sector_search is None or run_input.sidecar_trusted or room_goals:
            goals = _level_goals(run_input, solver, room_goals, require_finish=require_finish)
            if not goals:
                raise ValueError(
                    'no semantic subgoals derived from the supplied objectives or project'
                )
        else:
            goals = []
        opts = sector_search or SectorSearch()
        if last_sector is not None:
            if not run_input.sector <= last_sector <= len(solver.markers):
                raise ValueError('last sector is outside the requested level')
            if last_sector < len(solver.markers):
                if subgoals is not None and any(
                    g.sector > last_sector or g.kind == 'finish' for g in goals
                ):
                    raise ValueError('explicit goal falls beyond the requested last sector')
                if subgoals is None:
                    goals = [g for g in goals if g.sector <= last_sector and g.kind != 'finish']
                require_finish = False
        if subgoals is not None and require_finish and not any(g.kind == 'finish' for g in goals):
            goals.append(solver.markers[-1])
        if not goals and sector_search is None:
            raise ValueError('the requested sector range contains no goals')
        plan = GoalPlan(tuple(goals), node_budget, max_frames, step_frames) if goals else None
        if plan and sector_search and opts.beam > 1:
            raise ValueError('carrying multiple sector exits requires a checkpoint-only route')
        solution = solver.solve(
            first=run_input.sector,
            plan=plan,
            search_marker_sectors=bool(sector_search and plan),
            last=opts.last,
            tries=opts.tries,
            seeds=opts.seeds,
            sector_beam=opts.beam,
            shorten=not opts.quick,
            sure=not opts.quick,
            race=not opts.quick,
        )
        if sector_search and not plan:
            require_finish = last_sector is None or last_sector == len(solver.goals)
    commands = [cmd for leg in solution.legs for cmd in leg.commands]
    if sector_search and goals:
        strategy = 'sector_and_authored_goals'
    elif sector_search:
        strategy = 'retail_autoplay_solver' if run_input.level_id is not None else 'sector_search'
    else:
        strategy = 'semantic_hierarchical'
    result: dict[str, Any] = {
        'strategy': strategy,
        'level': str(run_input.level_nmo),
        'nmo_sha256': run_input.nmo_sha256,
        'backend': eff_backend,
        'workers': eff_workers,
        'run_input': run_input.to_metadata_dict(),
        'solve_seconds': round(time.perf_counter() - start, 3),
        'commands': commands,
        'opening': solution.opening if sector_search else [],
        'subgoals': [goal.to_dict() for goal in goals],
        'sector_completed': False,
        'subgoals_completed': False,
        'level_finished': False,
        'replay': None,
    }
    if sector_search and not goals:
        result.update(
            level_id=run_input.level_id,
            sectors_passed=[leg.sector for leg in solution.legs],
            sectors_missed=solution.missed,
        )
    else:
        goal_nodes = sum(r.nodes for r in solution.goal_results if r.nodes is not None)
        result.update(
            peak_rss_bytes=None, subgoal_results=[r.to_dict() for r in solution.goal_results]
        )
        if sector_search:
            result.update(goal_node_budget=node_budget, goal_nodes_expanded=goal_nodes)
        else:
            result.update(node_budget=node_budget, nodes_expanded=goal_nodes, max_frames=max_frames)
    if sector_search:
        result['tries_per_sector'] = sector_search.tries
    if solution.missed or not solution.legs:
        return {**result, 'status': 'inconclusive', 'verdict': 'INCONCLUSIVE (budget exhausted)'}

    run_input.verify_pinned_digest()
    state = solution.final_state
    assert state is not None
    min_cp = max(0, len(solution.legs) - int(solution.finished)) if sector_search and not goals else 0
    replay = replay_commands_fresh_world(
        nmo,
        run_input.game,
        run_input.level_nmo,
        commands,
        sector=run_input.sector,
        ball=run_input.ball,
        subgoals=goals,
        require_finish=require_finish,
        min_checkpoints=min_cp,
        expected_state=state if sector_search else None,
        expected_final_position=state.at,
        expected_sha256=run_input.nmo_sha256,
        run_input=run_input,
        max_frames=plan.max_frames if plan else None,
        trace_csv=trace_csv,
    )
    verified = replay['replay_verified']
    result.update(
        status='passed' if verified else 'failed',
        verdict='PASS' if verified else 'REPLAY_MISMATCH',
        replay=replay,
        sector_completed=replay['sector_completed'],
        level_finished=replay['level_finished'],
        subgoals_completed=replay['subgoals_completed'],
        objective=dict(
            subgoals=result['subgoals'], require_finish=require_finish, min_checkpoints=min_cp
        ),
    )
    return result


# Historical entry point used by integrations and existing route verification scripts.
solve_level_hierarchical = solve_level
