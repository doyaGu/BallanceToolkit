"""Hierarchical semantic solver, throughput benchmark, and fresh-world replay verifier.

Consumes `gameplay_semantics.json` (plus optional `route_points.json`) via a
digest-pinned `ResolvedRunInput`, decomposes a level into ordered subgoals
(room tile navigation, box pushes, checkpoints, finish balloon), solves each
subgoal over `autoplay`'s unified `Sim` / `PoolSim` control layer (augmenting
discrete search with terrain-guided steering and observation-bound box-push
macro-actions), and strictly verifies every winning command sequence by
replaying from frame 0 in a brand-new independent `--physics ivp` process.

Honest budget contract:
  - Exhausting `node_budget` or `max_frames` ALWAYS returns
    `status='inconclusive'` / `verdict='INCONCLUSIVE (budget exhausted)'`.
  - A route is marked `PASS` ONLY after fresh-world independent replay confirms
    zero deaths, clean process exit, pinned NMO digest, and exact completion of
    all subgoals / finish conditions.
"""

from __future__ import annotations

from collections import deque
from contextlib import contextmanager
from dataclasses import asdict, dataclass
import heapq
import math
from pathlib import Path
import tempfile
import time
from typing import Any, Iterator, Sequence

from ..autoplay import search as autoplay_search, space as autoplay_space, steer as autoplay_steer
from ..autoplay.pool import PoolSim
from ..autoplay.sim import Sim
from ..core import project
from ..core.nmo import Nmo
from ..route.room_slice import solve_room_semantics
from ..runtime import (
    DOWN,
    LEFT,
    MOST,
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
from ..view import scene as view_scene
from .checkpoint_pool import Client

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
        if name == body_name:
            return pos
    return None


def _subgoal_satisfied(subgoal: SemanticSubgoal, state: State, base_checkpoints: int) -> bool:
    if state.deaths > 0:
        return False
    if subgoal.required_ball and state.ball != subgoal.required_ball:
        return False
    if subgoal.kind == 'finish':
        return bool(state.finished)
    if subgoal.kind == 'checkpoint':
        # Proximity is used ONLY for search ranking; acceptance requires a real checkpoint event.
        return state.checkpoints >= base_checkpoints + 1
    if subgoal.kind == 'push_box':
        if not subgoal.box_name:
            return False
        bpos = _find_body_pos(state, subgoal.box_name)
        if bpos is None:
            return False
        return _dist_xz(bpos, subgoal.target) <= subgoal.radius and abs(bpos[1] - subgoal.target[1]) <= 3.0
    return _dist_xz(state.at, subgoal.target) <= subgoal.radius and abs(state.at[1] - subgoal.target[1]) <= 3.5


def _subgoal_state_bucket(subgoal: SemanticSubgoal, st: State) -> tuple[int, int, int, int, int]:
    bx, bz = 0, 0
    if subgoal.kind == 'push_box' and subgoal.box_name:
        bp = _find_body_pos(st, subgoal.box_name)
        if bp is not None:
            bx, bz = round(bp[0] / 1.5), round(bp[2] / 1.5)
    return (round(st.at[0] / 1.5), round(st.at[1] / 2.0), round(st.at[2] / 1.5), bx, bz)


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
    rid = str(room.get('entity_id') or 'room')
    raise ValueError(f'room {rid!r}: exit tile {goal_tile!r} is unreachable from {start_tile!r}')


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
    cp_subgoals: list[SemanticSubgoal] = []
    for cp in sem.get('checkpoints', ()):
        pos = cp.get('position')
        if pos and len(pos) >= 3:
            cp_subgoals.append(
                SemanticSubgoal(
                    subgoal_id=str(cp.get('entity_id') or cp.get('native_name') or 'checkpoint'),
                    kind='checkpoint',
                    target=(float(pos[0]), float(pos[1]), float(pos[2])),
                    radius=5.0,
                    sector=int(cp.get('sector_before', 1)),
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
    runtime_files: Sequence[tuple[str, Path]] = (),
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
        runtime_files=runtime_files,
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
    runtime_files: Sequence[tuple[str, Path]] = (),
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
    position_tolerance: float = 0.25,
    runtime_files: Sequence[tuple[str, Path]] = (),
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
        trace_path.parent.mkdir(parents=True, exist_ok=True)
        trace_path.unlink(missing_ok=True)

    sg_idx = 0
    sg_base_cp = 0
    completed_ids: list[str] = []

    def _consume_satisfied(st: State) -> None:
        nonlocal sg_idx, sg_base_cp
        while sg_idx < len(subgoals) and _subgoal_satisfied(subgoals[sg_idx], st, sg_base_cp):
            completed_ids.append(subgoals[sg_idx].subgoal_id)
            sg_idx += 1
            sg_base_cp = st.checkpoints

    def _on_opening(_raw: dict[str, Any], st: State) -> bool | None:
        nonlocal sg_base_cp
        sg_base_cp = st.checkpoints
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
            trace=raw_phys_log,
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
        if require_finish and not state.finished:
            reasons.append(f'replay did not finish level by frame {state.frame}')
        if expected_final_position is not None:
            drift = _dist3(state.at, expected_final_position)
            if drift > position_tolerance:
                reasons.append(
                    f'replay final position drifted by {drift:.3f}u > {position_tolerance:.3f}u'
                )

        verified = not reasons
        if trace_path is not None and verified and raw_phys_log is not None and raw_phys_log.is_file():
            trace_rows = extract_ball_trace_csv(raw_phys_log, trace_path, min_frame=steer_from(sector))

    sector_completed = sg_idx == len(subgoals) and state.deaths == 0 and exit_code in (0, None)
    level_finished = bool(state.finished) and state.deaths == 0 and exit_code in (0, None)
    out: dict[str, Any] = {
        'replay_verified': verified,
        'reasons': reasons,
        'nmo_sha256': actual_sha,
        'final_frame': state.frame,
        'final_position': [round(v, 4) for v in state.at],
        'final_ball': state.ball,
        'checkpoints': state.checkpoints,
        'finished': bool(state.finished),
        'sector_completed': sector_completed,
        'level_finished': level_finished,
        'deaths': state.deaths,
        'exit_code': exit_code,
        'completed_subgoals': completed_ids,
    }
    if trace_path is not None and verified and trace_path.is_file():
        out['trace_csv'] = str(trace_path)
        out['trace_frames'] = trace_rows
    return out


class _LazyTerrainPlanner:
    """Lazily builds `autoplay.space.ground` + clearance map once per solve if needed."""

    def __init__(self, level_nmo: Path, nmo: Nmo) -> None:
        self._level_nmo = level_nmo
        self._nmo = nmo
        self._loaded = False
        self._terrain: Any = None
        self._clearance: dict[tuple[int, int, int], float] | None = None

    def plan_steer_command(
        self,
        start_pos: tuple[float, float, float],
        target_pos: tuple[float, float, float],
        max_step_frames: int,
    ) -> str | None:
        if max_step_frames < 30:
            return None
        if not self._loaded:
            self._loaded = True
            try:
                scene_objs = view_scene.load(self._level_nmo, self._nmo, hidden=True)
                self._terrain = autoplay_space.ground(scene_objs)
                if self._terrain.layers:
                    self._clearance = autoplay_search.clearance(self._terrain)
            except Exception:
                self._terrain = None
                self._clearance = None
        if self._terrain is None or self._clearance is None or not self._terrain.layers:
            return None
        s_node = autoplay_search.nearest(self._terrain, start_pos, reach=6)
        g_node = autoplay_search.nearest(self._terrain, target_pos, reach=6)
        if s_node is None or g_node is None or s_node == g_node:
            return None
        raw_path = autoplay_search.find_path(self._terrain, self._clearance, s_node, g_node)
        if not raw_path or len(raw_path) < 2:
            return None
        pts = autoplay_steer.simplify(raw_path)
        if not pts:
            return None
        # Ensure the final waypoint targets the exact requested XZ coordinate.
        pts[-1] = autoplay_steer.SteerPoint(target_pos[0], target_pos[2])
        plen = autoplay_steer.path_length(pts)
        frames = min(MOST, max_step_frames, max(240, int(plen * 20)))
        if frames < 30:
            return None
        return f'steer {frames} 0 {autoplay_steer.format_points(pts)}'


def _close_branches(sims: Sequence[Sim | PoolSim]) -> None:
    if not sims:
        return
    pool_groups: dict[int, list[PoolSim]] = {}
    others: list[Sim] = []
    for sim in sims:
        if isinstance(sim, PoolSim):
            pool_groups.setdefault(id(sim.pool), []).append(sim)
        else:
            others.append(sim)
    for group in pool_groups.values():
        group[0].pool.close_many(group)
    for sim in others:
        sim.close()


def _expand_batch(
    work_items: Sequence[tuple[Sim | PoolSim, str, list[str]]],
    workers: int,
) -> list[tuple[Sim | PoolSim, State, list[str]]]:
    """Fork and execute `(parent_sim, cmd, parent_cmds)` items in deterministic submission order."""
    if not work_items:
        return []
    first_parent = work_items[0][0]
    if isinstance(first_parent, PoolSim) and workers > 1:
        pool = first_parent.pool
        children: list[PoolSim] = []
        cmd_lists: list[list[str]] = []
        pairs: list[tuple[PoolSim, str]] = []
        try:
            for parent, cmd, parent_cmds in work_items:
                child = parent.fork()
                children.append(child)
                cmd_lists.append(parent_cmds + [cmd])
                pairs.append((child, cmd))
            pool.submit_sims(pairs)
            pending: list[PoolSim] = [c for c in children if c.job is not None]
            first_error: Exception | None = None
            while pending:
                done = pool.wait_sims(pending)
                done_ids = {id(sim) for sim, _ in done}
                pending = [c for c in pending if id(c) not in done_ids]
                for _sim, err in done:
                    if err is not None and first_error is None:
                        first_error = err
            if first_error is not None:
                raise RuntimeError(f'checkpoint pool worker failed: {first_error}') from first_error
            # Consume replies in exact submission order (deterministic regardless of worker arrival).
            out: list[tuple[Sim | PoolSim, State, list[str]]] = []
            for child, cmds in zip(children, cmd_lists):
                st = child.receive()
                out.append((child, st, cmds))
            return out
        except BaseException:
            pool.close_many(children)
            raise

    out_seq: list[tuple[Sim | PoolSim, State, list[str]]] = []
    for parent, cmd, parent_cmds in work_items:
        child = parent.fork()
        try:
            st = child.run(cmd)
        except BaseException:
            child.close()
            raise
        out_seq.append((child, st, parent_cmds + [cmd]))
    return out_seq


def _push_box_macro_commands(
    subgoal: SemanticSubgoal,
    start_state: State,
    max_step_frames: int,
) -> list[str] | None:
    """Build an observation-bound two-step push macro using the exact live box coordinates."""
    if subgoal.kind != 'push_box' or not subgoal.box_name or max_step_frames < 90:
        return None
    bpos = _find_body_pos(start_state, subgoal.box_name)
    if bpos is None:
        return None
    dx = subgoal.target[0] - bpos[0]
    dz = subgoal.target[2] - bpos[2]
    dist = math.hypot(dx, dz)
    if dist < 0.25:
        return None
    ux, uz = dx / dist, dz / dist
    stand = (bpos[0] - ux * 3.8, bpos[1], bpos[2] - uz * 3.8)
    if subgoal.stand_target is not None:
        # Use declared stand tile if it is genuinely behind the box along the push axis.
        sdx = bpos[0] - subgoal.stand_target[0]
        sdz = bpos[2] - subgoal.stand_target[2]
        if sdx * ux + sdz * uz > 1.5:
            stand = subgoal.stand_target
    align_frames = min(MOST, max_step_frames // 2, max(120, int(_dist_xz(start_state.at, stand) * 20)))
    push_frames = min(MOST, max_step_frames - align_frames, max(90, int((dist + 4.5) * 24)))
    if align_frames < 30 or push_frames < 40:
        return None
    through_x = subgoal.target[0] + ux * 1.0
    through_z = subgoal.target[2] + uz * 1.0
    push_pt = autoplay_steer.SteerPoint(through_x, through_z, push=min(90, push_frames))
    return [
        f'steer {align_frames} 0 {stand[0]:.3f},{stand[2]:.3f}',
        f'steer {push_frames} 0 {push_pt}',
    ]


def _solve_one_subgoal_sim(
    start_sim: Sim | PoolSim,
    subgoal: SemanticSubgoal,
    *,
    workers: int,
    node_budget: int,
    max_frames: int,
    step_frames: int,
    terrain_planner: _LazyTerrainPlanner | None = None,
    beam_width: int = 8,
) -> tuple[Sim | PoolSim | None, State, list[str], int, float]:
    """Solve one `SemanticSubgoal` from `start_sim` on either `PoolSim` or fork `Sim`.

    Releases pruned/dead handles promptly and returns `(win_sim_or_None, best_state,
    win_commands, nodes_used, best_dist)`. Never closes `start_sim` on failure.
    """
    assert start_sim.state is not None
    start_state = start_sim.state
    base_cp = start_state.checkpoints
    if _subgoal_satisfied(subgoal, start_state, base_cp):
        return start_sim, start_state, [], 0, 0.0

    start_sim.rebase()
    best_dist = _subgoal_heuristic(subgoal, start_state)
    best_state = start_state
    nodes_used = 0
    owned: list[Sim | PoolSim] = []

    def _cleanup(keep: Sim | PoolSim | None) -> None:
        to_close = [s for s in owned if s is not keep and s is not start_sim]
        owned.clear()
        _close_branches(to_close)

    def _try_macro_seq(cmds: Sequence[str]) -> tuple[Sim | PoolSim | None, State | None, float]:
        nonlocal nodes_used, best_dist, best_state
        if not cmds or nodes_used >= node_budget:
            return None, None, best_dist
        child = start_sim.fork()
        st = start_state
        try:
            for c in cmds:
                st = child.run(c)
                if st.deaths > 0:
                    break
        except BaseException:
            child.close()
            raise
        nodes_used += 1
        d = _subgoal_heuristic(subgoal, st)
        if st.deaths > 0:
            child.close()
            return None, st, d
        if d < best_dist:
            best_dist = d
            best_state = st
        owned.append(child)
        return child, st, d

    try:
        heap: list[tuple[float, int, Sim | PoolSim, State, list[str]]] = []
        seq = 1
        heapq.heappush(heap, (round(best_dist, 4), 0, start_sim, start_state, []))
        rem_frames = max(0, max_frames - start_state.frame)

        # 1. Macro-actions: direct steer -> lazy terrain-guided steer (or observation-bound push_box).
        if subgoal.kind in ('reach', 'checkpoint', 'finish') and rem_frames >= 30:
            steer_frames = min(MOST, rem_frames, max(240, int(_dist3(start_state.at, subgoal.target) * 18)))
            if steer_frames >= 30 and nodes_used < node_budget:
                tx, _ty, tz = subgoal.target
                steer_cmd = f'steer {steer_frames} 0 {tx:.3f},{tz:.3f}'
                child, st, d = _try_macro_seq([steer_cmd])
                if child is not None and st is not None:
                    if _subgoal_satisfied(subgoal, st, base_cp):
                        _cleanup(child)
                        return child, st, [steer_cmd], nodes_used, 0.0
                    if d < _subgoal_heuristic(subgoal, start_state) - 1.0:
                        heapq.heappush(heap, (round(d, 4), seq, child, st, [steer_cmd]))
                        seq += 1

            # If direct steer didn't satisfy the subgoal, try terrain-guided multi-waypoint steer.
            if terrain_planner is not None and nodes_used < node_budget:
                t_cmd = terrain_planner.plan_steer_command(start_state.at, subgoal.target, rem_frames)
                if t_cmd is not None:
                    child, st, d = _try_macro_seq([t_cmd])
                    if child is not None and st is not None:
                        if _subgoal_satisfied(subgoal, st, base_cp):
                            _cleanup(child)
                            return child, st, [t_cmd], nodes_used, 0.0
                        if d < _subgoal_heuristic(subgoal, start_state) - 1.0:
                            heapq.heappush(heap, (round(d, 4), seq, child, st, [t_cmd]))
                            seq += 1

        elif subgoal.kind == 'push_box' and rem_frames >= 90 and nodes_used < node_budget:
            push_cmds = _push_box_macro_commands(subgoal, start_state, rem_frames)
            if push_cmds is not None:
                child, st, d = _try_macro_seq(push_cmds)
                if child is not None and st is not None:
                    if _subgoal_satisfied(subgoal, st, base_cp):
                        _cleanup(child)
                        return child, st, list(push_cmds), nodes_used, 0.0
                    if d < _subgoal_heuristic(subgoal, start_state) - 0.5:
                        heapq.heappush(heap, (round(d, 4), seq, child, st, list(push_cmds)))
                        seq += 1

        # 2. Best-first beam search over discrete player key bursts (promptly closing dead branches).
        visited: set[tuple[int, int, int, int, int]] = set()
        while heap and nodes_used < node_budget:
            parents: list[tuple[Sim | PoolSim, State, list[str]]] = []
            pop_limit = max(1, min(beam_width, max(1, workers)))
            while heap and len(parents) < pop_limit:
                _sc, _sid, p_sim, st, cmds = heapq.heappop(heap)
                if st.frame + step_frames > max_frames:
                    if p_sim is not start_sim and p_sim in owned:
                        owned.remove(p_sim)
                        p_sim.close()
                    continue
                bkt = _subgoal_state_bucket(subgoal, st)
                if bkt in visited:
                    if p_sim is not start_sim and p_sim in owned:
                        owned.remove(p_sim)
                        p_sim.close()
                    continue
                visited.add(bkt)
                parents.append((p_sim, st, cmds))
            if not parents:
                break

            work_items: list[tuple[Sim | PoolSim, str, list[str]]] = []
            for p_sim, _st, p_cmds in parents:
                for k in ACTION_KEYS:
                    if nodes_used + len(work_items) >= node_budget:
                        break
                    work_items.append((p_sim, f'step {min(step_frames, MOST)} {k}', p_cmds))
                if nodes_used + len(work_items) >= node_budget:
                    break
            if not work_items:
                break

            results = _expand_batch(work_items, workers)
            nodes_used += len(results)

            # Release expanded parent handles immediately once their children are published.
            expanded_parents = [p_sim for p_sim, _st, _cmds in parents if p_sim is not start_sim]
            for p_sim in expanded_parents:
                if p_sim in owned:
                    owned.remove(p_sim)
            _close_branches(expanded_parents)

            dead_children: list[Sim | PoolSim] = []
            for idx_r, (child, st, cmds) in enumerate(results):
                if st.deaths > 0:
                    dead_children.append(child)
                    continue
                d = _subgoal_heuristic(subgoal, st)
                if d < best_dist:
                    best_dist = d
                    best_state = st
                if _subgoal_satisfied(subgoal, st, base_cp):
                    # Close all other children from this batch plus any remaining owned frontier.
                    other_batch = [
                        c for j, (c, _s, _m) in enumerate(results) if j != idx_r and c not in dead_children
                    ]
                    _close_branches(dead_children + other_batch)
                    _cleanup(child)
                    return child, st, cmds, nodes_used, 0.0
                owned.append(child)
                score = d + 0.002 * st.frame
                heapq.heappush(heap, (round(score, 4), seq, child, st, cmds))
                seq += 1
            if dead_children:
                _close_branches(dead_children)

        _cleanup(None)
        return None, best_state, [], nodes_used, best_dist
    except BaseException:
        _cleanup(None)
        raise


def solve_level_hierarchical(
    source: Path | int | ResolvedRunInput,
    nmo: Nmo,
    game: Path,
    *,
    workers: int = 1,
    backend: str = 'auto',
    node_budget: int = 240,
    max_frames: int = 3600,
    step_frames: int = 20,
    sector: int = 1,
    ball: str | None = None,
    room_goals: Sequence[dict[str, str]] | None = None,
    subgoals: Sequence[SemanticSubgoal] | None = None,
    require_finish: bool = True,
    trace_csv: Path | None = None,
) -> dict[str, Any]:
    """Solve a project folder, `.nmo`, or `ResolvedRunInput` hierarchically and verify via fresh replay."""
    run_input = (
        source
        if isinstance(source, ResolvedRunInput)
        else resolve_run_input(source, nmo, game, sector=sector, ball=ball)
    )
    semantics = run_input.load_semantics()
    route_points = run_input.load_route_points()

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

    eff_backend = resolve_backend(nmo, backend)
    eff_workers = max(1, int(workers)) if eff_backend == 'pool' else 1

    t0 = time.perf_counter()
    total_nodes = 0
    solved_commands: list[str] = []
    subgoal_reports: list[dict[str, Any]] = []
    all_solved = True
    final_state: State | None = None
    terrain_planner = _LazyTerrainPlanner(run_input.level_nmo, nmo)

    with tempfile.TemporaryDirectory(prefix='semantic-solver-') as td:
        sim = Sim.start(
            nmo,
            run_input.game,
            run_input.level_nmo,
            Path(td),
            sector=run_input.sector,
            ball=run_input.ball,
            backend=eff_backend,
            workers=eff_workers,
            runtime_files=run_input.runtime_files,
        )
        cur_sim: Sim | PoolSim = sim
        try:
            for sg in goal_list:
                remaining_budget = max(0, node_budget - total_nodes)
                win_sim, best_st, sg_cmds, used, best_dist = _solve_one_subgoal_sim(
                    cur_sim,
                    sg,
                    workers=eff_workers,
                    node_budget=remaining_budget,
                    max_frames=max_frames,
                    step_frames=step_frames,
                    terrain_planner=terrain_planner,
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
        finally:
            cur_sim.close()

    solve_s = round(time.perf_counter() - t0, 3)

    if not all_solved:
        return {
            'status': 'inconclusive',
            'verdict': 'INCONCLUSIVE (budget exhausted)',
            'level': str(run_input.level_nmo),
            'nmo_sha256': run_input.nmo_sha256,
            'backend': eff_backend,
            'workers': eff_workers,
            'run_input': run_input.to_metadata_dict(),
            'node_budget': node_budget,
            'nodes_expanded': total_nodes,
            'max_frames': max_frames,
            'solve_seconds': solve_s,
            'peak_rss_bytes': None,
            'sector_completed': False,
            'level_finished': False,
            'subgoals': [sg.to_dict() for sg in goal_list],
            'subgoal_results': subgoal_reports,
            'commands': solved_commands,
            'replay': None,
        }

    # Verify the `.nmo` file on disk has not changed since resolution, then run fresh replay!
    run_input.verify_pinned_digest()
    replay = replay_commands_fresh_world(
        nmo,
        run_input.game,
        run_input.level_nmo,
        solved_commands,
        sector=run_input.sector,
        ball=run_input.ball,
        subgoals=goal_list,
        require_finish=require_finish,
        expected_final_position=final_state.at if final_state is not None else None,
        runtime_files=run_input.runtime_files,
        expected_sha256=run_input.nmo_sha256,
        trace_csv=trace_csv,
    )
    verified = bool(replay['replay_verified'])
    return {
        'status': 'passed' if verified else 'failed',
        'verdict': 'PASS' if verified else 'REPLAY_MISMATCH',
        'level': str(run_input.level_nmo),
        'nmo_sha256': run_input.nmo_sha256,
        'backend': eff_backend,
        'workers': eff_workers,
        'run_input': run_input.to_metadata_dict(),
        'node_budget': node_budget,
        'nodes_expanded': total_nodes,
        'max_frames': max_frames,
        'solve_seconds': solve_s,
        'peak_rss_bytes': None,
        'sector_completed': bool(replay['sector_completed']),
        'level_finished': bool(replay['level_finished']),
        'subgoals': [sg.to_dict() for sg in goal_list],
        'subgoal_results': subgoal_reports,
        'commands': solved_commands,
        'replay': replay,
    }
