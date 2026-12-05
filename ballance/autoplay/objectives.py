"""Bounded physical search for an ordered player, box, checkpoint or finish goal."""

from __future__ import annotations

from collections.abc import Callable, Sequence
from dataclasses import asdict, dataclass, replace
import heapq
import math
from typing import Any

from ..runtime.bodies import bind_box, box_position
from ..runtime.control import DOWN, LEFT, MOST, RIGHT, UP, State
from ..extract.scene import SceneObject
from . import search as autoplay_search, space as autoplay_space, steer as autoplay_steer
from .pool import PoolSim
from .sim import Sim
from .terrain import Terrain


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
    box_spawn: tuple[float, float, float] | None = None
    body_id: int | None = None
    checkpoint_sector: int | None = None
    event_count: int | None = None

    def __post_init__(self) -> None:
        if self.kind not in ('reach', 'checkpoint', 'finish', 'push_box'):
            raise ValueError(f'unknown semantic goal kind: {self.kind}')
        if len(self.target) != 3 or not all(math.isfinite(value) for value in self.target):
            raise ValueError('goal target must be three finite coordinates')

    def to_dict(self) -> dict[str, Any]:
        d = asdict(self)
        d.pop('body_id')
        d.pop('event_count')
        d['target'] = list(self.target)
        if self.stand_target is not None:
            d['stand_target'] = list(self.stand_target)
        return d


@dataclass(frozen=True)
class GoalPlan:
    goals: tuple[SemanticSubgoal, ...]
    node_budget: int = 240
    max_frames: int | None = 3600
    step_frames: int = 20
    beam_width: int = 1

    def __post_init__(self) -> None:
        if not self.goals:
            raise ValueError('a goal plan must contain at least one goal')
        if (
            self.node_budget < 0
            or (self.max_frames is not None and self.max_frames < 0)
            or not 1 <= self.step_frames <= MOST
            or self.beam_width < 1
        ):
            raise ValueError(
                'budgets must be non-negative, step_frames in 1..10000, and beam_width >= 1'
            )


def _dist3(a: Sequence[float], b: Sequence[float]) -> float:
    return math.sqrt(
        (float(a[0]) - float(b[0])) ** 2
        + (float(a[1]) - float(b[1])) ** 2
        + (float(a[2]) - float(b[2])) ** 2
    )


def _dist_xz(a: Sequence[float], b: Sequence[float]) -> float:
    return math.hypot(float(a[0]) - float(b[0]), float(a[2]) - float(b[2]))


def bind_checkpoints(goals: list[SemanticSubgoal], opening: State, sector: int) -> None:
    for index, goal in enumerate(goals):
        if goal.checkpoint_sector is not None:
            if goal.checkpoint_sector < sector:
                raise ValueError(
                    f'checkpoint goal {goal.subgoal_id!r} precedes starting sector {sector}'
                )
            expected = opening.checkpoints + goal.checkpoint_sector - sector + 1
            goals[index] = replace(goal, event_count=expected)


def bind_goals(goals: list[SemanticSubgoal], state: State, sector: int) -> bool:
    for index, goal in enumerate(goals):
        if goal.box_name and goal.body_id is None and goal.sector <= sector:
            body = bind_box(state, goal.box_name, goal.box_spawn)
            if body is not None:
                goals[index] = replace(goal, body_id=body)
    return any(g.box_name and g.body_id is None and g.sector == sector for g in goals)


def subgoal_satisfied(subgoal: SemanticSubgoal, state: State, base_checkpoints: int) -> bool:
    if state.deaths > 0:
        return False
    if subgoal.required_ball and state.ball != subgoal.required_ball:
        return False
    if subgoal.kind == 'finish':
        return bool(state.finished)
    if subgoal.kind == 'checkpoint':
        # Proximity is used ONLY for search ranking; acceptance requires a real checkpoint event.
        if subgoal.event_count is not None:
            return state.checkpoints == subgoal.event_count
        return state.checkpoints >= base_checkpoints + 1
    if subgoal.kind == 'push_box':
        if not subgoal.box_name:
            return False
        bpos = box_position(state, subgoal.box_name, subgoal.body_id)
        if bpos is None:
            return False
        return (
            _dist_xz(bpos, subgoal.target) <= subgoal.radius
            and abs(bpos[1] - subgoal.target[1]) <= 3.0
        )
    return (
        _dist_xz(state.at, subgoal.target) <= subgoal.radius
        and abs(state.at[1] - subgoal.target[1]) <= 3.5
    )


def subgoal_state_bucket(subgoal: SemanticSubgoal, st: State) -> tuple[int, int, int, int, int]:
    bx, bz = 0, 0
    if subgoal.kind == 'push_box' and subgoal.box_name:
        bp = box_position(st, subgoal.box_name, subgoal.body_id)
        if bp is not None:
            bx, bz = round(bp[0] / 1.5), round(bp[2] / 1.5)
    return (round(st.at[0] / 1.5), round(st.at[1] / 2.0), round(st.at[2] / 1.5), bx, bz)


def _subgoal_heuristic(subgoal: SemanticSubgoal, state: State) -> float:
    if subgoal.kind == 'push_box' and subgoal.box_name:
        bpos = box_position(state, subgoal.box_name, subgoal.body_id)
        if bpos is None:
            return 1e6
        box_dist = _dist3(bpos, subgoal.target)
        ref = subgoal.stand_target if subgoal.stand_target is not None else bpos
        ball_dist = _dist3(state.at, ref)
        return box_dist * 3.0 + ball_dist * 0.5
    return _dist3(state.at, subgoal.target)


class TerrainPlanner:
    """Lazily builds `autoplay.space.ground` + clearance map once per solve if needed."""

    def __init__(
        self,
        load_scene: Callable[[], list[SceneObject]],
        *,
        load_terrain: Callable[[], Terrain] | None = None,
    ) -> None:
        self._load_scene = load_scene
        self._load_terrain = load_terrain
        self._loaded = False
        self._terrain: Terrain | None = None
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
                if self._load_terrain is not None:
                    self._terrain = self._load_terrain()
                else:
                    scene_objs = self._load_scene()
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


def expand_batch(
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
    allocated: list[Sim | PoolSim] = []
    try:
        for parent, cmd, parent_cmds in work_items:
            child = parent.fork()
            allocated.append(child)
            st = child.run(cmd)
            out_seq.append((child, st, parent_cmds + [cmd]))
    except BaseException:
        _close_branches(allocated)
        raise
    return out_seq


def push_box_macro_commands(
    subgoal: SemanticSubgoal,
    start_state: State,
    max_step_frames: int,
) -> list[str] | None:
    """Build an observation-bound two-step push macro using the exact live box coordinates."""
    if subgoal.kind != 'push_box' or not subgoal.box_name or max_step_frames < 90:
        return None
    bpos = box_position(start_state, subgoal.box_name, subgoal.body_id)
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
    align_frames = min(
        MOST, max_step_frames // 2, max(120, int(_dist_xz(start_state.at, stand) * 20))
    )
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


def search_goal(
    start_sim: Sim | PoolSim,
    subgoal: SemanticSubgoal,
    *,
    workers: int,
    node_budget: int,
    max_frames: int,
    step_frames: int,
    terrain_planner: TerrainPlanner | None = None,
    beam_width: int = 1,
) -> tuple[Sim | PoolSim | None, State, list[str], int, float]:
    """Solve one `SemanticSubgoal` from `start_sim` on either `PoolSim` or fork `Sim`.

    Releases pruned/dead handles promptly and returns `(win_sim_or_None, best_state,
    win_commands, nodes_used, best_dist)`. Never closes `start_sim` on failure.
    """
    assert start_sim.state is not None
    start_state = start_sim.state
    base_cp = start_state.checkpoints
    if start_state.frame > max_frames:
        return None, start_state, [], 0, _subgoal_heuristic(subgoal, start_state)
    if subgoal_satisfied(subgoal, start_state, base_cp):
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
            steer_frames = min(
                MOST, rem_frames, max(240, int(_dist3(start_state.at, subgoal.target) * 18))
            )
            if steer_frames >= 30 and nodes_used < node_budget:
                tx, _ty, tz = subgoal.target
                steer_cmd = f'steer {steer_frames} 0 {tx:.3f},{tz:.3f}'
                child, st, d = _try_macro_seq([steer_cmd])
                if child is not None and st is not None:
                    if subgoal_satisfied(subgoal, st, base_cp):
                        _cleanup(child)
                        return child, st, [steer_cmd], nodes_used, 0.0
                    if d < _subgoal_heuristic(subgoal, start_state) - 1.0:
                        heapq.heappush(heap, (round(d, 4), seq, child, st, [steer_cmd]))
                        seq += 1

            # If direct steer didn't satisfy the subgoal, try terrain-guided multi-waypoint steer.
            if terrain_planner is not None and nodes_used < node_budget:
                t_cmd = terrain_planner.plan_steer_command(
                    start_state.at, subgoal.target, rem_frames
                )
                if t_cmd is not None:
                    child, st, d = _try_macro_seq([t_cmd])
                    if child is not None and st is not None:
                        if subgoal_satisfied(subgoal, st, base_cp):
                            _cleanup(child)
                            return child, st, [t_cmd], nodes_used, 0.0
                        if d < _subgoal_heuristic(subgoal, start_state) - 1.0:
                            heapq.heappush(heap, (round(d, 4), seq, child, st, [t_cmd]))
                            seq += 1

        elif subgoal.kind == 'push_box' and rem_frames >= 90 and nodes_used < node_budget:
            push_cmds = push_box_macro_commands(subgoal, start_state, rem_frames)
            if push_cmds is not None:
                child, st, d = _try_macro_seq(push_cmds)
                if child is not None and st is not None:
                    if subgoal_satisfied(subgoal, st, base_cp):
                        _cleanup(child)
                        return child, st, list(push_cmds), nodes_used, 0.0
                    if d < _subgoal_heuristic(subgoal, start_state) - 0.5:
                        heapq.heappush(heap, (round(d, 4), seq, child, st, list(push_cmds)))
                        seq += 1

        # 2. Best-first beam search over discrete player key bursts (promptly closing dead branches).
        visited: set[tuple[int, int, int, int, int]] = set()
        while heap and nodes_used < node_budget:
            parents: list[tuple[Sim | PoolSim, State, list[str]]] = []
            pop_limit = max(1, beam_width)
            while heap and len(parents) < pop_limit:
                _sc, _sid, p_sim, st, cmds = heapq.heappop(heap)
                if st.frame + step_frames > max_frames:
                    if p_sim is not start_sim and p_sim in owned:
                        owned.remove(p_sim)
                        p_sim.close()
                    continue
                bkt = subgoal_state_bucket(subgoal, st)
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

            results = expand_batch(work_items, workers)
            nodes_used += len(results)

            owned.extend(child for child, _, _ in results)
            # Release expanded parent handles immediately once their children are published.
            expanded_parents = [p_sim for p_sim, _st, _cmds in parents if p_sim is not start_sim]
            for p_sim in expanded_parents:
                if p_sim in owned:
                    owned.remove(p_sim)
            _close_branches(expanded_parents)

            dead_children: list[Sim | PoolSim] = []
            for child, st, cmds in results:
                if st.deaths > 0:
                    dead_children.append(child)
                    continue
                d = _subgoal_heuristic(subgoal, st)
                if d < best_dist:
                    best_dist = d
                    best_state = st
                if subgoal_satisfied(subgoal, st, base_cp):
                    _cleanup(child)
                    return child, st, cmds, nodes_used, 0.0
                if (
                    st.frame + step_frames > max_frames
                    or subgoal_state_bucket(subgoal, st) in visited
                ):
                    dead_children.append(child)
                    continue
                score = d + 0.002 * st.frame
                heapq.heappush(heap, (round(score, 4), seq, child, st, cmds))
                seq += 1
            if dead_children:
                for child in dead_children:
                    owned.remove(child)
                _close_branches(dead_children)

        _cleanup(None)
        return None, best_state, [], nodes_used, best_dist
    except BaseException:
        _cleanup(None)
        raise
