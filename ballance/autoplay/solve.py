"""A whole level sought through, sector after sector, in one game.

The level's ground is where a ball can be on what it collides with (space).
Which of the mechanisms' parts are ground is asked of the game: the parts it
holds as bodies that can move are not, and the ways of a sector (guide) take
them as things in the way and things to ride, each by its kind.  The
game starts at the first sector; each sector's way is sought from the state
the last one ended in (seek), with a Guide to that sector's checkpoint, or
to the balloon at the end. The ball rolls on through each checkpoint. If a
sector is hard to find, a retry settles at the checkpoint first and leaves
the estimated flight-speed penalty out of its guide.

What the tries teach is kept in a book, by kind (book): given a file, it
goes on from level to level.

The solution is the commands given, from the game's start: played again in a
new game they come to the same end, which replay() checks.
"""

from __future__ import annotations

import heapq
import math
import random
import time
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass, field, replace
from functools import cached_property
from pathlib import Path

from ..core.nmo import Nmo
from ..runtime.control import Point3, steer_from
from ..runtime.run_input import ResolvedRunInput, resolve_run_input, retail_start_ball
from ..extract import scene as scenes
from ..extract.scene import SceneObject
from .book import Book
from .guide import BALL_UP, DOUBT, EASY, GRADE_LIMITS, MOST_RISE, NOWHERE, Guide, Ways, part_kind
from .modules import (
    BridgeSwitch,
    FanField,
    Pusher,
    bridge_switches,
    crate_barriers,
    fan_fields,
    ground_parts,
    pushers,
    stack_axes,
)
from .objectives import (
    GoalPlan,
    SemanticSubgoal,
    TerrainPlanner,
    bind_checkpoints,
    bind_goals,
    search_goal,
    subgoal_satisfied,
)
from .pool import PoolSim
from .regions import (
    INF_BREAKS,
    SectorBallPlan,
    default_finish_balls,
    describe_next_break,
    plan_level_balls,
    propose_shortcuts,
)
from .search import nearest, neighbours
from .seek import (
    AT_ONCE, EXIT_FRAME_MARGIN, TURN, DropBridge, LowerStack, Node, Objective, PressSwitch,
    RaiseLift, ReachFloor, Seeker, SlidePusher,
)
from .seek import commands, labels
from .sim import Sim
from ..runtime.control import State
from .space import ground, ground_with
from .terrain import Terrain

SWAP = 100  # frames a checkpoint takes to swap the sectors
STOP = 150  # frames allowed to stop at a checkpoint
RACE_TRIES = 1500  # tries, at least, a way found is raced against with
MAX_RACE_TRIES = 4500  # keep the time spent shortening a proven route bounded
GREEDS = (2.5, 1.8, 3.5, 1.4, 5.0)  # the weights a sector is sought again with, in turn
RACES = 2  # times it is raced against, each time the quicker way
RACE_GAIN = 15  # frames a race must gain for another to be run
PORTFOLIO = 400  # tries a search of a sector goes on with before the next has its turn
RETRY_TRIES = 3 * PORTFOLIO  # try a settled entry before spending the rest of the budget
WORLD_RETRY_AT = 3 * RETRY_TRIES  # revisit changed terrain after the regular search stalls
REGULAR_COST_RATIO = 3.0  # try the simpler guide first when the estimated costs diverge
SWITCH_TRIES = 8000
WEIGHT_TRIES = 2100
PUSHER_TRIES = 4600
GOAL_REACH = 6.0  # a guide's step this near a sector's goal marker passes it
ARM_REACH = 4.0  # a rotating arm's end this near a drawbridge's plank knocks it
BRIDGE_TRIES = 3600
CLEAR_AGAIN = 2  # times a clearing that leaves the ball stuck is sought again
NOWHERE_GAIN = 5.0  # a search that gets the ball no nearer than this got nowhere
NOWHERE_LOST = 0.9  # a search that loses this share of its tries got nowhere
LIFT_TRIES = 12000  # a lift may stand at the far end of its sector
LIFT_WALL_OUT = 11.0  # how far from a lift's middle the ball rolls toward each wall
LIFT_GATE_OUT = 13.0  # where before a lift's gate the ball comes in from
MOMENTUM_TRIES = 3600
RETURN_TRIES = 2600
STACK_TRIES = 4000
SURE_OF = 12  # plays a little off a way is tried with
SAME_PART = 3.0  # a body this near a part of its name is that part
CARRYOVER_GAP = 300.0  # next-sector cost excess that marks an arrival ball soft-locked
SHORTCUT_PROBE_TRIES = 600  # Stage-1 landing probe budget per shortcut proposal
MIN_SHORTCUT_GAIN_FRAMES = 15  # minimum frame saving required to accept a shortcut route


@dataclass(frozen=True)
class SectorSearch:
    tries: int = 20000
    last: int | None = None
    seeds: int = 1
    beam: int = 1
    quick: bool = False

    def __post_init__(self) -> None:
        if self.tries < 0 or self.seeds < 1 or self.beam < 1:
            raise ValueError('tries must be non-negative and seeds and beam must be positive')


@dataclass(frozen=True)
class GoalResult:
    goal: SemanticSubgoal
    nodes: int | None
    frame: int | None
    commands: int
    distance_remaining: float | None = None
    solved: bool = False
    sector_tries: int | None = None

    def to_dict(self) -> dict[str, str | int | float | None]:
        return {
            'subgoal_id': self.goal.subgoal_id,
            'kind': self.goal.kind,
            'reached_frame': self.frame,
            **(
                {'search': 'sector', 'tries_used': self.sector_tries}
                if self.nodes is None
                else {'nodes_used': self.nodes}
            ),
            'status': 'solved' if self.solved else 'inconclusive',
            **(
                {'commands': self.commands}
                if self.solved
                else {'best_distance': self.distance_remaining}
            ),
        }


@dataclass
class Leg:
    sector: int
    ball: str
    commands: list[str]
    labels: list[str]
    frames: int
    tries: int
    seconds: float
    found: int = 0  # frames of the way as first found
    raced: int = 0  # and as the race left it, before it was made shorter
    sure: int | None = None  # of SURE_OF plays a little off, how many still arrived


@dataclass(frozen=True, slots=True)
class ShortcutReport:
    """Outcome of probing one static shortcut proposal against the physics simulator."""

    sector: int
    kind: str
    ball: str
    launch_at: Point3
    land_at: Point3
    est_saved_cost: float
    status: str  # 'won' | 'missed_landing' | 'missed_goal' | 'slower' | 'no_anchor'
    saved_frames: int = 0
    tries: int = 0


@dataclass
class Solution:
    level: int | Path
    opening: list[str]
    legs: list[Leg] = field(default_factory=list)
    finished: bool = False
    missed: list[int] = field(default_factory=list)  # sectors no way was found through
    frame: int = 0  # the last command's
    final_state: State | None = None

    goal_results: list[GoalResult] = field(default_factory=list)
    shortcut_reports: list[ShortcutReport] = field(default_factory=list)

    def commands(self) -> list[str]:
        return self.opening + [c for leg in self.legs for c in leg.commands]

    def matches_replay(self, state: State) -> bool:
        return (
            state.frame == self.frame and state.finished == self.finished and state.deaths == 0
            and (self.final_state is None or state == self.final_state)
        )


@dataclass
class _Attempt:
    """A sector search, with any commands that brought the game to its entry."""

    seeker: Seeker
    goal: Node | None = None
    extra_goals: list[Node] = field(default_factory=list)
    approach: list[str] = field(default_factory=list)
    approach_labels: list[str] = field(default_factory=list)
    entry: Sim | None = None
    prior_tries: int = 0

    def close(self) -> None:
        self.seeker.close()
        for node in (self.goal, *self.extra_goals):
            if node is not None and node.sim is not None:
                node.sim.close()
                node.sim = None
        if self.entry is not None:
            self.entry.close()
            self.entry = None

    def take_game(self) -> Sim:
        """Hand the goal's game to the next sector before closing this attempt."""
        assert self.goal is not None and self.goal.sim is not None
        game, self.goal.sim = self.goal.sim, None
        return game

    def take_goal_game(self, node: Node) -> Sim:
        """Detach and return the live Sim owned by a specific goal node."""
        assert node.sim is not None
        game, node.sim = node.sim, None
        return game


@dataclass
class _SectorCandidate:
    """One frontier trajectory carried across sector boundaries during sector-beam DP."""

    legs: list[Leg]
    sim: Sim | None
    frame: int
    finished: bool
    final_state: State

    def close(self) -> None:
        if self.sim is not None:
            self.sim.close()
            self.sim = None


def _select_sector_frontier(
    candidates: list[_SectorCandidate],
    width: int,
    next_dir: tuple[float, float] | None = None,
    ball_rank: dict[str, tuple[int, float]] | None = None,
) -> list[_SectorCandidate]:
    """Keep up to width Pareto-diverse frontier states (fastest cumulative frame +
    highest exit velocity aligned with next_dir + distinct ball/pose), closing the rest."""
    if not candidates or width <= 0:
        for cand in candidates:
            cand.close()
        return []

    def exit_proj(cand: _SectorCandidate) -> float:
        st = cand.final_state
        if next_dir is None:
            return st.speed
        return st.velocity[0] * next_dir[0] + st.velocity[2] * next_dir[1]

    def b_key(cand: _SectorCandidate) -> tuple[int, float]:
        if not ball_rank or not cand.final_state.ball:
            return (0, 0.0)
        return ball_rank.get(cand.final_state.ball, (INF_BREAKS, math.inf))

    by_frame = sorted(candidates, key=lambda c: (b_key(c)[0], c.frame, -exit_proj(c)))
    if width == 1 or len(by_frame) <= 1:
        kept = by_frame[:1]
        for cand in by_frame[1:]:
            cand.close()
        return kept

    best_breaks = b_key(by_frame[0])[0]
    best_frame = by_frame[0].frame
    limit = best_frame + EXIT_FRAME_MARGIN
    eligible = [
        c for c in by_frame
        if c.frame <= limit or (b_key(c)[0] == best_breaks and c.final_state.ball != by_frame[0].final_state.ball and c.frame <= limit + EXIT_FRAME_MARGIN)
    ]
    kept: list[_SectorCandidate] = [eligible[0]]
    kept_ids = {id(eligible[0])}

    # Prefer distinct ball first (ordered by downstream DP value, then frame),
    # then Pareto-nondominated higher exit velocity / distinct pose.
    seen_balls = {kept[0].final_state.ball}
    by_ball = sorted(eligible[1:], key=lambda c: (b_key(c), c.frame, -exit_proj(c)))
    for cand in by_ball:
        if len(kept) >= width:
            break
        if cand.final_state.ball not in seen_balls:
            kept.append(cand)
            kept_ids.add(id(cand))
            seen_balls.add(cand.final_state.ball)

    by_vel = sorted(eligible, key=lambda c: (-exit_proj(c), c.frame))
    for cand in by_vel:
        if len(kept) >= width:
            break
        if id(cand) in kept_ids:
            continue
        cproj = exit_proj(cand)
        dominated = any(
            other.final_state.ball == cand.final_state.ball
            and other.frame <= cand.frame
            and exit_proj(other) >= cproj - 0.08
            for other in kept
        )
        if dominated:
            continue
        distinct = all(
            other.final_state.ball != cand.final_state.ball
            or abs(cproj - exit_proj(other)) >= 0.08
            for other in kept
        )
        if distinct:
            kept.append(cand)
            kept_ids.add(id(cand))

    for cand in candidates:
        if id(cand) not in kept_ids:
            cand.close()
    return kept


@dataclass(frozen=True, slots=True)
class _MechanismSearch:
    part: str
    kind: str
    ways: Ways
    actions: list[Objective]
    limit: int
    flight_doubt: float = DOUBT


class _GroundBook(Book):
    """After a mechanism moves, favour supported routes over estimated shortcuts."""

    def price(self, ball: str, kind: tuple, doubt: float = 0.0) -> float:
        cost = super().price(ball, kind, doubt)
        step = kind[2] if kind[0] == 'grade' else kind
        if step[0] == 'flight' and step[2] <= 2:
            return cost + 120.0
        if step[0] == 'roll' and step[1] in ('beam', 'narrow'):
            return cost + 10.0
        return cost


def _is_number(level: object) -> bool:
    return isinstance(level, int) and not isinstance(level, bool)


def _densify_route_anchors(
    commands_list: list[str],
    states: list[State],
    *,
    ways: Ways | None = None,
    step_dist: float = 5.0,
) -> tuple[list[tuple[Point3, str]], list[int]]:
    """Densify `(position, ball)` anchors along a replayed leg, mapping each sample to command index."""
    points: list[tuple[Point3, str]] = []
    cmd_map: list[int] = []
    if not states:
        return points, cmd_map
    for idx, cmd in enumerate(commands_list):
        s0 = states[idx]
        s1 = states[idx + 1]
        ball = s0.ball or s1.ball
        waypoints: list[tuple[float, float]] = [(s0.at[0], s0.at[2])]
        if cmd.startswith('steer '):
            parts = cmd.split(None, 3)
            if len(parts) == 4:
                for tok in parts[3].split(';'):
                    coords = tok.split(',', 2)
                    if len(coords) >= 2:
                        try:
                            wx, wz = float(coords[0]), float(coords[1])
                        except ValueError:
                            continue
                        waypoints.append((wx, wz))
        waypoints.append((s1.at[0], s1.at[2]))
        y0, y1 = s0.at[1], s1.at[1]
        seg_lens = [
            math.hypot(waypoints[k + 1][0] - waypoints[k][0], waypoints[k + 1][1] - waypoints[k][1])
            for k in range(len(waypoints) - 1)
        ]
        total_len = sum(seg_lens)
        gone = 0.0
        points.append((s0.at, ball))
        cmd_map.append(idx)
        for k, slen in enumerate(seg_lens):
            if slen <= 1e-6:
                continue
            n_sub = max(1, int(slen // step_dist))
            ax, az = waypoints[k]
            bx, bz = waypoints[k + 1]
            for m in range(1, n_sub + 1):
                if k == len(seg_lens) - 1 and m == n_sub:
                    continue
                frac = m / n_sub
                px = ax + (bx - ax) * frac
                pz = az + (bz - az) * frac
                t_all = (gone + slen * frac) / total_len if total_len > 1e-6 else 0.0
                py = y0 + (y1 - y0) * t_all
                if ways is not None:
                    sn = nearest(ways.ground, (px, py - BALL_UP, pz), 2)
                    if sn is not None:
                        sh = ways.place(sn)[1] + BALL_UP
                        if abs(sh - py) <= 10.0:
                            py = sh
                points.append(((px, py, pz), ball))
                cmd_map.append(idx)
            gone += slen
    last = states[-1]
    points.append((last.at, last.ball))
    cmd_map.append(len(commands_list))
    return points, cmd_map


class Solver:
    def __init__(
        self,
        nmo: Nmo,
        game: Path,
        level: int | Path,
        work: Path,
        log: Callable[[str], None] = print,
        book: Path | None = None,
        *,
        backend: str = 'fork',
        workers: int = 1,
        turn: int | None = None,
        at_once: int | None = None,
        pipeline: bool | None = None,
        sector_beam: int = 1,
        run_input: ResolvedRunInput | None = None,
    ) -> None:
        self.nmo, self.game, self.level, self.work, self.log = nmo, game, level, work, log
        self._run_input = run_input
        self.backend, self.workers = backend, workers
        self.turn = turn if turn is not None else (
            max(TURN, workers // 2) if workers > 8 else TURN
        )
        self.at_once = at_once if at_once is not None else (
            max(AT_ONCE, workers * 4) if workers > 8 else AT_ONCE
        )
        self.pipeline = (workers > 8) if pipeline is None else pipeline
        self.sector_beam = max(1, sector_beam)
        self.book = Book(book)
        self._ways: dict[frozenset, Ways] = {}
        self._regular_ways: dict[frozenset, Ways] = {}
        self._fitted_ways: dict[tuple[int, frozenset], Ways] = {}
        self._idle_cache: dict[tuple, tuple[set[int], dict]] = {}
        self._goal_balls_cache: dict[int, frozenset[str] | None] = {}
        self._dp_min_sector: int = 1
        self._static_guides: dict[int, Guide] = {}
        self._sector_templates: dict[tuple[int, str], list[tuple[Leg, State]]] = {}
        self._terrain_search = True
        self._pushers_at_hand = False  # push frames with the ball at hand where stone can't be had
        self._pushers_at_hand_help = False  # some on-route pusher would be pushed so
        self._aids = False  # lower stacks met before mechanisms first; turn drawbridge arms
        self._aids_help = False  # some stack or arm was used so

    @property
    def run_input(self) -> ResolvedRunInput:
        """The level being solved: an original's number, a level file or a built
        project, resolved once (a project is packed) and pinned."""
        resolved = self.__dict__.get('_run_input')
        if resolved is None:
            resolved = resolve_run_input(self.level, self.nmo, self.game)
            self._run_input = resolved
        return resolved

    @run_input.setter
    def run_input(self, value: ResolvedRunInput | None) -> None:
        self._run_input = value

    def _original(self) -> int | None:
        """The original level's number when nothing pins the input, else None.
        An original then starts straight from the game's own file, as it always
        has, with nothing packed, copied for checking or hashed."""
        if self.__dict__.get('_run_input') is None and _is_number(self.level):
            return self.level
        return None

    @property
    def path(self) -> Path:
        """The level file the guides read."""
        number = self._original()
        if number is not None:
            return self.game / '3D Entities' / 'Level' / f'Level_{number:02d}.NMO'
        return self.run_input.level_nmo

    def _start_ball(self) -> str:
        """The level's starting ball: an original's from the game's table."""
        number = self._original()
        return retail_start_ball(number) if number is not None else self.run_input.ball

    @cached_property
    def scene(self) -> list[SceneObject]:
        return scenes.load(self.path, self.nmo, hidden=True)

    @cached_property
    def parts(self) -> list[SceneObject]:
        return ground_parts(self.path, self.game, self.nmo, pushables=True)

    @cached_property
    def fans(self) -> list[FanField]:
        return fan_fields(self.path, self.game, self.nmo)

    @cached_property
    def bridge_switches(self) -> dict[str, BridgeSwitch]:
        return bridge_switches(self.path, self.nmo)

    @cached_property
    def pushers(self) -> dict[str, Pusher]:
        return pushers(self.path, self.nmo)

    @cached_property
    def stack_axes(self) -> dict[str, tuple[float, float]]:
        return stack_axes(self.path, self.nmo)

    @cached_property
    def ground(self) -> Terrain:
        return ground(self.scene, self.parts)

    @cached_property
    def trafos(self) -> dict[str, Point3]:
        return {name: at for name, at in self.ground.marks.items() if name.startswith('P_Trafo_')}

    @cached_property
    def markers(self) -> list[SemanticSubgoal]:
        try:
            objects = self.scene
        except (OSError, RuntimeError, ValueError) as exc:
            raise ValueError(
                f'no semantic subgoals derived: cannot read level markers: {exc}'
            ) from exc
        checkpoints = sorted(
            (
                obj
                for obj in objects
                if 'PC_Checkpoints' in obj.groups or obj.name.startswith('PC_TwoFlames_')
            ),
            key=lambda obj: obj.name,
        )
        ends = [
            obj
            for obj in objects
            if 'PE_Levelende' in obj.groups or obj.name.startswith('PE_Balloon_')
        ]
        if len(ends) != 1:
            raise ValueError(
                'no semantic subgoals derived: level requires a unique PE_Levelende finish marker'
            )
        return [
            SemanticSubgoal(obj.name, 'checkpoint', obj.at, sector=i, checkpoint_sector=i)
            for i, obj in enumerate(checkpoints, 1)
        ] + [SemanticSubgoal(ends[0].name, 'finish', ends[0].at, sector=len(checkpoints) + 1)]

    @cached_property
    def goals(self) -> list[str]:
        for goal in self.markers:
            self.ground.marks[goal.subgoal_id] = goal.target
        return [goal.subgoal_id for goal in self.markers]

    def loose(self, state: State) -> dict[int, SceneObject]:
        """The parts the game holds as bodies that can move, by body: a part
        is a body's when it has its name and place."""
        found = {}
        for body, (name, at) in (state.bodies or {}).items():
            near = [
                p for p in self.parts
                if name.startswith(p.name.split(':')[-1]) and math.dist(p.at, at) < SAME_PART
            ]
            if near:
                found[body] = min(near, key=lambda p: math.dist(p.at, at))
        return found

    def ways(self, state: State) -> Ways:
        """The ways of the level as a state has it: the parts the game holds
        as bodies that can move are no ground, but things in the way and
        things to ride (a part is a body's when it has its name and place)."""
        loose = list(self.loose(state).values())
        key = frozenset(p.name for p in loose)
        if key not in self._ways:
            fixed = [p for p in self.parts if p.name not in key]
            terrain, in_way, on_top = ground_with(self.scene, fixed, loose, full=self.ground)
            base_ways = getattr(self, '_static_ways', None)
            if base_ways is None and getattr(self, '_multi_sector', False):
                self._static_ways = Ways(self.ground, self.fans, self.trafos)
                base_ways = self._static_ways
            self._ways[key] = Ways(
                terrain, self.fans, self.trafos, in_way, on_top,
                [(part_kind(p.name), p.at) for p in loose],
                base_ways=base_ways,
            )
        ways = self._ways[key]
        if self._terrain_search:
            return ways
        if key not in self._regular_ways:
            self._regular_ways[key] = ways.regular()
        return self._regular_ways[key]

    def _static_guide(self, sector: int) -> Guide:
        cache = getattr(self, '_static_guides', None)
        if cache is not None and sector in cache:
            return cache[sector]
        if not hasattr(self, '_static_ways'):
            self._static_ways = Ways(self.ground, self.fans, self.trafos)
        guide = Guide(self._static_ways, self.ground.marks[self.goals[sector]])
        if cache is None:
            cache = {}
            self._static_guides = cache
        cache[sector] = guide
        return guide

    def _ball_plan(self, *, min_sector: int | None = None) -> SectorBallPlan | None:
        goals = getattr(self, 'goals', ())
        if not goals:
            return None
        raw_min = getattr(self, '_dp_min_sector', 1) if min_sector is None else min_sector
        want = max(1, min(len(goals), raw_min))
        cached = getattr(self, '_ball_plan_cache', None)
        cached_min = getattr(self, '_ball_plan_min_sector', len(goals) + 1)
        if cached is not None and cached_min <= want:
            return cached
        if not hasattr(self, '_static_ways'):
            if 'ground' not in self.__dict__ and not hasattr(self, 'game'):
                return None
            self._static_ways = Ways(self.ground, self.fans, self.trafos)
        plan = plan_level_balls(
            self._static_ways,
            self.ground.marks,
            goals,
            carryover_gap=CARRYOVER_GAP,
            join_break_slack=1,
            min_sector=want,
        )
        self._ball_plan_cache = plan
        self._ball_plan_min_sector = want
        return plan

    def _sector_goal_balls(self, sector: int) -> frozenset[str] | None:
        """Disallow arrival balls that soft-lock downstream sectors or overload PE_Balloon."""
        goals = getattr(self, 'goals', ())
        if not goals or sector < 1 or sector > len(goals):
            return None
        cache = getattr(self, '_goal_balls_cache', None)
        if cache is not None and sector in cache:
            return cache[sector]
        if sector == len(goals):
            allowed = default_finish_balls(goals)
        else:
            want = min(sector, getattr(self, '_dp_min_sector', sector))
            plan = self._ball_plan(min_sector=want)
            allowed = plan.allowed_exit_balls.get(sector) if plan is not None else None
        if cache is not None:
            cache[sector] = allowed
        return allowed

    def guide(self, sector: int, state: State, *, retry: bool = False) -> Guide:
        # Resolve DP constraints first so non-final single-sector runs build _static_ways once
        # and let self.ways(state) derive sector Ways incrementally via base_ways.
        goal_balls = self._sector_goal_balls(sector)
        ways, goal = self.ways(state), self.ground.marks[self.goals[sector - 1]]
        if goal_balls is not None:
            candidate = (
                Guide(ways, goal, flight_doubt=0.0, goal_balls=goal_balls)
                if retry else Guide(ways, goal, book=self.book, goal_balls=goal_balls)
            )
            if not state.ball or candidate.remaining(state.at, state.ball) < NOWHERE:
                return candidate
        if retry:
            # Try a fresh guide while the original search keeps its accumulated evidence.
            return Guide(ways, goal, flight_doubt=0.0)
        return Guide(ways, goal, book=self.book)

    def _needs_material_change(self, sector: int, sim: Sim) -> bool:
        """Whether the entry route uses a lighter ball to climb a sustained slope."""
        start = sim.state
        guide = self.guide(sector, self._bodies(sim))
        guide.start_from(start.at, start.ball)
        limit = GRADE_LIMITS[start.ball]
        return any(
            kind[0] == 'grade' and limit < kind[1] <= GRADE_LIMITS[ball]
            for _, _, ball, index in guide.steps(start.at, start.ball, math.inf)
            for kind in (guide.ways.kinds[index],)
        )

    def _start(self, sector: int, ball: str, *, observe_opening: Callable[[State], bool] | None = None) -> Sim | PoolSim:
        number = self._original()
        run_input = None if number is not None else self.run_input
        return Sim.start(
            self.nmo,
            self.game,
            number if run_input is None else run_input.level_nmo,
            self.work,
            sector,
            ball,
            backend=self.backend,
            workers=self.workers,
            observe_opening=observe_opening,
            run_input=run_input,
        )

    def _next_sector_dir(self, sector: int, state: State | None = None) -> tuple[float, float] | None:
        """Unit 2D entry heading of sector + 1 from sector's checkpoint, for exit-velocity scoring."""
        goals = getattr(self, 'goals', ())
        if sector >= len(goals):
            return None
        if state is not None:
            checkpoint = state.at
        else:
            cp = self.ground.marks[goals[sector - 1]]
            checkpoint = (cp[0], cp[1] + BALL_UP, cp[2])
        next_goal = self.ground.marks[goals[sector]]
        next_guide = self._static_guide(sector)
        ball = state.ball if state is not None and state.ball else self._start_ball()
        way = next_guide.ahead(checkpoint, ball, 14.0)
        if len(way) < 2:
            dx, dz = next_goal[0] - checkpoint[0], next_goal[2] - checkpoint[2]
        else:
            dx, dz = way[-1][0] - way[0][0], way[-1][2] - way[0][2]
        length = math.hypot(dx, dz)
        return (dx / length, dz / length) if length > 1e-6 else None

    def solve(
        self, tries: int = 20000, first: int = 1, last: int | None = None, on: bool = False,
        shorten: bool = True, sure: bool = True, race: bool = True, again_times: int = 1,
        seeds: int = 1, sector_beam: int | None = None,
        *, plan: GoalPlan | None = None, search_marker_sectors: bool = False,
        shortcuts: int = 0,
    ) -> Solution:
        """Seeks sectors first to last (the level's end), each with up to
        tries; stops at the first with no way found, or, with on, goes on
        with the next in a new game begun there (to try every sector: what
        it comes to is no way through the level).  A way found is raced
        against for a quicker one (race), made shorter (shorten) and played a
        little off SURE_OF times (sure); with again_times, each sector is
        sought that often, with other weights, and its quickest way kept.
        With seeds, the first attempt runs that many searches in turn (up to
        tries each) and keeps the first to arrive.  With sector_beam > 1, up
        to sector_beam Pareto-diverse checkpoint states (fastest arrival plus
        highest aligned exit velocity / distinct ball) are carried into the
        next sector to avoid local sector-boundary traps.

        An authored plan adds reach, push and event goals to the same continuous route.
        Each leg hands its winning world to the next. With search_marker_sectors the
        mechanism search can take over at a physical checkpoint or the finish.
        """
        if search_marker_sectors and (plan is None or plan.max_frames is not None):
            raise ValueError('use bounded goal search for a frame-limited plan')
        targets = [replace(g, body_id=None, event_count=None) for g in plan.goals] if plan else []
        if not plan and tries == 0:
            return Solution(self.level, [], missed=[first])
        if plan and plan.max_frames is not None and plan.max_frames < steer_from(first):
            solution = Solution(self.level, [], missed=[first])
            solution.goal_results.append(GoalResult(targets[0], 0, None, 0))
            return solution
        beam_width = max(1, self.sector_beam if sector_beam is None else sector_beam)
        ball = self._start_ball()
        if any(goal.box_name for goal in targets):
            sim = self._start(
                first, ball, observe_opening=lambda st: bind_goals(targets, st, first)
            )
        else:
            sim = self._start(first, ball)
        opening_cp = sim.state.checkpoints
        self._shortcut_reports: list[ShortcutReport] = []
        solution = Solution(self.level, list(sim.opening), frame=sim.state.frame, final_state=sim.state)
        try:
            if plan:
                bind_checkpoints(targets, sim.state, first)
                end = first + len(targets) - 1
                remaining = plan.node_budget
                terrain = TerrainPlanner(
                    lambda: self.scene,
                    load_terrain=lambda: self.__dict__['ground']
                    if 'ground' in self.__dict__
                    else ground(self.scene),
                )
            else:
                end = last or len(self.goals)
                self._multi_sector = end > first
                self._dp_min_sector = first
                if beam_width > 1:
                    # The frontier owns the opening world and all subsequent branches.
                    opening, sim = sim, None
                    return self._solve_sector_beam(
                        solution,
                        opening,
                        ball,
                        first,
                        end,
                        beam_width,
                        on=on,
                        tries=tries,
                        seeds=seeds,
                        again_times=again_times,
                        shorten=shorten,
                        sure=sure,
                        race=race,
                        shortcuts=shortcuts,
                    )
                self._terrain_search = True
                self._terrain_search = first <= end and self._needs_material_change(first, sim)
            crossed_checkpoint = False
            for index in range(first, end + 1):
                target = None
                stage_sector = index
                prev_cp = sim.state.checkpoints
                prev_frame = sim.state.frame
                if plan:
                    stage_sector = first + sim.state.checkpoints - opening_cp
                    bind_goals(targets, sim.state, stage_sector)
                    target = targets[index - first]
                if target is None or (
                    search_marker_sectors
                    and self._needs_sector_search(target, sim.state, stage_sector)
                ):
                    at_checkpoint = (
                        bool(solution.legs and solution.legs[-1].sector == index - 1)
                        if target is None
                        else crossed_checkpoint
                    )
                    if target is not None:
                        self._terrain_search = self._needs_material_change(stage_sector, sim)
                    found = (
                        None
                        if tries == 0
                        else self._find_leg(
                            stage_sector,
                            sim,
                            at_checkpoint,
                            tries=tries,
                            seeds=seeds,
                            again_times=again_times,
                            shorten=shorten,
                            sure=sure,
                            race=race,
                            shortcuts=shortcuts,
                        )
                    )
                    if target is not None:
                        if found and not subgoal_satisfied(
                            target, found[1].state, sim.state.checkpoints
                        ):
                            if found[1] is not sim:
                                found[1].close()
                            found = None
                        solution.goal_results.append(
                            GoalResult(
                                target,
                                None,
                                found[1].state.frame if found else None,
                                len(found[0].commands) if found else 0,
                                solved=found is not None,
                                sector_tries=found[0].tries if found else None,
                            )
                        )
                else:
                    found, report = self._find_goal_leg(target, sim, remaining, plan, terrain)
                    assert report.nodes is not None
                    remaining -= report.nodes
                    solution.goal_results.append(report)
                if found is None:
                    solution.missed.append(index)
                    if plan or not on or index == end:
                        break
                    held = sim.state.ball or ball
                    sim.close()
                    sim = self._start(index + 1, held)
                    continue
                leg, next_game = found
                if next_game.state.checkpoints > prev_cp:
                    crossed_checkpoint = True
                elif leg.commands or next_game.state.frame > prev_frame:
                    crossed_checkpoint = False
                if next_game is not sim:
                    sim.close()
                    sim = next_game
                solution.legs.append(leg)
                solution.finished = sim.state.finished
                solution.frame = sim.state.frame
                solution.final_state = sim.state
        finally:
            if sim is not None:
                sim.close()
        solution.shortcut_reports = list(self._shortcut_reports)
        return solution

    def _needs_sector_search(self, goal: SemanticSubgoal, state: State, sector: int) -> bool:
        if goal.kind not in ('checkpoint', 'finish') or subgoal_satisfied(
            goal, state, state.checkpoints
        ):
            return False
        target_sector = goal.checkpoint_sector if goal.kind == 'checkpoint' else len(self.goals)
        return target_sector == sector and 1 <= sector <= len(self.goals)

    def _find_goal_leg(
        self,
        target: SemanticSubgoal,
        sim: Sim | PoolSim,
        remaining: int,
        plan: GoalPlan,
        terrain: TerrainPlanner,
    ) -> tuple[tuple[Leg, Sim | PoolSim] | None, GoalResult]:
        began = time.perf_counter()
        child, state, cmds, used, distance = search_goal(
            sim,
            target,
            workers=self.workers,
            node_budget=remaining,
            max_frames=plan.max_frames if plan.max_frames is not None else sim.state.frame + 3600,
            step_frames=plan.step_frames,
            terrain_planner=terrain,
            beam_width=plan.beam_width,
        )
        report = GoalResult(
            target, used, state.frame, len(cmds), round(distance, 3), child is not None
        )
        if child is None:
            return None, report
        leg = Leg(
            target.sector,
            sim.state.ball,
            cmds,
            [],
            state.frame - sim.state.frame,
            used,
            time.perf_counter() - began,
        )
        return (leg, child), report

    def _solve_sector_beam(
        self, solution: Solution, sim: Sim, ball: str, first: int, end: int, beam_width: int, *,
        on: bool, tries: int, seeds: int, again_times: int,
        shorten: bool, sure: bool, race: bool, shortcuts: int = 0,
    ) -> Solution:
        """Carry up to beam_width Pareto-diverse exits across sector boundaries."""
        frontier: list[_SectorCandidate] = [
            _SectorCandidate([], sim, sim.state.frame, sim.state.finished, sim.state)
        ]
        next_frontier: list[_SectorCandidate] = []
        try:
            self._terrain_search = True
            self._terrain_search = first <= end and self._needs_material_change(first, sim)
            for sector in range(first, end + 1):
                is_last = (sector == end)
                keep_k = 1 if is_last else beam_width
                next_dir = None if is_last else self._next_sector_dir(sector)
                next_frontier = []
                self._sector_templates = {}
                for entry_idx, entry in enumerate(frontier):
                    assert entry.sim is not None
                    at_checkpoint = bool(entry.legs and entry.legs[-1].sector == sector - 1)
                    if len(frontier) > 1:
                        self.log(
                            f'  sector {sector} beam entry {entry_idx + 1}/{len(frontier)}: '
                            f'frame {entry.frame}, speed {entry.final_state.speed:.2f}, '
                            f'ball {entry.final_state.ball}'
                        )
                    try:
                        exits = self._find_leg_candidates(
                            sector, entry.sim, at_checkpoint, tries=tries, seeds=seeds,
                            again_times=again_times, shorten=shorten, sure=sure, race=race,
                            keep_k=keep_k, next_dir=next_dir, shortcuts=shortcuts,
                        )
                    finally:
                        entry.close()
                    if exits and entry.final_state.ball:
                        bucket = self._sector_templates.setdefault(
                            (sector, entry.final_state.ball), []
                        )
                        for leg, _ in exits:
                            if leg.commands:
                                bucket.append((leg, entry.final_state))
                        bucket.sort(key=lambda item: item[0].frames)
                        del bucket[3:]
                    for leg, next_game in exits:
                        next_frontier.append(_SectorCandidate(
                            legs=entry.legs + [leg],
                            sim=next_game,
                            frame=next_game.state.frame,
                            finished=next_game.state.finished,
                            final_state=next_game.state,
                        ))
                if not next_frontier:
                    solution.missed.append(sector)
                    if not on or is_last:
                        break
                    best_prev = min(frontier, key=lambda c: c.frame)
                    held = best_prev.final_state.ball or ball
                    prev_legs = list(best_prev.legs)
                    for cand in frontier:
                        cand.close()
                    fresh = self._start(sector + 1, held)
                    frontier = [
                        _SectorCandidate(
                            prev_legs, fresh, fresh.state.frame,
                            fresh.state.finished, fresh.state,
                        )
                    ]
                    continue
                for cand in frontier:
                    cand.close()
                total_exits = len(next_frontier)
                plan = (
                    None
                    if is_last
                    else self._ball_plan(min_sector=min(sector, getattr(self, '_dp_min_sector', sector)))
                )
                ball_rank = plan.tail_value.get(sector + 1) if plan is not None else None
                frontier = _select_sector_frontier(
                    next_frontier, keep_k, next_dir=next_dir, ball_rank=ball_rank,
                )
                next_frontier = []
                if keep_k > 1 and total_exits > 1:
                    best_f = frontier[0].frame
                    top_v = max(c.final_state.speed for c in frontier)
                    self.log(
                        f'  sector {sector} beam: kept {len(frontier)}/{total_exits} exits '
                        f'(best frame {best_f}, top speed {top_v:.2f})'
                    )
            if frontier:
                winner = min(frontier, key=lambda c: c.frame)
                solution.legs = winner.legs
                solution.finished = winner.finished
                solution.frame = winner.frame
                solution.final_state = winner.final_state
        finally:
            self._sector_templates = {}
            for cand in frontier:
                cand.close()
            for cand in next_frontier:
                cand.close()
        solution.shortcut_reports = list(getattr(self, '_shortcut_reports', ()))
        return solution

    def _prefer_regular(self, sector: int, sim: Sim) -> bool:
        """Try both terrain models when their estimates disagree substantially."""
        start = sim.state
        guide = self.guide(sector, self._bodies(sim))
        guide.start_from(start.at, start.ball)
        cost = guide.remaining(start.at, start.ball)
        if cost < REGULAR_COST_RATIO * math.dist(start.at, guide.goal):
            return False
        regular = Guide(guide.ways.regular(), guide.goal, book=self.book)
        regular.start_from(start.at, start.ball)
        return REGULAR_COST_RATIO * regular.remaining(start.at, start.ball) < cost

    def _with_terrain_fallback(
        self, sector: int, sim: Sim, at_checkpoint: bool, search: Callable[[], object],
    ):
        """Run search under the preferred terrain guidance, retrying the alternate mode if empty."""
        sim.rebase()  # the earlier sectors' states are no longer searched
        terrain_search = self._terrain_search
        preferred = terrain_search
        if terrain_search and at_checkpoint and self._prefer_regular(sector, sim):
            preferred = False
            self.log('  prefer regular terrain guidance for this sector')
        self._pushers_at_hand_help = self._aids_help = False
        try:
            # The aids lead: they lower the stacks met before a mechanism first and
            # turn the arms that drop drawbridges.  Where they found nothing to use,
            # these passes are the usual ones.
            self._aids = True
            found = self._terrain_passes(preferred, search)
            if found:
                return found
            self._aids = False
            if self._aids_help:
                # The usual passes, so a sector they solve is solved as before.
                self.log('  retry without the stack and arm aids')
                found = self._terrain_passes(preferred, search)
                if found:
                    return found
            self._terrain_search = preferred
            if self._pushers_at_hand_help:
                self._pushers_at_hand = True
                self.log('  retry pushing frames with the ball at hand')
                return search() or None
            return None
        finally:
            self._pushers_at_hand = self._aids = False
            self._terrain_search = terrain_search or self._terrain_search

    def _terrain_passes(self, preferred: bool, search: Callable[[], object]):
        """Search under the preferred terrain guidance, then the alternate."""
        for mode in (preferred, not preferred):
            self._terrain_search = mode
            if mode != preferred:
                self.log('  retry with slope and mechanism guidance' if mode else
                         '  retry with regular terrain guidance')
            found = search()
            if found:
                return found
        return None

    def _run_sector_attempt(
        self, sector: int, there: State, sim: Sim, tries: int, seeds: int, again: int,
        at_checkpoint: bool,
    ) -> _Attempt:
        if again == 0:
            return self._portfolio(sector, there, sim, tries, max(1, seeds), at_checkpoint)
        attempt = _Attempt(self._seeker(sector, there, sim, seeds + again))
        try:
            attempt.goal = attempt.seeker.seek(tries)
            return attempt
        except BaseException:
            attempt.close()
            raise

    @staticmethod
    def _race_goal(attempt: _Attempt, *, race: bool) -> Node:
        seeker, goal = attempt.seeker, attempt.goal
        assert goal is not None
        if race:
            budget = min(MAX_RACE_TRIES, max(RACE_TRIES, seeker.tries * 3 // 2))
            for _ in range(RACES):
                before = goal.state.frame
                attempt.goal = goal = seeker.race(goal, budget)
                if before - goal.state.frame < RACE_GAIN:
                    break
        return goal

    def _transplant_leg_candidates(
        self, sector: int, sim: Sim, templates: list[tuple[Leg, State]], *,
        keep_k: int, next_dir: tuple[float, float] | None, sure: bool,
    ) -> list[tuple[Leg, Sim]]:
        """Replay a sibling beam entry's solved route via fast pool probes before searching anew."""
        if not isinstance(sim, PoolSim):
            return []
        began = time.time()
        start = sim.state
        goal_balls = None if sector >= len(self.goals) else self._sector_goal_balls(sector)

        def arrived_ok(st: State) -> bool:
            if st.deaths != start.deaths:
                return False
            if st.finished:
                return True
            if st.checkpoints > start.checkpoints:
                return goal_balls is None or not st.ball or st.ball in goal_balls
            return False

        cp = self.ground.marks[self.goals[sector - 2]] if sector >= 2 else None
        brake_cmd = f'steer {STOP} 0 {cp[0]:g},{cp[2]:g}' if cp is not None else None
        variants: list[tuple[list[str], list[str], Leg]] = []
        seen_cmds: set[tuple[str, ...]] = set()

        def add_variant(cmds: list[str], lbls: list[str], tpl: Leg) -> None:
            if not cmds:
                return
            key = tuple(cmds)
            if key in seen_cmds:
                return
            seen_cmds.add(key)
            variants.append((cmds, lbls, tpl))

        for tpl_leg, _ in templates:
            cmds = list(tpl_leg.commands)
            lbls = list(tpl_leg.labels)
            add_variant(cmds, lbls, tpl_leg)
            if brake_cmd is not None and lbls:
                if lbls[0] == 'wait for sector':
                    rest_idx = 0
                    while rest_idx < len(lbls) and lbls[rest_idx] == 'wait for sector':
                        rest_idx += 1
                    add_variant(
                        [brake_cmd, *cmds],
                        ['settle at checkpoint', *lbls],
                        tpl_leg,
                    )
                    if rest_idx < len(cmds):
                        add_variant(
                            [brake_cmd, f'step {SWAP} 0', *cmds[rest_idx:]],
                            ['settle at checkpoint', 'wait for sector', *lbls[rest_idx:]],
                            tpl_leg,
                        )
                elif lbls[0] != 'settle at checkpoint':
                    add_variant(
                        [brake_cmd, *cmds],
                        ['settle at checkpoint', *lbls],
                        tpl_leg,
                    )

        if not variants:
            return []

        probe_reqs: list[tuple[Sim, list[str]]] = []
        probe_map: list[tuple[int, bool]] = []
        for idx, (cmds, _, _) in enumerate(variants):
            probe_reqs.append((sim, cmds))
            probe_map.append((idx, True))
            if len(cmds) > 1:
                probe_reqs.append((sim, cmds[:-1]))
                probe_map.append((idx, False))
        try:
            states = sim.pool.probe_commands_many(probe_reqs)
        except (RuntimeError, OSError, ValueError):
            return []

        full_st: dict[int, State] = {}
        prev_st: dict[int, State] = {}
        for (idx, is_full), st in zip(probe_map, states):
            if is_full:
                full_st[idx] = st
            else:
                prev_st[idx] = st

        winners: list[tuple[int, list[str], list[str], Leg, State]] = []
        for idx, (cmds, lbls, tpl_leg) in enumerate(variants):
            st_end = full_st.get(idx)
            if st_end is None or not arrived_ok(st_end):
                continue
            st_prev = prev_st.get(idx)
            if st_prev is not None and arrived_ok(st_prev):
                lo, hi = 1, len(cmds) - 1
                best_k, best_st = hi, st_prev
                while lo < hi:
                    mid = (lo + hi) // 2
                    try:
                        mid_st = sim.pool.probe_commands_many([(sim, cmds[:mid])])[0]
                    except (RuntimeError, OSError, ValueError):
                        best_k = -1
                        break
                    if arrived_ok(mid_st):
                        best_k, best_st = mid, mid_st
                        hi = mid
                    else:
                        lo = mid + 1
                if best_k <= 0:
                    continue
                winners.append((best_st.frame, cmds[:best_k], lbls[:best_k], tpl_leg, best_st))
            else:
                winners.append((st_end.frame, cmds, lbls, tpl_leg, st_end))

        if not winners:
            return []

        # Pick up to keep_k diverse winning replays (fastest + highest aligned exit velocity).
        def proj(st: State) -> float:
            if next_dir is None:
                return st.speed
            return st.velocity[0] * next_dir[0] + st.velocity[2] * next_dir[1]

        winners.sort(key=lambda item: (item[0], -proj(item[4])))
        chosen = [winners[0]]
        if keep_k > 1 and len(winners) > 1:
            for cand in sorted(winners[1:], key=lambda item: (-proj(item[4]), item[0])):
                if len(chosen) >= keep_k:
                    break
                if all(
                    cand[1] != other[1]
                    and (
                        abs(proj(cand[4]) - proj(other[4])) >= 0.06
                        or abs(cand[0] - other[0]) >= 8
                    )
                    for other in chosen
                ):
                    chosen.append(cand)

        results: list[tuple[Leg, Sim]] = []
        try:
            for _, win_cmds, win_lbls, _, _ in chosen:
                child = sim.fork()
                try:
                    child.run_many(win_cmds)
                    if not arrived_ok(child.state):
                        child.close()
                        continue
                except BaseException:
                    child.close()
                    raise
                frames = child.state.frame - start.frame
                sure_score = None
                if sure and len(results) == 0 and win_cmds:
                    chance = random.Random(1)
                    offs = []
                    for _ in range(SURE_OF):
                        off = list(win_cmds)
                        for at in sorted(
                            chance.sample(range(len(off)), min(3, len(off))), reverse=True
                        ):
                            off.insert(at, f'step {chance.randint(1, 3)} 0')
                        offs.append(off)
                    try:
                        sure_states = sim.pool.probe_commands_many([(sim, o) for o in offs])
                        sure_score = sum(arrived_ok(st) for st in sure_states)
                    except (RuntimeError, OSError, ValueError):
                        sure_score = None
                elapsed = time.time() - began
                leg = Leg(
                    sector, start.ball, win_cmds, win_lbls,
                    frames, 0, elapsed, frames, frames, sure_score,
                )
                results.append((leg, child))
        except BaseException:
            for _, child in results:
                child.close()
            raise
        if results:
            best_leg = results[0][0]
            self.log(
                f'  transplanted route: {best_leg.frames} frames in {len(best_leg.labels)} steps; '
                f'0 tries, {best_leg.seconds:.2f} s'
                + (f' ({len(results)} exits)' if len(results) > 1 else '')
                + (f'; sure {best_leg.sure} of {SURE_OF}' if best_leg.sure is not None else '')
            )
        return results

    def _find_leg_candidates(
        self, sector: int, sim: Sim, at_checkpoint: bool, *,
        tries: int, seeds: int, again_times: int, shorten: bool, sure: bool, race: bool,
        keep_k: int = 1, next_dir: tuple[float, float] | None = None, shortcuts: int = 0,
    ) -> list[tuple[Leg, Sim]]:
        """Choose up to keep_k Pareto-diverse exits through one sector."""
        templates = getattr(self, '_sector_templates', None)
        if at_checkpoint and templates and sim.state.ball:
            matched = [
                item for item in templates.get((sector, sim.state.ball), ())
                if abs(sim.state.speed - item[1].speed) < 0.20
            ]
            if matched:
                transplanted = self._transplant_leg_candidates(
                    sector, sim, matched, keep_k=keep_k, next_dir=next_dir,
                    sure=sure and keep_k == 1,
                )
                if transplanted:
                    return transplanted
        if keep_k <= 1:
            found = self._find_leg(
                sector, sim, at_checkpoint, tries=tries, seeds=seeds,
                again_times=again_times, shorten=shorten, sure=sure, race=race,
                shortcuts=shortcuts,
            )
            return [found] if found is not None else []
        res = self._with_terrain_fallback(
            sector, sim, at_checkpoint,
            lambda: self._search_leg_many(
                sector, sim, at_checkpoint, tries=tries, seeds=seeds,
                again_times=again_times, shorten=shorten, sure=sure, race=race,
                keep_k=keep_k, next_dir=next_dir,
            ),
        )
        if res and shortcuts > 0:
            better = self._try_shortcuts(
                sector, sim, res[0][0], limit=shortcuts, shorten=shorten, sure=sure,
            )
            if better is not None:
                cands = [
                    _SectorCandidate([lg], gm, gm.state.frame, gm.state.finished, gm.state)
                    for lg, gm in (better, *res)
                ]
                kept = _select_sector_frontier(cands, keep_k, next_dir=next_dir)
                out: list[tuple[Leg, Sim]] = []
                for cand in kept:
                    assert cand.sim is not None
                    out.append((cand.legs[0], cand.sim))
                    cand.sim = None
                return out
        return res or []

    def _search_leg_many(
        self, sector: int, sim: Sim, at_checkpoint: bool, *,
        tries: int, seeds: int, again_times: int, shorten: bool, sure: bool, race: bool,
        keep_k: int, next_dir: tuple[float, float] | None = None,
    ) -> list[tuple[Leg, Sim]]:
        """Search and optimize a sector, returning up to keep_k Pareto-diverse exits."""
        began = time.time()
        there = self._bodies(sim)
        collected: list[_SectorCandidate] = []
        failure: Seeker | None = None
        try:
            for again in range(max(1, again_times)):
                attempt = self._run_sector_attempt(
                    sector, there, sim, tries, seeds, again, at_checkpoint,
                )
                try:
                    self.book.save()
                    if attempt.goal is None:
                        if failure is None:
                            failure = attempt.seeker
                        continue
                    attempt.seeker.goal_pool = keep_k
                    exits = self._make_legs(
                        sector, sim.state, attempt, race=race, shorten=shorten,
                        keep_k=keep_k, next_dir=next_dir,
                    )
                    best_leg, best_node = exits[0]
                    if sure:
                        best_leg.sure = attempt.seeker.sure(best_node, SURE_OF)
                    best_leg.seconds = time.time() - began
                    self.log(
                        f'  try {again + 1}: {best_leg.frames} frames '
                        f'(found: {best_leg.found}, raced: {best_leg.raced}, '
                        f'{len(exits)} exits); {best_leg.tries} tries'
                    )
                    for leg_i, node_i in exits:
                        leg_i.seconds = time.time() - began
                        game_i = attempt.take_goal_game(node_i)
                        collected.append(_SectorCandidate(
                            legs=[leg_i],
                            sim=game_i,
                            frame=game_i.state.frame,
                            finished=game_i.state.finished,
                            final_state=game_i.state,
                        ))
                finally:
                    attempt.close()
            if not collected:
                assert failure is not None
                self._report_failure(failure, sector=sector)
                return []
            kept = _select_sector_frontier(collected, keep_k, next_dir=next_dir)
            collected = []
            results: list[tuple[Leg, Sim]] = []
            for cand in kept:
                assert cand.sim is not None
                results.append((cand.legs[0], cand.sim))
                cand.sim = None
            return results
        finally:
            for cand in collected:
                cand.close()

    def _make_legs(
        self, sector: int, start: State, attempt: _Attempt, *,
        race: bool, shorten: bool, keep_k: int, next_dir: tuple[float, float] | None = None,
    ) -> list[tuple[Leg, Node]]:
        seeker, goal = attempt.seeker, attempt.goal
        assert goal is not None
        found = goal.state.frame - start.frame
        goal = self._race_goal(attempt, race=race)
        raced = goal.state.frame - start.frame
        selected = seeker.select_exits(keep_k, next_dir=next_dir)
        if not selected:
            selected = [goal]
        elif all(n is not goal for n in selected):
            selected.insert(0, goal)
            selected = selected[:keep_k]
        if shorten:
            keep_nodes = set(selected)
            seeker.close(keep=goal, keep_set=keep_nodes)
            shortened_list: list[Node] = []
            try:
                for node in selected:
                    shorter = seeker.shorten(node)
                    if shorter.state.frame < node.state.frame:
                        if node.sim is not None:
                            node.sim.close()
                            node.sim = None
                        shortened_list.append(shorter)
                    else:
                        if shorter is not node and shorter.sim is not None:
                            shorter.sim.close()
                            shorter.sim = None
                        shortened_list.append(node)
            except BaseException:
                for item in (*shortened_list, *selected):
                    if item.sim is not None:
                        item.sim.close()
                        item.sim = None
                raise
            selected = shortened_list
        else:
            seeker.close(keep=selected[0], keep_set=set(selected))
        selected.sort(key=lambda n: n.state.frame)
        attempt.goal = selected[0]
        attempt.extra_goals = selected[1:]
        out: list[tuple[Leg, Node]] = []
        for node in selected:
            leg = Leg(
                sector, start.ball, attempt.approach + commands(node),
                attempt.approach_labels + labels(node),
                node.state.frame - start.frame, attempt.prior_tries + seeker.tries,
                0.0, found, raced,
            )
            out.append((leg, node))
        return out

    def _find_leg(
        self, sector: int, sim: Sim, at_checkpoint: bool, *,
        tries: int, seeds: int, again_times: int, shorten: bool, sure: bool, race: bool,
        shortcuts: int = 0,
    ) -> tuple[Leg, Sim] | None:
        """Choose a way through one sector and return the game at its goal."""
        found = self._with_terrain_fallback(
            sector, sim, at_checkpoint,
            lambda: self._search_leg(
                sector, sim, at_checkpoint, tries=tries, seeds=seeds,
                again_times=again_times, shorten=shorten, sure=sure, race=race,
            ),
        )
        if found is not None and shortcuts > 0:
            better = self._try_shortcuts(
                sector, sim, found[0], limit=shortcuts, shorten=shorten, sure=sure,
            )
            if better is not None:
                found[1].close()
                return better
        return found

    def _try_shortcuts(
        self,
        sector: int,
        sim: Sim,
        incumbent_leg: Leg,
        *,
        limit: int,
        probe_budget: int = SHORTCUT_PROBE_TRIES,
        shorten: bool = True,
        sure: bool = True,
    ) -> tuple[Leg, Sim] | None:
        """Probe top-`limit` static shortcut proposals from `incumbent_leg` using bounded searches."""
        if limit <= 0 or not incumbent_leg.commands:
            return None
        began = time.time()
        start = sim.state
        there = self._bodies(sim)
        ways = self.ways(there)
        goal_at = self.ground.marks[self.goals[sector - 1]]
        goal_balls = self._sector_goal_balls(sector)
        base_guide = Guide(ways, goal_at, book=self.book, goal_balls=goal_balls)
        reports = getattr(self, '_shortcut_reports', None)
        if reports is None:
            reports = []
            self._shortcut_reports = reports

        # 1) Replay incumbent commands once to capture command-boundary states.
        walk_states: list[State] = [start]
        walk = sim.fork()
        try:
            for cmd in incumbent_leg.commands:
                walk_states.append(walk.run(cmd))
        finally:
            walk.close()

        route_pts, sample_to_cmd = _densify_route_anchors(
            incumbent_leg.commands, walk_states, ways=ways,
        )
        proposals = propose_shortcuts(ways, base_guide, route_pts, limit=limit)
        if not proposals:
            return None

        def arrived_ok(st: State) -> bool:
            if st.deaths != start.deaths:
                return False
            if st.finished:
                return goal_balls is None or not st.ball or st.ball in goal_balls
            if st.checkpoints > start.checkpoints:
                return goal_balls is None or not st.ball or st.ball in goal_balls
            return False

        best_frames = incumbent_leg.frames
        winner: tuple[Leg, Sim] | None = None
        try:
            for prop in proposals:
                s_idx = min(max(0, prop.route_step_index), len(sample_to_cmd) - 1)
                cmd_idx = max(0, min(sample_to_cmd[s_idx], len(incumbent_leg.commands) - 1))
                prefix_cmds = incumbent_leg.commands[:cmd_idx]
                prefix_lbls = incumbent_leg.labels[:cmd_idx]
                branch = sim.fork()
                s1: Seeker | None = None
                land_sim: Sim | None = None
                s2: Seeker | None = None
                try:
                    if prefix_cmds:
                        branch.run_many(prefix_cmds)
                    if (
                        branch.state.deaths != start.deaths
                        or branch.state.checkpoints != start.checkpoints
                        or branch.state.finished
                        or not branch.state.ball
                    ):
                        reports.append(ShortcutReport(
                            sector, prop.kind, prop.ball, prop.launch_at, prop.land_at,
                            prop.est_saved_cost, 'no_anchor',
                        ))
                        continue
                    land_guide = Guide(ways, prop.land_at, flight_doubt=0.0)
                    obj = ReachFloor(
                        f'shortcut:{prop.kind}', prop.land_at, None, radius=6.0,
                    )
                    s1 = self._seeker(sector, there, branch, 0, guide=land_guide, objective=obj)
                    hit = s1.seek(probe_budget)
                    t1 = s1.tries
                    if hit is None:
                        reports.append(ShortcutReport(
                            sector, prop.kind, prop.ball, prop.launch_at, prop.land_at,
                            prop.est_saved_cost, 'missed_landing', tries=t1,
                        ))
                        continue
                    mid_cmds = commands(hit)
                    mid_lbls = labels(hit)
                    land_sim = s1.sim_of(hit).fork()
                    s1.close()
                    s1 = None

                    direct_done = arrived_ok(land_sim.state)
                    if direct_done:
                        tail_cmds: list[str] = []
                        tail_lbls: list[str] = []
                        t2 = 0
                        end_sim = land_sim
                        land_sim = None
                    else:
                        so_far = land_sim.state.frame - start.frame
                        if so_far >= best_frames - MIN_SHORTCUT_GAIN_FRAMES:
                            reports.append(ShortcutReport(
                                sector, prop.kind, prop.ball, prop.launch_at, prop.land_at,
                                prop.est_saved_cost, 'slower',
                                saved_frames=incumbent_leg.frames - so_far, tries=t1,
                            ))
                            continue
                        fin_guide = Guide(
                            ways, goal_at, flight_doubt=0.0, goal_balls=goal_balls,
                        )
                        s2 = self._seeker(sector, there, land_sim, 0, guide=fin_guide)
                        done = s2.seek(max(probe_budget * 3, 1800))
                        t2 = s2.tries
                        if done is None or not arrived_ok(done.state):
                            reports.append(ShortcutReport(
                                sector, prop.kind, prop.ball, prop.launch_at, prop.land_at,
                                prop.est_saved_cost, 'missed_goal', tries=t1 + t2,
                            ))
                            continue
                        if shorten:
                            s2.close(keep=done)
                            shorter = s2.shorten(done)
                            if shorter is not done:
                                if done.sim is not None:
                                    done.sim.close()
                                    done.sim = None
                                done = shorter
                        tail_cmds = commands(done)
                        tail_lbls = labels(done)
                        end_sim = done.sim
                        done.sim = None
                        if end_sim is None:
                            end_sim = s2.sim_of(done).fork()

                    try:
                        new_frames = end_sim.state.frame - start.frame
                        saved = incumbent_leg.frames - new_frames
                        if not arrived_ok(end_sim.state) or new_frames > best_frames - MIN_SHORTCUT_GAIN_FRAMES:
                            reports.append(ShortcutReport(
                                sector, prop.kind, prop.ball, prop.launch_at, prop.land_at,
                                prop.est_saved_cost, 'slower', saved_frames=saved, tries=t1 + t2,
                            ))
                            end_sim.close()
                            continue
                        full_cmds = prefix_cmds + mid_cmds + tail_cmds
                        full_lbls = prefix_lbls + mid_lbls + tail_lbls
                        sure_score: int | None = None
                        if sure and full_cmds and isinstance(sim, PoolSim):
                            chance = random.Random(1)
                            offs = []
                            for _ in range(SURE_OF):
                                off = list(full_cmds)
                                for at_i in sorted(
                                    chance.sample(range(len(off)), min(3, len(off))), reverse=True
                                ):
                                    off.insert(at_i, f'step {chance.randint(1, 3)} 0')
                                offs.append(off)
                            try:
                                sure_states = sim.pool.probe_commands_many([(sim, o) for o in offs])
                                sure_score = sum(arrived_ok(st) for st in sure_states)
                            except (RuntimeError, OSError, ValueError):
                                sure_score = None
                        new_leg = Leg(
                            sector, start.ball, full_cmds, full_lbls,
                            new_frames, incumbent_leg.tries + t1 + t2,
                            incumbent_leg.seconds + (time.time() - began),
                            incumbent_leg.found, new_frames, sure_score,
                        )
                        if winner is not None:
                            winner[1].close()
                        winner = (new_leg, end_sim)
                        best_frames = new_frames
                        reports.append(ShortcutReport(
                            sector, prop.kind, prop.ball, prop.launch_at, prop.land_at,
                            prop.est_saved_cost, 'won', saved_frames=saved, tries=t1 + t2,
                        ))
                        self.log(
                            f'  shortcut won [{prop.kind}]: {new_frames} frames '
                            f'(saved {saved}f, est {prop.est_saved_cost:.0f}, {t1 + t2} tries)'
                            + (f'; sure {sure_score} of {SURE_OF}' if sure_score is not None else '')
                        )
                    except BaseException:
                        if winner is None or winner[1] is not end_sim:
                            end_sim.close()
                        raise
                finally:
                    if s2 is not None:
                        s2.close()
                    if land_sim is not None:
                        land_sim.close()
                    if s1 is not None:
                        s1.close()
                    branch.close()
        except BaseException:
            if winner is not None:
                winner[1].close()
            raise
        return winner

    def _search_leg(
        self, sector: int, sim: Sim, at_checkpoint: bool, *,
        tries: int, seeds: int, again_times: int, shorten: bool, sure: bool, race: bool,
    ) -> tuple[Leg, Sim] | None:
        """Search and optimize a sector with the current terrain guidance."""
        began = time.time()
        there = self._bodies(sim)
        best: tuple[_Attempt, Leg] | None = None
        failure: Seeker | None = None
        try:
            for again in range(max(1, again_times)):
                attempt = self._run_sector_attempt(
                    sector, there, sim, tries, seeds, again, at_checkpoint,
                )
                try:
                    self.book.save()
                    if attempt.goal is None:
                        if failure is None:
                            failure = attempt.seeker
                        continue
                    leg = self._make_leg(
                        sector, sim.state, attempt, race=race, shorten=shorten,
                    )
                    self.log(
                        f'  try {again + 1}: {leg.frames} frames '
                        f'(found: {leg.found}, raced: {leg.raced}); {leg.tries} tries'
                    )
                    if best is None or leg.frames < best[1].frames:
                        if best is not None:
                            best[0].close()
                        best = attempt, leg
                finally:
                    if best is None or attempt is not best[0]:
                        attempt.close()
            if best is None:
                assert failure is not None
                self._report_failure(failure, sector=sector)
                return None
            attempt, leg = best
            if sure:
                assert attempt.goal is not None
                leg.sure = attempt.seeker.sure(attempt.goal, SURE_OF)
            leg.seconds = time.time() - began
            self.log(
                f'  {leg.frames} frames (found: {leg.found}, raced: {leg.raced}) in '
                f'{len(leg.labels)} steps; '
                f'{leg.tries} tries, {leg.seconds:.1f} s'
                + (f'; sure {leg.sure} of {SURE_OF}' if leg.sure is not None else '')
            )
            return leg, attempt.take_game()
        finally:
            if best is not None:
                best[0].close()

    def _make_leg(
        self, sector: int, start: State, attempt: _Attempt, *, race: bool, shorten: bool,
    ) -> Leg:
        seeker, goal = attempt.seeker, attempt.goal
        assert goal is not None
        found = goal.state.frame - start.frame
        goal = self._race_goal(attempt, race=race)
        raced = goal.state.frame - start.frame
        if shorten:
            seeker.close()
            shorter = seeker.shorten(goal)
            if goal.sim is not None:
                goal.sim.close()
                goal.sim = None
            attempt.goal = goal = shorter
        return Leg(
            sector, start.ball, attempt.approach + commands(goal),
            attempt.approach_labels + labels(goal),
            goal.state.frame - start.frame, attempt.prior_tries + seeker.tries, 0.0, found, raced,
        )

    def _report_failure(self, seeker: Seeker, *, sector: int | None = None) -> None:
        nearest = sorted(seeker.nodes.values(), key=lambda node: node.left)
        near, guide = nearest[0], seeker.guide
        x, y, z = near.state.at
        ahead = []
        for _, _, _, kind in guide.steps(near.state.at, near.state.ball, 40.0):
            if guide.ways.kinds[kind] not in ahead[-1:]:
                ahead.append(guide.ways.kinds[kind])
        self.log(
            f'  no way in {seeker.tries} tries: nearest {near.left:.0f} left at '
            f'({x:.0f}, {y:.0f}, {z:.0f}) as {near.state.ball}, before '
            + ' '.join('/'.join(str(p) for p in kind) for kind in ahead[:5])
        )
        if near.state.ball and hasattr(guide, 'ways'):
            rid, rsize, nxt_brk = describe_next_break(guide, near.state.at, near.state.ball)
            parts_diag: list[str] = []
            if rid is not None:
                parts_diag.append(f'region {rid} ({rsize} cells)')
            if nxt_brk is not None:
                near_str = f', near {list(nxt_brk.near_parts)}' if nxt_brk.near_parts else ''
                parts_diag.append(
                    f'next break {nxt_brk.src_region}->{nxt_brk.dst_region} '
                    f'(gap {nxt_brk.horiz_gap:.1f}, dy {nxt_brk.delta_y:+.1f}{near_str})'
                )
            if sector is not None:
                allowed = self._sector_goal_balls(sector)
                if allowed is not None:
                    parts_diag.append(f'dp exit balls {sorted(allowed)}')
            if parts_diag:
                self.log('  diag: ' + '; '.join(parts_diag))
        for ball in sorted({node.state.ball for node in nearest}):
            for node in [n for n in nearest if n.state.ball == ball][:2]:
                x, y, z = node.state.at
                marks = [
                    name for name, place in self.ground.marks.items()
                    if math.dist(place, node.state.at) < 8.0
                ]
                self.log(
                    f'    {node.left:.0f} left at ({x:.0f}, {y:.0f}, {z:.0f}) as '
                    f'{ball or "none"}, speed {node.state.speed:.2f}, by "{node.label}", '
                    f'turns {node.rounds}: {node.came}; near {marks}'
                )

    def _idle_motion(
        self, sector: int, there: State, sim: Sim,
    ) -> tuple[set[int], dict]:
        """Cache idle-body and oscillator probes across seekers sharing a start state."""
        key = (sector, sim.state.frame, frozenset((there.bodies or {}).keys()))
        cached = self._idle_cache.get(key)
        if cached is None:
            probe = Seeker.__new__(Seeker)
            probe.root_sim = sim
            probe.began = dict(there.bodies or sim.state.bodies or {})
            probe.began_turns = dict(
                getattr(there, 'turns', None) or getattr(sim.state, 'turns', None) or {}
            )
            restless = probe._restless()
            cached = (restless, dict(probe.oscillators))
            self._idle_cache[key] = cached
        return cached

    def prepare_sector_seeker(self, sector: int, sim: Sim, seed_index: int = 0) -> Seeker:
        """Public sector-seeker factory for search and pool-determinism verification."""
        self._terrain_search = self._needs_material_change(sector, sim)
        return self._seeker(sector, self._bodies(sim), sim, seed_index)

    def _seeker(
        self, sector: int, there: State, sim: Sim, n: int, *,
        retry: bool = False, guide: Guide | None = None,
        objective: Objective | None = None,
    ) -> Seeker:
        """The n-th search of a sector (from 0), each with a seed and weights of its own."""
        # Every state of the search descends from sim; the native pool encodes its
        # checkpoints against it and rebuilds missing ones from there.
        sim.rebase()
        parts = self.loose(there)
        restless, oscillators = self._idle_motion(sector, there, sim)
        return Seeker(
            guide or self.guide(sector, there, retry=retry), sim, self.log,
            bodies=there.bodies, seed=n + 1,
            greed=GREEDS[n % len(GREEDS)], turns=there.turns, parts=parts,
            switches={body: self.bridge_switches[part.name] for body, part in parts.items()
                      if part.name in self.bridge_switches},
            pushers={body: self.pushers[part.name] for body, part in parts.items()
                     if part.name in self.pushers},
            objective=objective,
            restless=restless,
            oscillators=oscillators,
            turn=self.turn,
            at_once=self.at_once,
            pipeline=self.pipeline,
            ways_cache=self._fitted_ways,
        )

    def _direct_route_possible(self, sector: int, there: State, start: State) -> bool:
        """Whether a mechanism-free route (including legal flights) reaches the goal."""
        guide = self.guide(sector, there, retry=True)
        guide.start_from(start.at, start.ball)
        steps = guide.steps(start.at, start.ball, math.inf)
        if not steps or guide.remaining(start.at, start.ball) >= NOWHERE:
            return False
        for _, _, _, kind_idx in steps:
            kind = guide.ways.kinds[kind_idx]
            name = kind[2][0] if kind[0] == 'grade' else kind[0]
            if name in ('push', 'ride', 'blocked launch', 'blocked lift', 'unknown'):
                return False
        return True

    @staticmethod
    def _fit_pusher(slide: SlidePusher, ways: Ways) -> SlidePusher:
        """Choose the longest supported run-up behind a pusher so short slots do not drop off cliffs."""
        dx, dz = slide.pusher.axis
        y = slide.start[1] - 1.1

        def supported(along: float, across: float) -> bool:
            p = slide._on_axis(-along, grid=0.5)
            pt = (p.x - across * dz, y, p.z + across * dx)
            node = nearest(ways.ground, pt, 2)
            return node is not None and math.dist(ways.place(node), pt) <= 1.5

        for offsets in ((0.0, -1.5, 1.5), (0.0,)):
            for back in (14.0, 12.0, 10.5, 9.0, 7.5):
                if all(supported(along, across) for along in (back, back + 1.5) for across in offsets):
                    return slide if back == slide.run_back else replace(slide, run_back=back)
        return slide

    @staticmethod
    def _pusher_ball(
        slide: SlidePusher, ways: Ways, start: State, goal: Point3,
    ) -> SlidePusher:
        """A stone pushes a frame furthest, so it does so where the sector has
        one to give.  Where becoming stone means passing the sector's goal first
        (a stone transformer beyond its checkpoint), or there is none at all,
        the ball the player has pushes it."""
        if not start.ball or start.ball == slide.ball:
            return slide
        guide = Guide(ways, slide.approach, goal_ball=slide.ball)
        guide.start_from(start.at, start.ball)
        if guide.remaining(start.at, start.ball) < NOWHERE and not any(
            math.hypot(at[0] - goal[0], at[2] - goal[2]) < GOAL_REACH
            and abs(at[1] - goal[1]) < GOAL_REACH
            for _, node, _, _ in guide.steps(start.at, start.ball, math.inf)
            for at in (guide.place(node),)
        ):
            return slide
        return replace(slide, ball=None)

    @staticmethod
    def _mechanism_module(objective: PressSwitch | SlidePusher | DropBridge) -> str:
        if isinstance(objective, PressSwitch):
            part = objective.switch.part
        elif isinstance(objective, (DropBridge, RaiseLift)):
            part = objective.part
        else:
            part = objective.pusher.part
        return part.split(':', 1)[0]

    @staticmethod
    def _lifts(there: State, loose: dict[int, SceneObject], ways: Ways) -> list[RaiseLift]:
        """The lifts (P_Modul_03) whose walls still stand round their floor:
        the ball rolls out toward each wall from the floor's middle, and comes
        in through the gate from the road before it."""
        bodies = there.bodies or {}
        modules: dict[str, dict[str, tuple[int, Point3]]] = {}
        for body, part in loose.items():
            if body in bodies and part.name.startswith('P_Modul_03'):
                module, _, piece = part.name.partition(':')
                modules.setdefault(module, {})[piece] = (body, bodies[body][1])
        lifts = []
        for module, pieces in sorted(modules.items()):
            floor = next((v for k, v in pieces.items() if k.endswith('_Floor')), None)
            gate = next((v[1] for k, v in pieces.items() if k.endswith('_Gate')), None)
            walls = [v[1] for k, v in sorted(pieces.items()) if '_Wall' in k]
            if floor is None or gate is None or not walls:
                continue
            body, (cx, cy, cz) = floor

            def out(at: Point3, far: float) -> tuple[float, float]:
                dx, dz = at[0] - cx, at[2] - cz
                length = math.hypot(dx, dz) or 1.0
                return cx + far * dx / length, cz + far * dz / length

            gx, gz = out(gate, LIFT_GATE_OUT)
            node = nearest(ways.ground, (gx, cy, gz), 3)
            if node is None:
                continue
            entry = ways.place(node)
            if math.hypot(entry[0] - gx, entry[2] - gz) > 3.5:
                continue
            lifts.append(RaiseLift(
                f'{module}:P_Modul_03_Floor', body, (cx, cy, cz),
                tuple(out(wall, LIFT_WALL_OUT) for wall in walls), entry,
            ))
        return lifts

    @staticmethod
    def _arm_paddle(hinge: Point3, ways: Ways, loose: dict[int, SceneObject]) -> Point3 | None:
        """The far paddle of a rotating arm (P_Modul_17) whose near end reaches
        over this drawbridge, on the floor of the road beneath it."""
        for part in loose.values():
            if part_kind(part.name) != 'Modul17_Dreharme':
                continue
            pts = [p for t in part.triangles for p in t.points]
            if not pts:
                continue

            def across(p: Point3) -> float:
                return math.hypot(p[0] - hinge[0], p[2] - hinge[2])

            if across(min(pts, key=across)) > ARM_REACH:
                continue
            far = max(pts, key=across)
            node = nearest(ways.ground, (far[0], min(p[1] for p in pts) - 1.0, far[2]), 3)
            if node is None:
                continue
            at = ways.place(node)
            if math.hypot(at[0] - far[0], at[2] - far[2]) > 3.5:
                continue
            return far[0], at[1], far[2]
        return None

    def _drop_bridges(
        self, there: State, start: State, loose: dict[int, SceneObject], ways: Ways,
    ) -> list[DropBridge]:
        """Collect standing P_Modul_25 drawbridges reachable by Stone or Wood."""
        bridges: list[DropBridge] = []
        turns = there.turns or {}
        for body, part in loose.items():
            if part_kind(part.name) != 'P_Modul_25_Bridge':
                continue
            axes = turns.get(body)
            if axes is None or abs(axes[1]) < 0.8:
                continue
            dx, dz = -axes[3], -axes[5]
            length = math.hypot(dx, dz)
            if length < 0.5:
                continue
            dx, dz = dx / length, dz / length
            pts = [p for t in part.triangles for p in t.points]
            if not pts:
                continue
            hinge = (
                (min(p[0] for p in pts) + max(p[0] for p in pts)) / 2.0,
                min(p[1] for p in pts),
                (min(p[2] for p in pts) + max(p[2] for p in pts)) / 2.0,
            )
            probe = DropBridge(part.name, body, hinge, (dx, dz))
            paddle = self._arm_paddle(hinge, ways, loose)
            if paddle is not None:
                # The aids turn the arm rather than push the plank.
                self._aids_help = True
                if self._aids:
                    probe = replace(probe, paddle=paddle)
            app_node = nearest(ways.ground, probe.approach, 3)
            if app_node is None or math.dist(ways.place(app_node), probe.approach) > 3.5:
                continue
            costs = {}
            for mat in ('Stone', 'Wood'):
                g = Guide(ways, probe.approach, goal_ball=mat)
                g.start_from(start.at, start.ball)
                costs[mat] = g.remaining(start.at, start.ball)
            if costs['Stone'] >= NOWHERE and costs['Wood'] >= NOWHERE:
                continue
            mat = (
                'Stone'
                if costs['Stone'] < NOWHERE and (
                    costs['Wood'] >= NOWHERE or costs['Stone'] <= costs['Wood'] + 40.0
                )
                else 'Wood'
            )
            bridges.append(replace(probe, material=mat))
        return bridges

    def _order_mechanisms(
        self, there: State, start: State, mechanisms: list[PressSwitch | SlidePusher | DropBridge],
    ) -> list[PressSwitch | SlidePusher | DropBridge]:
        """Order mechanisms so blockers standing on the guide path to another mechanism come first."""
        if len(mechanisms) <= 1:
            return list(mechanisms)
        ways = self.ways(there)
        modules = [self._mechanism_module(m) for m in mechanisms]
        by_module: dict[str, list[int]] = {}
        for idx, mod in enumerate(modules):
            by_module.setdefault(mod, []).append(idx)

        keys: list[tuple[float, float, int]] = []
        deps: list[set[int]] = [set() for _ in mechanisms]
        dependents: list[list[int]] = [[] for _ in mechanisms]
        for idx, mech in enumerate(mechanisms):
            guide = Guide(ways, mech.approach, goal_ball=mech.material)
            guide.start_from(start.at, start.ball)
            rem = guide.remaining(start.at, start.ball)
            keys.append((rem, math.dist(mech.approach, start.at), idx))
            touched: set[str] = set()
            for prev, node, _, _ in guide.steps(start.at, start.ball, math.inf):
                for n in (prev, node):
                    hit = ways.in_way.get(n) or ways.on_top.get(n)
                    if hit:
                        touched.add(hit.split(':', 1)[0])
            for mod in touched:
                if mod == modules[idx]:
                    continue
                for pre in by_module.get(mod, ()):
                    if pre != idx and pre not in deps[idx]:
                        deps[idx].add(pre)
                        dependents[pre].append(idx)

        indegree = [len(d) for d in deps]
        ready = [keys[i] for i in range(len(mechanisms)) if indegree[i] == 0]
        heapq.heapify(ready)
        ordered: list[PressSwitch | SlidePusher] = []
        done: set[int] = set()
        while len(ordered) < len(mechanisms):
            if not ready:
                nxt = min(
                    (i for i in range(len(mechanisms)) if i not in done),
                    key=lambda i: (indegree[i], keys[i]),
                )
                heapq.heappush(ready, keys[nxt])
            _, _, cur = heapq.heappop(ready)
            if cur in done:
                continue
            done.add(cur)
            ordered.append(mechanisms[cur])
            for after in dependents[cur]:
                if after in done:
                    continue
                indegree[after] -= 1
                if indegree[after] <= 0:
                    heapq.heappush(ready, keys[after])
        return ordered

    def _pending_mechanisms(
        self, sector: int, there: State, start: State,
    ) -> tuple[deque[Objective], list[LowerStack], list[ReachFloor]]:
        """Collect on-route switches, pushers, stacks, and crate approaches for sector."""
        loose = self.loose(there)
        ways = self.ways(there)
        mechanisms: list[PressSwitch | SlidePusher | DropBridge] = [
            PressSwitch(self.bridge_switches[part.name], body)
            for body, part in loose.items() if part.name in self.bridge_switches
        ]
        mechanisms.extend(
            self._fit_pusher(
                SlidePusher(self.pushers[part.name], body, there.bodies[body][1]), ways,
            )
            for body, part in loose.items() if part.name in self.pushers
        )
        mechanisms.extend(self._drop_bridges(there, start, loose, ways))
        lifts = self._lifts(there, loose, ways)
        if lifts:
            # The aids raise lifts by pushing their walls off.
            self._aids_help = True
            if self._aids:
                mechanisms.extend(lifts)
        stacks = self._stacks(there, loose)
        mechanisms, stacks = self._filter_on_route(sector, there, start, mechanisms, stacks)
        goal = self.ground.marks[self.goals[sector - 1]]
        for index, mechanism in enumerate(mechanisms):
            if isinstance(mechanism, SlidePusher):
                at_hand = self._pusher_ball(mechanism, ways, start, goal)
                if at_hand is not mechanism:
                    # Stone can't be had in this sector: a later pass may push with this ball.
                    self._pushers_at_hand_help = True
                    if self._pushers_at_hand:
                        mechanisms[index] = at_hand
        crates = self._crate_approaches(sector, there, start)
        pending: deque[Objective] = deque(self._order_mechanisms(there, start, mechanisms))
        # A lower stone can complete a road to the next stack's crate.
        ordered_stacks = sorted(stacks, key=lambda goal: (goal.crate[1], math.dist(goal.crate, start.at)))
        early = self._stacks_before_mechanisms(ways, start, mechanisms, ordered_stacks)
        if early:
            # A stack met before a mechanism: the aids lower it first.
            self._aids_help = True
            if self._aids:
                pending.extendleft(reversed(early))
                ordered_stacks = [stack for stack in ordered_stacks if stack not in early]
        pending.extend(ordered_stacks)
        pending.extend(crates)
        return pending, stacks, crates

    @staticmethod
    def _stacks_before_mechanisms(
        ways: Ways, start: State, mechanisms: list[PressSwitch | SlidePusher | DropBridge],
        stacks: list[LowerStack],
    ) -> list[LowerStack]:
        """The stacks the guide reaches sooner than some mechanism.  A stone
        standing on its crate can block the way on, as Ballance_Sample's
        P_Modul_34 stands in the run-up to the climb behind it."""
        if not stacks or not mechanisms:
            return []

        def cost(goal: PressSwitch | SlidePusher | DropBridge | LowerStack) -> float:
            guide = Guide(ways, goal.approach, goal_ball=goal.material)
            guide.start_from(start.at, start.ball)
            return guide.remaining(start.at, start.ball)

        furthest = max((c for c in map(cost, mechanisms) if c < NOWHERE), default=None)
        if furthest is None:
            return []
        return [stack for stack in stacks if cost(stack) < furthest]

    def _portfolio(
        self, sector: int, there: State, sim: Sim, tries: int, seeds: int, at_checkpoint: bool,
    ) -> _Attempt:
        """Try regular searches in turn, with a settled retry if they stall.

        Return the first successful search and any commands it ran before
        searching. If none arrives, return the regular search that got nearest.
        """
        pending, stacks, crates = self._pending_mechanisms(sector, there, sim.state)
        tried_rolling = False
        if pending and tries >= 2 and self._direct_route_possible(sector, there, sim.state):
            tried_rolling = True
            fast = self._try_direct(sector, there, sim, min(tries, RETRY_TRIES))
            if fast is not None:
                return fast
        prev_aids_help = getattr(self, '_aids_help', False)
        run = self._try_mechanisms(
            sector, there, sim, tries, at_checkpoint, prepared=(pending, stacks, crates),
        )
        if run is not None:
            return run
        if getattr(self, '_aids', False) and getattr(self, '_aids_help', False):
            # Aids modified the mechanism plan and failed; try the original mechanism plan
            # before burning full multi-seed mechanism-free search budgets.
            self._aids = False
            try:
                self.log('  retry mechanisms without stack and arm aids')
                run = self._try_mechanisms(sector, there, sim, tries, at_checkpoint)
            finally:
                self._aids = True
                self._aids_help = prev_aids_help or getattr(self, '_aids_help', False)
            if run is not None:
                return run
        if not getattr(self, '_pushers_at_hand', False) and getattr(self, '_pushers_at_hand_help', False):
            # Stone is unavailable before the sector goal; retry pushing frames with the
            # ball at hand before burning full multi-seed mechanism-free search budgets.
            self._pushers_at_hand = True
            try:
                self.log('  retry mechanisms pushing frames with the ball at hand')
                run = self._try_mechanisms(sector, there, sim, tries, at_checkpoint)
            finally:
                self._pushers_at_hand = False
            if run is not None:
                return run
        run = self._try_momentum(sector, there, sim, min(tries, MOMENTUM_TRIES))
        if run is not None:
            return run
        seekers = [self._seeker(sector, there, sim, n) for n in range(seeds)]
        selected = None
        try:
            self.log(f'== sector {sector} as {sim.state.ball}: {seekers[0].root.left:.0f} to go')
            ways = seekers[0].base.ways
            world_retry = ways.terrain_search and tries > WORLD_RETRY_AT and bool(ways.blockers)
            first_budget = min(tries, RETRY_TRIES) if at_checkpoint else (
                WORLD_RETRY_AT if world_retry else tries
            )
            winner, goal = self._seek_in_turn(seekers, first_budget)
            if winner is None and at_checkpoint:
                # Keep the queues but release their live copies while trying relaxed retries.
                for seeker in seekers:
                    seeker.close()
                # First try keeping entry momentum with relaxed flight doubt before hard-braking.
                if not tried_rolling:
                    rolling = self._retry_rolling(sector, there, sim, first_budget)
                    if rolling is not None:
                        return rolling
                retry = self._retry_checkpoint(sector, sim, first_budget)
                if retry is not None:
                    return retry
            if winner is None and world_retry:
                tried = set()
                for budget in (WORLD_RETRY_AT, 2 * WORLD_RETRY_AT):
                    if budget >= tries:
                        break
                    winner, goal = self._seek_in_turn(seekers, budget)
                    if winner is not None:
                        break
                    retry = self._retry_world(sector, there, seekers, tried)
                    if retry is not None:
                        return retry
            if winner is None:
                winner, goal = self._seek_in_turn(seekers, tries)
            if winner is None:
                winner = min(seekers, key=lambda k: min(n.left for n in k.nodes.values()))
            if seeds > 1:
                self.log(f'  of {seeds} searches, seed {winner.seed}: {winner.tries} tries')
            selected = winner
            return _Attempt(winner, goal)
        finally:
            for seeker in seekers:
                if seeker is not selected:
                    seeker.close()

    def _filter_on_route(
        self, sector: int, there: State, start: State,
        mechanisms: list[PressSwitch | SlidePusher | DropBridge], stacks: list[LowerStack],
    ) -> tuple[list[PressSwitch | SlidePusher | DropBridge], list[LowerStack]]:
        """Skip off-route mechanisms only when a clear static floor route already reaches the goal."""
        if not mechanisms and not stacks:
            return mechanisms, stacks
        guide = self.guide(sector, there)
        guide.start_from(start.at, start.ball)
        steps = guide.steps(start.at, start.ball, math.inf)
        if not steps or guide.remaining(start.at, start.ball) >= NOWHERE:
            return mechanisms, stacks
        for _, _, _, kind_idx in steps:
            kind = guide.ways.kinds[kind_idx]
            name = kind[2][0] if kind[0] == 'grade' else kind[0]
            if name in ('push', 'ride', 'blocked launch', 'blocked lift', 'unknown'):
                return mechanisms, stacks
            if name == 'flight' and kind[1] > EASY:
                return mechanisms, stacks
        path = [guide.place(step[1]) for step in steps]
        keep_mech = [
            m for m in mechanisms
            if any(
                math.dist(
                    p,
                    m.switch.pedal if isinstance(m, PressSwitch)
                    else m.hinge if isinstance(m, DropBridge)
                    else m.centre if isinstance(m, RaiseLift) else m.start,
                ) < 15.0
                for p in path
            )
        ]
        keep_stacks = [
            s for s in stacks
            if any(math.dist(p, s.crate) < 15.0 for p in path)
        ]
        return keep_mech, keep_stacks

    def _checkpoint_entry_lost(self, before: State, after: State) -> bool:
        """Whether coasting at a checkpoint killed the ball or dropped it off the platform."""
        if after.deaths != before.deaths or after.checkpoints != before.checkpoints or not after.ball:
            return True
        if after.velocity[1] < -0.15 or after.at[1] < before.at[1] - 4.0:
            return True
        ground_map = getattr(self, 'ground', None)
        if ground_map is not None and hasattr(ground_map, 'layers'):
            node = nearest(ground_map, after.at, 2)
            if node is None:
                return True
            floor_y = ground_map.layers[(node[0], node[1])][node[2]]
            if abs((after.at[1] - BALL_UP) - floor_y) > 3.5:
                return True
        return False

    def _try_mechanisms(
        self, sector: int, there: State, sim: Sim, tries: int, at_checkpoint: bool,
        *, prepared: tuple[deque[Objective], list[LowerStack], list[ReachFloor]] | None = None,
    ) -> _Attempt | None:
        """Seek the mechanism actions, then continue in the same game."""
        if prepared is None:
            pending, stacks, crates = self._pending_mechanisms(sector, there, sim.state)
        else:
            pending, stacks, crates = deque(prepared[0]), prepared[1], prepared[2]
        if not pending or tries < 2:
            return None
        entry = sim
        approach: list[str] = []
        before: list[str] = []
        spent = 0
        cleared_any = False
        stopped_short = False
        progress = 0
        deferred: dict[int, int] = {}
        # Each clearing, with the game before it, so a clearing that leaves the ball
        # where nothing gets on can be sought again with another seed.
        cleared: list[tuple[Objective, Sim, int, int]] = []
        seeds: dict[int, int] = {}
        try:
            if at_checkpoint:
                # Levelinit can reuse a mechanism's body ID in the incoming sector.
                # Start these objectives after that sector's bodies have appeared.
                # If coasting drops a fast exit off the platform, retry after braking at checkpoint.
                settled_modes = (True,) if (stacks or crates) else (False, True)
                ready = False
                for brake in settled_modes:
                    if entry is not sim:
                        entry.close()
                    entry = sim.fork()
                    approach.clear()
                    before.clear()
                    failed = False
                    if brake and sector >= 2:
                        x, _, z = self.ground.marks[self.goals[sector - 2]]
                        command = f'steer {STOP} 0 {x:g},{z:g}'
                        entry.run(command)
                        approach.append(command)
                        before.append('settle at checkpoint')
                    while entry.state.frame < there.frame:
                        command = f'step {there.frame - entry.state.frame} 0'
                        state = entry.run(command)
                        if state.deaths != sim.state.deaths or state.checkpoints != sim.state.checkpoints:
                            failed = True
                            break
                        approach.append(command)
                        before.append('wait for sector')
                    if not failed and not self._checkpoint_entry_lost(sim.state, entry.state):
                        ready = True
                        break
                if not ready:
                    return None
            while pending:
                objective = pending.popleft()
                if id(objective) in deferred and deferred[id(objective)] == progress:
                    continue
                reached = objective.deployed if isinstance(objective, LowerStack) else objective.reached
                if reached(entry.state):
                    continue
                budget = tries * 3 // 4 - spent
                if budget <= 0:
                    if cleared_any:
                        break
                    return None
                search = self._mechanism_search(objective, there, entry.state)
                bridge_return = isinstance(objective, ReachFloor) and objective.avoid is not None
                unreachable_return = False
                part = search.part.split(':', 1)[0]
                limit = min(search.limit, RETRY_TRIES) if id(objective) in deferred else search.limit
                budget = min(budget, limit)
                goal = None
                skipped_unreachable = 0
                stuck = True  # every search of it got nowhere from where the ball was
                for index, action in enumerate(search.actions):
                    weighted = isinstance(action, (PressSwitch, SlidePusher)) and action.weight is not None
                    cap = min(budget, WEIGHT_TRIES) if weighted else budget
                    if isinstance(action, LowerStack):
                        cap //= len(search.actions) - index
                    guide = Guide(
                        search.ways, action.approach, goal_ball=action.material,
                        flight_doubt=search.flight_doubt,
                    )
                    if not isinstance(action, ReachFloor) and self._mechanism_unreachable(guide, entry.state):
                        skipped_unreachable += 1
                        continue
                    seeker = self._seeker(
                        sector, there, entry, seeds.get(id(objective), 0), guide=guide, objective=action,
                    )
                    goal = None
                    try:
                        if bridge_return and self._unreachable_return(seeker, guide, entry.state):
                            unreachable_return = True
                            break
                        self.log(f'  seek {search.kind} {part}')
                        goal = seeker.seek(cap)
                        spent += seeker.tries
                        budget -= seeker.tries
                        if goal is None:
                            stuck = stuck and getattr(self, '_aids', False) and self._got_nowhere(seeker)
                            self._report_failure(seeker)
                            if budget <= 0:
                                break
                            continue
                        if goal.state.checkpoints > sim.state.checkpoints or goal.state.finished:
                            seeker.objective = None
                            attempt = _Attempt(
                                seeker, goal, approach=approach, approach_labels=before,
                                entry=None if entry is sim else entry, prior_tries=spent - seeker.tries,
                            )
                            entry = sim
                            seeker.close(keep=goal)
                            return attempt
                        status = 'reached' if isinstance(action, ReachFloor) else 'cleared'
                        self.log(
                            f'  {part} {status} at frame {goal.state.frame}; {seeker.tries} tries'
                        )
                        approach.extend(commands(goal))
                        before.extend(labels(goal))
                        continue_from = goal.sim.fork()
                        break
                    finally:
                        if goal is None or seeker.objective is not None:
                            seeker.close()
                if goal is None and skipped_unreachable > 0 and skipped_unreachable == len(search.actions):
                    self.log(f'  skip unreachable {search.kind} {part}')
                    if (
                        id(objective) not in deferred
                        and any(id(other) not in deferred for other in pending)
                    ):
                        deferred[id(objective)] = progress
                        pending.append(objective)
                        continue
                    if cleared_any:
                        break
                    return None
                if unreachable_return:
                    # Keep the opened bridge and let the next guide fit its live geometry.
                    self.log(f'  continue from opened bridge {part}')
                    continue
                if goal is None:
                    if isinstance(objective, ReachFloor) and not objective.run_up:
                        # Mechanism is already cleared; keep the live world state and continue.
                        self.log(f'  continue from cleared {part}')
                        continue
                    if (
                        stuck and cleared
                        and seeds.get(id(cleared[-1][0]), 0) < CLEAR_AGAIN
                        and tries * 3 // 4 - spent >= RETRY_TRIES
                    ):
                        # Where the last clearing left the ball nothing gets on: clear it again.
                        last, before_it, approached, labelled = cleared.pop()
                        seeds[id(last)] = seeds.get(id(last), 0) + 1
                        self.log(
                            f'  nothing gets on from where {self._mechanism_name(last)} left the ball;'
                            f' clear it again'
                        )
                        if entry is not sim:
                            entry.close()
                        entry = before_it
                        del approach[approached:], before[labelled:]
                        pending.appendleft(objective)
                        pending.appendleft(last)
                        progress += 1
                        continue
                    if (
                        id(objective) not in deferred
                        and tries * 3 // 4 - spent >= min(RETRY_TRIES, tries // 4)
                        and any(id(other) not in deferred for other in pending)
                    ):
                        deferred[id(objective)] = progress
                        pending.append(objective)
                        self.log(f'  defer {part}; try remaining mechanisms first')
                        continue
                    if cleared_any:
                        self.log(f'  stop mechanisms after {part}; continue with cleared state')
                        stopped_short = True
                        break
                    return None
                cleared.append((
                    objective, entry, len(approach) - len(commands(goal)),
                    len(before) - len(labels(goal)),
                ))
                entry = continue_from
                cleared_any = True
                progress += 1
                onward = (pending[0].approach if pending else
                          self.ground.marks[self.goals[sector - 1]])
                if isinstance(objective, SlidePusher):
                    # When pushers share one corridor, clear adjacent ones before returning through it.
                    paired_next = (
                        bool(pending)
                        and isinstance(pending[0], SlidePusher)
                        and math.dist(objective.start, pending[0].start) < 25.0
                    )
                    if not paired_next:
                        pending.appendleft(self._pusher_exit(objective, onward, None))
                elif isinstance(objective, PressSwitch) and not weighted:
                    pending.appendleft(self._bridge_entry(objective, onward, entry.state.ball))
            if not cleared_any or entry is sim:
                return None
            seeker = self._seeker(sector, there, entry, 0)
            attempt = _Attempt(seeker, approach=approach, approach_labels=before,
                               entry=entry, prior_tries=spent)
            entry = sim
            try:
                # Preserve real goal-search budget after clearing mechanisms rather than
                # starving continuation and discarding the cleared world state.
                final_budget = max(tries - spent, tries * 3 // 4)
                if stopped_short and getattr(self, '_aids', False) and getattr(self, '_aids_help', False):
                    final_budget = min(final_budget, RETRY_TRIES)
                attempt.goal = seeker.seek(max(1, final_budget))
                if attempt.goal is not None:
                    return attempt
                self._report_failure(seeker)
                return None
            finally:
                if attempt.goal is None:
                    attempt.close()
        finally:
            for _, before_it, _, _ in cleared:
                if before_it is not sim and before_it is not entry:
                    before_it.close()
            if entry is not sim:
                entry.close()

    def _mechanism_name(self, objective: Objective) -> str:
        return getattr(objective, 'part', None) or self._mechanism_module(objective)

    @staticmethod
    def _got_nowhere(seeker: Seeker) -> bool:
        """No state the search reached is nearer the goal, or nearly every try lost the ball."""
        best = min((node.left for node in seeker.nodes.values()), default=seeker.root.left)
        if best >= seeker.root.left - NOWHERE_GAIN:
            return True
        tried = lost = 0
        for node in seeker.nodes.values():
            tried += sum(node.came.values())
            lost += node.came.get('lost', 0) + node.came.get('crashed', 0)
        if tried > 0 and lost >= NOWHERE_LOST * tried:
            return True
        root_state = getattr(seeker.root, 'state', None)
        if root_state is not None and tried >= 500 and len(seeker.nodes) <= 80 and lost >= 0.65 * tried:
            origin = root_state.at
            if all(
                getattr(node, 'state', None) is not None
                and math.dist(node.state.at, origin) < 15.0
                for node in seeker.nodes.values()
            ):
                return True
        return False

    def _mechanism_search(
        self, objective: Objective, there: State, start: State,
    ) -> _MechanismSearch:
        """Choose the guide and candidate actions for one mechanism objective."""
        ways = self.ways(there)
        if isinstance(objective, ReachFloor):
            if objective.run_up:
                return _MechanismSearch(
                    objective.part, 'stone approach to', ways.with_momentum(clearance=2) or ways,
                    [objective], RETURN_TRIES, flight_doubt=0.0,
                )
            return _MechanismSearch(
                objective.part, 'return',
                ways.supported_routes(objective.avoid, allow_steps=objective.avoid is None),
                [objective], RETURN_TRIES,
            )
        if isinstance(objective, LowerStack):
            actions = self._stack_actions(objective, ways, start)
            return _MechanismSearch(objective.part, 'stack', ways, actions, STACK_TRIES)
        if isinstance(objective, DropBridge):
            return _MechanismSearch(objective.part, 'drawbridge', ways, [objective], BRIDGE_TRIES)
        if isinstance(objective, RaiseLift):
            return _MechanismSearch(objective.part, 'lift', ways, [objective], LIFT_TRIES)
        actions = self._mechanism_actions(objective, there)
        if isinstance(objective, PressSwitch):
            return _MechanismSearch(objective.switch.part, 'switch', ways, actions, SWITCH_TRIES)
        return _MechanismSearch(objective.pusher.part, 'pusher', ways, actions, PUSHER_TRIES)

    def _stacks(self, state: State, loose: dict[int, SceneObject]) -> list[LowerStack]:
        crates, stones = {}, {}
        for body, part in loose.items():
            name, _, piece = part.name.partition(':')
            if name not in self.stack_axes:
                continue
            if piece.endswith('_Kiste'):
                crates[name] = state.bodies[body][1]
            elif piece.endswith('_Schiebestein'):
                stones[name] = body
        return [
            LowerStack(name, at, stones[name], state.bodies[stones[name]][1], self.stack_axes[name])
            for name, at in crates.items() if name in stones
        ]

    def _crate_approaches(self, sector: int, state: State, start: State) -> list[ReachFloor]:
        """Approach stacked loose crates with enough weight to clear the lane."""
        barriers = list(crate_barriers((state.bodies or {}).values()))
        if not barriers:
            return []

        guide = self.guide(sector, state)
        guide.start_from(start.at, start.ball)
        path = guide.ahead(start.at, start.ball, math.inf)
        approaches = []
        for (x, y, z), (dx, dz) in barriers:
            if not any(math.dist(p, (x, y - BALL_UP, z)) < 5.0 for p in path):
                continue
            behind = x - 11 * dx, y - BALL_UP, z - 11 * dz
            node = nearest(guide.ground, behind, 2)
            if node is None or math.dist(behind, guide.place(node)) > 1.5:
                continue
            target = ReachFloor('stacked crates', guide.place(node), 'Stone', run_up=True)
            if target not in approaches:
                approaches.append(target)
        return approaches

    @staticmethod
    def _stack_actions(stack: LowerStack, ways: Ways, state: State) -> list[LowerStack]:
        dx, dz = stack.axis
        sides = [stack, replace(stack, axis=(-dx, -dz))]

        def remaining(action: LowerStack) -> float:
            guide = Guide(ways, action.approach, goal_ball=action.material)
            guide.start_from(state.at, state.ball)
            return guide.remaining(state.at, state.ball)

        actions = []
        for side in sorted(sides, key=remaining):
            if Solver._stack_runout(side, ways):
                actions.append(replace(side, both=True))
            else:
                actions.append(side)
        return actions

    @staticmethod
    def _stack_runout(stack: LowerStack, ways: Ways) -> bool:
        """Check that the road beyond the crate leads out of the mechanism."""
        far = nearest(ways.ground, stack.far_floor, 2)
        if far is None or math.dist(ways.place(far), stack.far_floor) > 1.5:
            return False
        cx, _, cz = stack.crate
        dx, dz = stack.axis
        pending, seen = [far], {far}
        while pending:
            node = pending.pop()
            _, height, _ = ways.place(node)
            for step, _ in neighbours(ways.ground, node):
                if step in seen or step in ways.in_way or step in ways.on_top:
                    continue
                x, y, z = ways.place(step)
                if (x - cx) * dx + (z - cz) * dz < 3.0 or abs(y - height) > MOST_RISE:
                    continue
                if math.hypot(x - cx, z - cz) >= 15.0:
                    return True
                seen.add(step)
                pending.append(step)
        return False

    @staticmethod
    def _mechanism_unreachable(guide: Guide, state: State) -> bool:
        """Whether reaching the mechanism requires crossing an unsupported empty void."""
        if not state.ball:
            return False
        guide.start_from(state.at, state.ball)
        for prev_node, next_node, _, kind_idx in guide.steps(state.at, state.ball, math.inf):
            if guide.ways.kinds[kind_idx] != ('unknown', ''):
                continue
            a, b = guide.place(prev_node), guide.place(next_node)
            if math.dist(a, b) > 12.0 or b[1] - a[1] > 4.0:
                return True
        return False

    @staticmethod
    def _unreachable_return(seeker: Seeker, guide: Guide, state: State) -> bool:
        """Whether a supported bridge return has no genuine floor route from state."""
        if seeker.root.left >= NOWHERE:
            return True
        ball = seeker.becoming(state)
        start_node = guide.node(state.at)
        if start_node is None or (start_node, ball) not in guide.cost:
            return True
        return any(
            guide.ways.kinds[kind][0] == 'unknown'
            for _, _, _, kind in guide.steps(state.at, ball, math.inf)
        )

    @staticmethod
    def _pusher_exit(
        slide: SlidePusher, onward: tuple[float, float, float], ball: str | None = None,
    ) -> ReachFloor:
        """Choose the far side of the pusher's perpendicular lane."""
        x, y, z = slide.start
        dx, dz = slide.pusher.axis
        side = math.copysign(1.0, (onward[2] - z) * dx - (onward[0] - x) * dz)
        at = (
            math.floor(x - side * 12.5 * dz) + 0.5,
            round(y + 1.1, 1),
            math.floor(z + side * 12.5 * dx) + 0.5,
        )
        return ReachFloor(slide.pusher.part, at, ball)

    @staticmethod
    def _bridge_entry(
        press: PressSwitch, onward: tuple[float, float, float], ball: str,
    ) -> ReachFloor:
        """Find the road on the approach side of the deployed plank."""
        x, y, z = press.switch.pedal
        dx, dz = press.switch.towards
        side = math.copysign(1.0, (onward[2] - z) * dx - (onward[0] - x) * dz)
        at = (
            math.floor(x + 13.0 * dx + side * 12.5 * dz) + 0.5,
            round(y - 0.1, 1),
            math.floor(z + 13.0 * dz - side * 12.5 * dx) + 0.5,
        )
        return ReachFloor(press.switch.part, at, ball, avoid=press.switch.part)

    @staticmethod
    def _mechanism_actions(
        objective: PressSwitch | SlidePusher, there: State,
    ) -> list[PressSwitch | SlidePusher]:
        """Try aligned loose stones before bringing the player to the mechanism."""
        if isinstance(objective, PressSwitch):
            x, y, z = objective.switch.pedal
            dx, dz = objective.switch.towards
        else:
            x, y, z = objective.start
            dx, dz = objective.pusher.axis
        weights = []
        for body, (name, at) in (there.bodies or {}).items():
            if not name.startswith('P_Ball_Stone'):
                continue
            rx, rz = x - at[0], z - at[2]
            along = rx * dx + rz * dz
            if 5.0 < along < 60.0 and abs(rx * dz - rz * dx) < 4.0 and y - 2 <= at[1] < y + 20:
                weights.append((along, replace(objective, weight=(body, at))))
        return [action for _, action in sorted(weights, key=lambda item: item[0])] + [objective]

    def _try_direct(
        self, sector: int, there: State, sim: Sim, tries: int,
    ) -> _Attempt | None:
        """Try a direct mechanism-free search before taking slower mechanism detours."""
        if tries <= 0:
            return None
        seeker = self._seeker(sector, there, sim, 0)
        attempt = _Attempt(seeker)
        try:
            self.log(f'== sector {sector} as {sim.state.ball}: {seeker.root.left:.0f} to go (direct)')
            attempt.goal = seeker.seek(tries)
            if attempt.goal is not None:
                return attempt
        finally:
            if attempt.goal is None:
                attempt.close()
        # Also try with relaxed flight doubt while keeping entry speed.
        return self._retry_rolling(sector, there, sim, tries)

    def _try_momentum(self, sector: int, there: State, sim: Sim, tries: int) -> _Attempt | None:
        """Try a route with room to gain speed before steep climbs."""
        if sim.state.ball != 'Stone' or tries <= 0:
            return None
        ways = self.ways(there).with_momentum()
        if ways is None:
            return None
        guide = Guide(ways, self.ground.marks[self.goals[sector - 1]])
        seeker = self._seeker(sector, there, sim, 0, guide=guide)
        attempt = _Attempt(seeker)
        try:
            if not any(
                ways.kinds[kind] == ('momentum',)
                for _, _, _, kind in guide.steps(sim.state.at, sim.state.ball, math.inf)
            ):
                return None
            self.log(f'== sector {sector} as {sim.state.ball}: looking for a run-up')
            attempt.goal = seeker.seek(tries)
            return attempt if attempt.goal is not None else None
        finally:
            if attempt.goal is None:
                attempt.close()

    @staticmethod
    def _seek_in_turn(seekers: list[Seeker], tries: int) -> tuple[Seeker | None, Node | None]:
        while True:
            going = [k for k in seekers if k.tries < tries and k.queue]
            if not going:
                return None, None
            for seeker in going:
                came = seeker.seek(min(tries, seeker.tries + PORTFOLIO))
                if came is not None:
                    return seeker, came

    def _retry_world(
        self, sector: int, there: State, seekers: list[Seeker], tried: set,
    ) -> _Attempt | None:
        """Explore from a stable state that opened obstacles the old guide had to cross."""
        candidates = []
        for seeker in seekers:
            blockers = {
                body for body, part in seeker.parts.items() if part.name in seeker.base.ways.blockers
            }
            for node in seeker.nodes.values():
                if node.key in tried or abs(node.state.velocity[1]) >= 0.05:
                    continue
                opened = sum(body in blockers and pose is not None for body, pose in node.key[4])
                if opened:
                    candidates.append((opened, node, seeker))
        if not candidates:
            return None
        _, node, parent = min(candidates, key=lambda c: (-c[0], c[1].left, c[1].state.frame))
        tried.add(node.key)
        branch = parent.sim_of(node).fork()
        attempt = None
        try:
            base = parent.base
            guide = Guide(
                base.ways, base.goal, book=_GroundBook(), flight_doubt=base.flight_doubt,
            )
            seeker = self._seeker(sector, there, branch, parent.seed - 1, guide=guide)
            attempt = _Attempt(
                seeker, approach=commands(node), approach_labels=labels(node), entry=branch,
                prior_tries=sum(k.tries for k in seekers),
            )
            self.log('  retry from a state with moved obstacles')
            attempt.goal = seeker.seek(RETRY_TRIES)
            return attempt if attempt.goal is not None else None
        finally:
            if attempt is None:
                branch.close()
            elif attempt.goal is None:
                attempt.close()

    def _retry_rolling(
        self, sector: int, there: State, sim: Sim, tries: int,
    ) -> _Attempt | None:
        """Retry from the moving checkpoint entry without the estimated flight penalty."""
        self.log('  retry from the rolling checkpoint without the estimated flight penalty')
        seeker = self._seeker(sector, there, sim, 0, retry=True)
        attempt = _Attempt(seeker)
        try:
            attempt.goal = seeker.seek(tries)
            return attempt if attempt.goal is not None else None
        finally:
            if attempt.goal is None:
                attempt.close()

    def _retry_checkpoint(
        self, sector: int, sim: Sim, tries: int,
    ) -> _Attempt | None:
        """Branch from the checkpoint and keep the approach only if the sector is solved."""
        x, _, z = self.ground.marks[self.goals[sector - 2]]
        approach = [f'steer {STOP} 0 {x:g},{z:g}']
        before, settled = sim.state, sim.fork()
        attempt = None

        def moved_on() -> bool:
            state = settled.state
            return (
                state.deaths != before.deaths or state.checkpoints != before.checkpoints
                or state.finished
            )

        try:
            settled.run(approach[0])
            wait = before.frame + SWAP - settled.state.frame
            if wait > 0 and not moved_on():
                approach.append(f'step {wait} 0')
                settled.run(approach[-1])
            if moved_on() or not settled.state.ball:
                return None
            self.log('  retry from the settled checkpoint without the estimated flight penalty')
            seeker = self._seeker(sector, self._bodies(settled), settled, 0, retry=True)
            attempt = _Attempt(
                seeker, approach=approach, approach_labels=['settle at checkpoint'], entry=settled,
            )
            attempt.goal = seeker.seek(tries)
            return attempt if attempt.goal is not None else None
        finally:
            if attempt is None:
                settled.close()
            elif attempt.goal is None:
                attempt.close()

    def _bodies(self, sim: Sim) -> State:
        """A state with the sector's bodies as they begin: the game puts them
        there a while after the checkpoint before, so a copy of it is run on."""
        ahead, until = sim.fork(), sim.state.frame + SWAP
        try:
            while ahead.state.frame < until and not ahead.state.finished:
                ahead.step(until - ahead.state.frame, 0)
            return ahead.state
        finally:
            ahead.close()

    def replay(
        self, solution: Solution, first: int = 1, *, states_out: list[State] | None = None,
    ) -> State:
        """The state a new game comes to, given the solution's commands."""
        return replay_route(
            self.nmo,
            self.game,
            self.level,
            self.work / 'replay',
            first,
            solution.commands()[len(solution.opening) :],
            run_input=self.run_input,
            states_out=states_out,
        )


def replay_route(
    nmo: Nmo,
    game: Path,
    level: int | Path,
    work: Path,
    first: int,
    commands: list[str],
    *,
    run_input: ResolvedRunInput | None = None,
    states_out: list[State] | None = None,
) -> State:
    """Run the selected commands in a fresh continuous game and return its final observation."""
    if run_input is not None:
        sim = Sim.start(
            nmo, game, run_input.level_nmo, work, first, run_input.ball, run_input=run_input
        )
    elif _is_number(level):
        sim = Sim.start(nmo, game, level, work, first, retail_start_ball(level))
    else:
        # Any other level file or project is resolved: its own ball and runtime files.
        resolved = resolve_run_input(level, nmo, game)
        sim = Sim.start(
            nmo, game, resolved.level_nmo, work, first, resolved.ball, run_input=resolved
        )
    try:
        if states_out is not None:
            states_out.append(sim.state)
        for command in commands:
            st = sim.run(command)
            if states_out is not None:
                states_out.append(st)
        return sim.state
    finally:
        sim.close()
