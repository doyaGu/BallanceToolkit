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

import hashlib
import heapq
import math
import os
import pickle
import random
import tempfile
import time
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass, field, replace
from functools import cached_property
from pathlib import Path

from ..core.nmo import Nmo
from ..game.catalog import FAN_BLOCKER_PREFIXES, mechanism_step_penalty
from ..runtime.control import Point3, steer_from, supports_steer_early_stop
from ..runtime.run_input import ResolvedRunInput, resolve_run_input, retail_start_ball
from ..extract import scene as scenes
from ..extract.scene import SceneObject
from .book import Book
from .guide import (
    BALL_UP, DOUBT, EASY, GRADE_LIMITS, MOST_RISE, NOWHERE, TOP_SPEED, Guide, Ways, part_kind,
)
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
    AT_ONCE, EXIT_FRAME_MARGIN, TURN, ClearFan, ClimbHelix, DropBridge, EscortChute, EscortConvoy,
    FlipFlaps, LowerStack, Node, Objective, PressSwitch, RaiseLift, ReachFloor, RideRaft, Seeker,
    SlidePusher, SurfBall, TipSeesaw,
)
from .seek import commands, labels
from .sim import Sim
from ..runtime.control import DOWN, LEFT, RIGHT, UP, State
from .space import export_holding_cache, ground, ground_with, restore_holding_cache
from .terrain import CELL, Terrain

SWAP = 100  # frames a checkpoint takes to swap the sectors
STOP = 150  # frames allowed to stop at a checkpoint
RACE_TRIES = 1500  # tries, at least, a way found is raced against with
MAX_RACE_TRIES = 4500  # keep the time spent shortening a proven route bounded
GREEDS = (2.5, 1.8, 3.5, 1.4, 5.0)  # the weights a sector is sought again with, in turn
RACES = 2  # times it is raced against, each time the quicker way
RACE_GAIN = 15  # frames a race must gain for another to be run
PORTFOLIO = 400  # tries a search of a sector goes on with before the next has its turn
RETRY_TRIES = 3 * PORTFOLIO  # try a settled entry before spending the rest of the budget
LAZY_SEED_AT = 2 * RETRY_TRIES  # escalate from seed 0 to extra seeds only after stalling
TERRAIN_PROBE_TRIES = 2 * RETRY_TRIES  # try alternate terrain guidance before full budget
WORLD_RETRY_AT = 3 * RETRY_TRIES  # revisit changed terrain after the regular search stalls
REGULAR_COST_RATIO = 3.0  # try the simpler guide first when the estimated costs diverge

_STATIC_CACHE_VERSION = 1
_STATIC_CODE_DIGEST: str | None = None


def _static_code_digest() -> str:
    """Content digest of modules that determine static `(ground, _static_ways)`."""
    global _STATIC_CODE_DIGEST
    if _STATIC_CODE_DIGEST is not None:
        return _STATIC_CODE_DIGEST
    here = Path(__file__).resolve().parent
    pkg = here.parent
    files = (
        here / 'space.py',
        here / 'guide.py',
        here / 'ballistics.py',
        here / 'terrain.py',
        here / 'modules.py',
        here / 'search.py',
        here / 'book.py',
        pkg / 'extract' / 'scene.py',
        pkg / 'game' / 'catalog.py',
    )
    h = hashlib.sha256()
    h.update(f'v{_STATIC_CACHE_VERSION}\0'.encode())
    for fp in files:
        h.update(str(fp.relative_to(pkg)).encode())
        h.update(b'\0')
        h.update(fp.read_bytes())
        h.update(b'\0')
    _STATIC_CODE_DIGEST = h.hexdigest()
    return _STATIC_CODE_DIGEST


def _static_cache_dir() -> Path:
    uid = os.getuid() if hasattr(os, 'getuid') else os.environ.get('USERNAME', 'user')
    return Path(tempfile.gettempdir()) / f'ballance_autoplay_static_{uid}'
SWITCH_TRIES = 8000
WEIGHT_TRIES = 2100
PUSHER_TRIES = 4600
GOAL_REACH = 6.0  # a guide's step this near a sector's goal marker passes it
ARM_REACH = 4.0  # a rotating arm's end this near a drawbridge's plank knocks it
BRIDGE_TRIES = 4800
CLEAR_AGAIN = 2  # times a clearing that leaves the ball stuck is sought again
NOWHERE_GAIN = 5.0  # a search that gets the ball no nearer than this got nowhere
NOWHERE_LOST = 0.9  # a search that loses this share of its tries got nowhere
LIFT_TRIES = 12000  # a lift may stand at the far end of its sector
LIFT_WALL_OUT = 11.0  # how far from a lift's middle the ball rolls toward each wall
LIFT_GATE_OUT = 13.0  # where before a lift's gate the ball comes in from
MOMENTUM_TRIES = 3600
RETURN_TRIES = 2600
STACK_TRIES = 5600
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
        closed: set[int] = set()
        for node in (self.goal, *self.extra_goals):
            if node is not None and node.sim is not None:
                if id(node.sim) not in closed:
                    closed.add(id(node.sim))
                    node.sim.close()
                node.sim = None
        if self.entry is not None:
            if id(self.entry) not in closed:
                self.entry.close()
            self.entry = None

    def take_game(self) -> Sim:
        """Hand the goal's game to the next sector before closing this attempt."""
        assert self.goal is not None and self.goal.sim is not None
        return self.take_goal_game(self.goal)

    def take_goal_game(self, node: Node) -> Sim:
        """Detach and return the live Sim owned by a specific goal node."""
        assert node.sim is not None
        game, node.sim = node.sim, None
        if any(
            other is not None and other.sim is game
            for other in (self.goal, *self.extra_goals)
        ):
            return game.fork()
        if game is self.entry:
            self.entry = None
        elif game is getattr(self.seeker, 'root_sim', None) and hasattr(game, 'fork'):
            return game.fork()
        for snode in getattr(self.seeker, 'nodes', {}).values():
            if snode.sim is game:
                snode.sim = None
        for snode in getattr(self.seeker, 'arrivals', ()):
            if snode.sim is game:
                snode.sim = None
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
        self._allow_static_cache = True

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
    def _early_stop(self) -> bool:
        return supports_steer_early_stop(self.nmo)

    def _static_cache_path(self) -> Path | None:
        if os.environ.get('BALLANCE_NO_STATIC_CACHE'):
            return None
        if not self.__dict__.get('_allow_static_cache', False):
            return None
        game = self.__dict__.get('game')
        if not isinstance(game, Path):
            return None
        try:
            level_path = self.path
        except (AttributeError, OSError, RuntimeError, ValueError):
            return None
        if not isinstance(level_path, Path) or not level_path.is_file():
            return None
        cached = self.__dict__.get('_static_cache_file')
        if cached is not None:
            return cached
        try:
            h = hashlib.sha256()
            h.update(_static_code_digest().encode())
            h.update(b'\0level\0')
            h.update(level_path.read_bytes())
            ph_dir = game / '3D Entities' / 'PH'
            if ph_dir.is_dir():
                ph_files = sorted(
                    (p for p in ph_dir.iterdir() if p.is_file() and p.suffix.lower() == '.nmo'),
                    key=lambda p: p.name.lower(),
                )
                for pf in ph_files:
                    h.update(b'\0ph\0')
                    h.update(pf.name.lower().encode())
                    h.update(b'\0')
                    h.update(pf.read_bytes())
            nmo_exe = getattr(getattr(self, 'nmo', None), 'executable', None)
            if isinstance(nmo_exe, str) and nmo_exe:
                p_exe = Path(nmo_exe)
                if p_exe.is_file():
                    st = p_exe.stat()
                    h.update(f'\0nmo\0{st.st_size}:{st.st_mtime_ns}'.encode())
            target = _static_cache_dir() / f'{h.hexdigest()}.pkl'
        except OSError:
            return None
        self._static_cache_file = target
        return target

    def _load_static_cache(self) -> tuple[Terrain, Ways] | None:
        cache_path = self._static_cache_path()
        if cache_path is None or not cache_path.is_file():
            return None
        try:
            with cache_path.open('rb') as fh:
                payload = pickle.load(fh)
            if (
                not isinstance(payload, tuple)
                or len(payload) != 4
                or payload[0] != _STATIC_CACHE_VERSION
            ):
                return None
            _, terrain, holding_payload, static_ways = payload
            if not isinstance(terrain, Terrain) or not isinstance(static_ways, Ways):
                return None
            restore_holding_cache(terrain, holding_payload)
            return terrain, static_ways
        except (OSError, pickle.PickleError, EOFError, AttributeError, TypeError, ValueError):
            return None

    def _save_static_cache(self, terrain: Terrain, static_ways: Ways) -> None:
        cache_path = self._static_cache_path()
        if cache_path is None or cache_path.is_file():
            return
        tmp_path: Path | None = None
        try:
            cache_dir = cache_path.parent
            cache_dir.mkdir(mode=0o700, parents=True, exist_ok=True)
            holding_payload = export_holding_cache(terrain)
            fd, tmp_name = tempfile.mkstemp(prefix='.static_', suffix='.tmp', dir=cache_dir)
            tmp_path = Path(tmp_name)
            with os.fdopen(fd, 'wb') as fh:
                pickle.dump(
                    (_STATIC_CACHE_VERSION, terrain, holding_payload, static_ways),
                    fh,
                    protocol=pickle.HIGHEST_PROTOCOL,
                )
            os.replace(tmp_path, cache_path)
            tmp_path = None
            cached_files = [p for p in cache_dir.iterdir() if p.suffix == '.pkl']
            if len(cached_files) > 32:
                cached_files.sort(key=lambda p: p.stat().st_mtime)
                for old in cached_files[:-32]:
                    old.unlink(missing_ok=True)
        except (OSError, pickle.PickleError, TypeError, ValueError):
            pass
        finally:
            if tmp_path is not None:
                try:
                    tmp_path.unlink(missing_ok=True)
                except OSError:
                    pass

    def _get_static_ways(self) -> Ways:
        existing = getattr(self, '_static_ways', None)
        if existing is not None:
            return existing
        terrain = self.ground
        existing = getattr(self, '_static_ways', None)
        if existing is not None:
            return existing
        static_ways = Ways(terrain, self.fans, self.trafos)
        self._static_ways = static_ways
        self._save_static_cache(terrain, static_ways)
        return static_ways

    @cached_property
    def ground(self) -> Terrain:
        loaded = self._load_static_cache()
        if loaded is not None:
            terrain, static_ways = loaded
            self._static_ways = static_ways
            return terrain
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
                base_ways = self._get_static_ways()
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
        static_ways = self._get_static_ways()
        guide = Guide(static_ways, self.ground.marks[self.goals[sector]])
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
            self._get_static_ways()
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
        overrides = getattr(self, '_goal_ball_overrides', None)
        if overrides and sector in overrides:
            return overrides[sector]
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
        prev_backup: _SectorCandidate | None = None
        prev_backup_sector = 0
        self._goal_ball_overrides: dict[int, frozenset[str]] = {}
        try:
            self._terrain_search = True
            self._terrain_search = first <= end and self._needs_material_change(first, sim)
            for sector in range(first, end + 1):
                is_last = (sector == end)
                keep_k = 1 if is_last else beam_width
                next_dir = None if is_last else self._next_sector_dir(sector)
                next_frontier = []
                self._sector_templates = {}
                cur_backup: _SectorCandidate | None = None
                if not is_last and frontier:
                    fastest_in = min(frontier, key=lambda c: c.frame)
                    if fastest_in.sim is not None and hasattr(fastest_in.sim, 'fork'):
                        cur_backup = _SectorCandidate(
                            list(fastest_in.legs), fastest_in.sim.fork(),
                            fastest_in.frame, fastest_in.finished, fastest_in.final_state,
                        )
                tried_entry_balls = {
                    c.final_state.ball for c in frontier if c.final_state.ball
                }
                for entry_idx, entry in enumerate(frontier):
                    assert entry.sim is not None
                    if not race and is_last and next_frontier:
                        entry.close()
                        continue
                    at_checkpoint = bool(entry.legs and entry.legs[-1].sector == sector - 1)
                    if (
                        not race
                        and next_frontier
                        and entry.final_state.ball
                        and any(c.final_state.ball == entry.final_state.ball for c in next_frontier)
                    ):
                        # Fast-solve mode already carries a verified exit for this ball; skip
                        # redundant full-budget beam re-searches of sibling entries.
                        entry.close()
                        continue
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
                if not next_frontier and prev_backup is not None and prev_backup_sector == sector - 1:
                    next_frontier = self._backtrack_sector_ball(
                        sector, prev_backup, tried_entry_balls,
                        tries=tries, seeds=seeds, again_times=again_times,
                        shorten=shorten, sure=sure, race=race,
                        keep_k=keep_k, next_dir=next_dir, shortcuts=shortcuts,
                    )
                if prev_backup is not None:
                    prev_backup.close()
                    prev_backup = None
                if not next_frontier:
                    if cur_backup is not None:
                        cur_backup.close()
                        cur_backup = None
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
                if cur_backup is not None:
                    allowed_cur = self._sector_goal_balls(sector) or frozenset(
                        ('Wood', 'Paper', 'Stone')
                    )
                    got_balls = {c.final_state.ball for c in frontier if c.final_state.ball}
                    if allowed_cur - got_balls:
                        prev_backup = cur_backup
                        prev_backup_sector = sector
                    else:
                        cur_backup.close()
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
            self._goal_ball_overrides = {}
            self._sector_templates = {}
            if prev_backup is not None:
                prev_backup.close()
            for cand in frontier:
                cand.close()
            for cand in next_frontier:
                cand.close()
        solution.shortcut_reports = list(getattr(self, '_shortcut_reports', ()))
        return solution

    def _backtrack_sector_ball(
        self,
        sector: int,
        prev_entry: _SectorCandidate,
        tried_balls: set[str],
        *,
        tries: int,
        seeds: int,
        again_times: int,
        shorten: bool,
        sure: bool,
        race: bool,
        keep_k: int,
        next_dir: tuple[float, float] | None,
        shortcuts: int,
    ) -> list[_SectorCandidate]:
        """Re-solve sector - 1 for an untried legal exit ball when sector fails on tried_balls."""
        prev_sec = sector - 1
        if prev_entry.sim is None or prev_sec < 1:
            return []
        allowed = self._sector_goal_balls(prev_sec) or frozenset(('Wood', 'Paper', 'Stone'))
        plan = self._ball_plan(min_sector=min(prev_sec, getattr(self, '_dp_min_sector', prev_sec)))
        tail = plan.tail_value.get(sector) if plan is not None else None
        alts = sorted(
            allowed - tried_balls,
            key=lambda b: (tail[b] if tail and b in tail else (999, math.inf), b),
        )
        if not alts:
            return []
        prev_goal = self.ground.marks[self.goals[prev_sec - 1]]
        prev_ways = self.ways(self._bodies(prev_entry.sim))
        prev_at_cp = bool(prev_entry.legs and prev_entry.legs[-1].sector == prev_sec - 1)
        prev_dir = self._next_sector_dir(prev_sec)
        for alt in alts:
            chk = Guide(prev_ways, prev_goal, goal_ball=alt)
            chk.start_from(prev_entry.sim.state.at, prev_entry.sim.state.ball)
            if chk.remaining(prev_entry.sim.state.at, prev_entry.sim.state.ball) >= NOWHERE:
                continue
            self.log(f'  backtrack sector {prev_sec} for exit ball {alt} to retry sector {sector}')
            branch = prev_entry.sim.fork()
            alt_exits: list[tuple[Leg, Sim]] = []
            try:
                self._goal_ball_overrides[prev_sec] = frozenset({alt})
                alt_exits = self._find_leg_candidates(
                    prev_sec, branch, prev_at_cp, tries=tries, seeds=seeds,
                    again_times=again_times, shorten=shorten, sure=sure, race=race,
                    keep_k=1, next_dir=prev_dir, shortcuts=0,
                )
            finally:
                self._goal_ball_overrides.pop(prev_sec, None)
                branch.close()
            if not alt_exits:
                continue
            out: list[_SectorCandidate] = []
            for prev_leg, mid_sim in alt_exits:
                try:
                    if mid_sim.state.ball in tried_balls:
                        continue
                    exits = self._find_leg_candidates(
                        sector, mid_sim, True, tries=tries, seeds=seeds,
                        again_times=again_times, shorten=shorten, sure=sure, race=race,
                        keep_k=keep_k, next_dir=next_dir, shortcuts=shortcuts,
                    )
                finally:
                    mid_sim.close()
                for leg, next_game in exits:
                    out.append(_SectorCandidate(
                        legs=prev_entry.legs + [prev_leg, leg],
                        sim=next_game,
                        frame=next_game.state.frame,
                        finished=next_game.state.finished,
                        final_state=next_game.state,
                    ))
            if out:
                return out
        return []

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
        *, probe_tries: int | None = None,
    ):
        """Run search under the preferred terrain guidance, retrying the alternate mode if empty."""
        sim.rebase()  # the earlier sectors' states are no longer searched
        terrain_search = self._terrain_search
        preferred = terrain_search
        if terrain_search and at_checkpoint and self._prefer_regular(sector, sim):
            preferred = False
            self.log('  prefer regular terrain guidance for this sector')
        self._pushers_at_hand_help = self._aids_help = False
        self._inline_no_aids_modes: set[bool] = set()
        self._inline_at_hand_modes: set[bool] = set()
        self._tried_mechs: set[tuple[bool, bool, bool]] = set()
        self._goal_cap: int | None = None
        self._probe_clipped = False
        try:
            # The aids lead: they lower the stacks met before a mechanism first and
            # turn the arms that drop drawbridges.  Where they found nothing to use,
            # these passes are the usual ones.
            self._aids = True
            if probe_tries is not None and probe_tries > 0:
                self._goal_cap = probe_tries
                found = self._terrain_passes(preferred, search)
                self._goal_cap = None
                if found:
                    return found
                if self._probe_clipped:
                    self._inline_no_aids_modes = set()
                    self._inline_at_hand_modes = set()
                    found = self._terrain_passes(preferred, search)
                    if found:
                        return found
            else:
                found = self._terrain_passes(preferred, search)
                if found:
                    return found
            self._aids = False
            if self._aids_help:
                missing = [
                    m for m in (preferred, not preferred)
                    if m not in self._inline_no_aids_modes
                ]
                if missing:
                    # The usual passes, so a sector they solve is solved as before.
                    self.log('  retry without the stack and arm aids')
                    found = self._terrain_passes(preferred, search, modes=missing)
                    if found:
                        return found
            self._terrain_search = preferred
            if self._pushers_at_hand_help and preferred not in self._inline_at_hand_modes:
                self._pushers_at_hand = True
                self.log('  retry pushing frames with the ball at hand')
                return search() or None
            return None
        finally:
            self._pushers_at_hand = self._aids = False
            self._inline_no_aids_modes = set()
            self._inline_at_hand_modes = set()
            self._tried_mechs = set()
            self._goal_cap = None
            self._probe_clipped = False
            self._terrain_search = terrain_search or self._terrain_search

    def _terrain_passes(
        self, preferred: bool, search: Callable[[], object],
        *, modes: list[bool] | None = None,
    ):
        """Search under the preferred terrain guidance, then the alternate."""
        order = (preferred, not preferred) if modes is None else modes
        for idx, mode in enumerate(order):
            self._terrain_search = mode
            if idx > 0 or (modes is not None and mode != preferred):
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
        if race and goal is not seeker.root:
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
            probe_tries=TERRAIN_PROBE_TRIES if tries > TERRAIN_PROBE_TRIES else None,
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
            probe_tries=TERRAIN_PROBE_TRIES if tries > TERRAIN_PROBE_TRIES else None,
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
            if shorter is not goal and goal.sim is not None:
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
        key = (sector, frozenset((there.bodies or {}).keys()))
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
            early_stop=getattr(self, '_early_stop', False) if hasattr(self, 'nmo') else False,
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
        if guide.remaining(start.at, start.ball) < NOWHERE:
            steps = guide.steps(start.at, start.ball, math.inf)
            kinds = ways.kinds
            cur_ball = start.ball
            blocked = False
            for prev_node, node, next_ball, ki in steps:
                kind = kinds[ki]
                base = kind[2] if kind[0] == 'grade' else kind
                at = guide.place(node)
                if base[0] == 'unknown' or (
                    math.hypot(at[0] - goal[0], at[2] - goal[2]) < GOAL_REACH
                    and abs(at[1] - goal[1]) < GOAL_REACH
                ):
                    blocked = True
                    break
                if cur_ball in TOP_SPEED:
                    if (
                        len(base) >= 2 and base[0] in ('ride', 'push')
                        and mechanism_step_penalty(base[0], base[1], cur_ball) >= 800.0
                    ):
                        blocked = True
                        break
                    top_p = ways.on_top.get(node) or ways.on_top.get(prev_node)
                    if top_p and mechanism_step_penalty('ride', part_kind(top_p), cur_ball) >= 800.0:
                        blocked = True
                        break
                    way_p = ways.in_way.get(node)
                    if way_p and mechanism_step_penalty('push', part_kind(way_p), cur_ball) >= 800.0:
                        blocked = True
                        break
                cur_ball = next_ball
            if not blocked:
                return slide
        return replace(slide, ball=None)

    @staticmethod
    def _mechanism_module(
        objective: (
            PressSwitch | SlidePusher | DropBridge | FlipFlaps | TipSeesaw | RaiseLift | ClearFan
            | SurfBall | ClimbHelix | RideRaft | EscortChute | EscortConvoy | LowerStack
        ),
    ) -> str:
        if isinstance(objective, PressSwitch):
            part = objective.switch.part
        elif isinstance(
            objective,
            (
                DropBridge, FlipFlaps, TipSeesaw, RaiseLift, ClearFan,
                SurfBall, ClimbHelix, RideRaft, EscortChute, EscortConvoy, LowerStack,
            ),
        ):
            part = objective.part
        else:
            part = objective.pusher.part
        return part.split(':', 1)[0]

    @staticmethod
    def _pick_heavy_ball(
        ways: Ways, start: State, approach: Point3, *, stone_bias: float = 40.0,
    ) -> str | None:
        """Choose Stone or Wood preferring clean paths without breaks, hazards, or hard flights."""
        kinds = ways.kinds

        def score(doubt: float) -> list[tuple[bool, bool, bool, float, int, str]]:
            out: list[tuple[bool, bool, bool, float, int, str]] = []
            ft = ways.forward_tree(start.at, start.ball, flight_doubt=doubt)
            for order_i, mat in enumerate(('Stone', 'Wood')):
                rem = ft.cost(approach, goal_ball=mat) if ft is not None else math.inf
                if math.isfinite(rem):
                    if rem >= NOWHERE:
                        continue
                    steps = ft.steps_to(approach, goal_ball=mat)
                else:
                    g = Guide(ways, approach, goal_ball=mat, flight_doubt=doubt)
                    g.start_from(start.at, start.ball)
                    rem = g.remaining(start.at, start.ball)
                    if rem >= NOWHERE:
                        continue
                    steps = g.steps(start.at, start.ball, math.inf)
                has_unknown = False
                has_hazard = False
                has_doubted = False
                cur_ball = start.ball
                for prev_node, next_node, next_ball, kind_idx in steps:
                    kind = kinds[kind_idx]
                    base = kind[2] if kind[0] == 'grade' else kind
                    if base[0] == 'unknown':
                        has_unknown = True
                    elif cur_ball in TOP_SPEED:
                        if len(base) >= 2 and base[0] in ('ride', 'push'):
                            if mechanism_step_penalty(base[0], base[1], cur_ball) >= 800.0:
                                has_hazard = True
                        elif base[0] == 'flight' and base[1] > TOP_SPEED[cur_ball] + 1e-9:
                            has_doubted = True
                        # Also check on_top/in_way directly so regular() mode still sees fragile decks.
                        if not has_hazard:
                            top_p = ways.on_top.get(next_node) or ways.on_top.get(prev_node)
                            if top_p and mechanism_step_penalty('ride', part_kind(top_p), cur_ball) >= 800.0:
                                has_hazard = True
                            way_p = ways.in_way.get(next_node)
                            if way_p and mechanism_step_penalty('push', part_kind(way_p), cur_ball) >= 800.0:
                                has_hazard = True
                    cur_ball = next_ball
                adj = rem - (stone_bias if mat == 'Stone' else 0.0)
                out.append((has_unknown, has_hazard, has_doubted, adj, order_i, mat))
            return out

        ranked = score(DOUBT)
        if not ranked:
            return None
        if len(ranked) > 1 and all(item[2] for item in ranked):
            # When both balls initially pick a mildly-doubted flight shortcut, re-rank with
            # steep flight doubt to expose safer rolling detours and fragile decks (e.g. M29).
            safe = score(50000.0)
            if safe:
                ranked = safe
        return min(ranked)[-1]

    def _fan_blockers(
        self, there: State, start: State, loose: dict[int, SceneObject], ways: Ways,
    ) -> list[ClearFan]:
        """Collect lowest loose P_Box / P_Ball_Stone sitting on a fan column (blocked lift)."""
        bodies = there.bodies or {}
        if not self.fans or not loose:
            return []
        found: list[ClearFan] = []
        for fan in self.fans:
            fx = 0.5 * (fan.low[0] + fan.high[0])
            fz = 0.5 * (fan.low[2] + fan.high[2])
            fy = fan.low[1]
            x0, x1 = fan.low[0] - BALL_UP, fan.high[0] + BALL_UP
            z0, z1 = fan.low[2] - BALL_UP, fan.high[2] + BALL_UP
            on_fan: list[tuple[float, int, SceneObject]] = []
            for body, part in loose.items():
                if body not in bodies:
                    continue
                if not part_kind(part.name).startswith(FAN_BLOCKER_PREFIXES):
                    continue
                bx, by, bz = bodies[body][1]
                if x0 <= bx <= x1 and z0 <= bz <= z1 and fy - 2 * BALL_UP <= by <= fan.high[1] + 2.0:
                    on_fan.append((by, body, part))
            if not on_fan:
                continue
            _, body, part = min(on_fan, key=lambda item: item[0])
            best_app: tuple[float, Point3, tuple[float, float], str] | None = None
            for dx, dz in ((1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)):
                for back in (7.5, 10.5, 13.5):
                    probe = (fx - back * dx, fy, fz - back * dz)
                    node = nearest(ways.ground, probe, 3)
                    if node is None:
                        continue
                    at = ways.place(node)
                    if math.hypot(at[0] - probe[0], at[2] - probe[2]) > 3.5 or abs(at[1] - fy) > 4.5:
                        continue
                    mat = self._pick_heavy_ball(ways, start, at, stone_bias=0.0)
                    if mat is None:
                        continue
                    ft = ways.forward_tree(start.at, start.ball)
                    rem = ft.cost(at, goal_ball=mat) if ft is not None else math.inf
                    if not math.isfinite(rem):
                        g = Guide(ways, at, goal_ball=mat)
                        g.start_from(start.at, start.ball)
                        rem = g.remaining(start.at, start.ball)
                    if best_app is None or rem < best_app[0]:
                        best_app = (rem, at, (dx, dz), mat)
                    break
            if best_app is not None:
                _, at, towards, mat = best_app
                found.append(ClearFan(part.name, body, (fx, fy, fz), at, towards, material=mat))
        return found

    def _flaps(
        self, there: State, start: State, loose: dict[int, SceneObject], ways: Ways,
    ) -> list[FlipFlaps]:
        """Collect P_Modul_19 two-way stopper flaps with an upright flap reachable by Stone/Wood."""
        turns = there.turns or {}
        bodies = there.bodies or {}
        axes_by_mod: dict[str, tuple[float, float]] = {}
        for part in loose.values():
            if part_kind(part.name) != 'P_Modul_19_Axis':
                continue
            pts = [p for t in part.triangles for p in t.points]
            if not pts:
                continue
            sx = max(p[0] for p in pts) - min(p[0] for p in pts)
            sz = max(p[2] for p in pts) - min(p[2] for p in pts)
            mod = part.name.split(':', 1)[0]
            axes_by_mod[mod] = (1.0, 0.0) if sx >= sz else (0.0, 1.0)
        found: list[FlipFlaps] = []
        for body, part in loose.items():
            if part_kind(part.name) != 'P_Modul_19_Flaps':
                continue
            init_axes = turns.get(body)
            body_info = bodies.get(body)
            if init_axes is None or len(init_axes) < 9 or body_info is None:
                continue
            cx, cy, cz = body_info[1]
            pts = [p for t in part.triangles for p in t.points]
            if not pts:
                continue
            upright = [p for p in pts if p[1] > cy + 2.5]
            if not upright:
                continue
            ux = sum(p[0] for p in upright) / len(upright)
            uz = sum(p[2] for p in upright) / len(upright)
            mod = part.name.split(':', 1)[0]
            ax_vec = axes_by_mod.get(mod)
            if ax_vec is None:
                dx_u, dz_u = ux - cx, uz - cz
                ln = math.hypot(dx_u, dz_u)
                if ln < 1.0:
                    continue
                ax_vec = (dx_u / ln, dz_u / ln)
            ax, az = ax_vec
            px, pz = -az, ax  # perpendicular to axle, across the road
            # Flat flap sits on the opposite end of the axle at y ~= cy; tipping the upright
            # flap away from the flat flap's lever arm lifts the flat flap and bridges the gap.
            u_along = (ux - cx) * ax + (uz - cz) * az
            flat = [
                p for p in pts
                if abs(p[1] - cy) < 2.0 and ((p[0] - cx) * ax + (p[2] - cz) * az) * u_along < -1.0
            ]
            if not flat:
                continue
            fx = sum(p[0] for p in flat) / len(flat)
            fz = sum(p[2] for p in flat) / len(flat)
            lever = (fx - cx) * px + (fz - cz) * pz
            if abs(lever) < 0.5:
                continue
            sign = 1.0 if lever < 0.0 else -1.0
            towards = (sign * px, sign * pz)
            # Snap flap base onto the axle line at the upright flap's station along the axle.
            flap_at = (cx + u_along * ax, cy, cz + u_along * az)
            probe = FlipFlaps(part.name, body, flap_at, towards, tuple(init_axes[:9]))
            app_node = nearest(ways.ground, probe.approach, 3)
            if app_node is None or math.hypot(
                ways.place(app_node)[0] - probe.approach[0],
                ways.place(app_node)[2] - probe.approach[2],
            ) > 4.0:
                continue
            mat = self._pick_heavy_ball(ways, start, probe.approach)
            if mat is None:
                continue
            found.append(replace(probe, material=mat))
        return found

    def _seesaws(
        self,
        sector: int,
        there: State,
        start: State,
        loose: dict[int, SceneObject],
        ways: Ways,
        targets: list[tuple[Point3, str | None]] | None = None,
    ) -> list[TipSeesaw]:
        """Collect tilted P_Modul_30 free-hinge seesaws blocking a route at their high end."""
        turns = there.turns or {}
        bodies = there.bodies or {}
        if not turns or not bodies or not any(
            part_kind(part.name) == 'P_Modul_30_Wippe' for part in loose.values()
        ):
            return []
        goal = self.ground.marks[self.goals[sector - 1]]
        check_targets = targets if targets is not None else [(goal, None)]
        blocked_pts: list[Point3] = []
        cand_ways_list = (ways,) if not ways.terrain_search else (ways, ways.regular())
        ft_pairs = [(cw, cw.forward_tree(start.at, start.ball)) for cw in cand_ways_list]
        for tgt, tgt_ball in check_targets:
            for cand_ways, ft in ft_pairs:
                if ft is not None and math.isfinite(ft.cost(tgt, goal_ball=tgt_ball)):
                    continue
                g = Guide(cand_ways, tgt, goal_ball=tgt_ball)
                g.start_from(start.at, start.ball)
                if g.remaining(start.at, start.ball) >= NOWHERE:
                    continue
                for u, v, _, k in g.steps(start.at, start.ball, math.inf):
                    if cand_ways.kinds[k] == ('unknown', 'P_Modul_30_Wippe'):
                        pu, pv = cand_ways.place(u), cand_ways.place(v)
                        if pv[1] - pu[1] > MOST_RISE:
                            blocked_pts.append(pu)
                            blocked_pts.append(pv)
        need_balls = {tb for _, tb in check_targets if tb is not None}
        if not blocked_pts and not need_balls:
            return []
        trafo_clusters: dict[tuple[str, int, int], Point3] = {}
        if need_balls:
            for tnode, tball in ways.targets.items():
                if tball not in need_balls:
                    continue
                tp = ways.place(tnode)
                tkey = (tball, round(tp[0] / 8.0), round(tp[2] / 8.0))
                if tkey not in trafo_clusters:
                    trafo_clusters[tkey] = tp
        found: list[TipSeesaw] = []
        for body, part in loose.items():
            if part_kind(part.name) != 'P_Modul_30_Wippe':
                continue
            init_axes = turns.get(body)
            body_info = bodies.get(body)
            if init_axes is None or len(init_axes) < 9 or body_info is None:
                continue
            pts = [p for t in part.triangles for p in t.points]
            if not pts:
                continue
            cx, cy, cz = body_info[1]
            on_blocked = any(math.dist(bp, (cx, cy, cz)) <= 16.0 for bp in blocked_pts)
            if not on_blocked and not trafo_clusters:
                continue
            # Identify low and high ends along the plank's horizontal long axis.
            ys = [p[1] for p in pts]
            y_lo, y_hi = min(ys), max(ys)
            if y_hi - y_lo < 1.5:
                continue
            lo_seed = [p for p in pts if p[1] <= y_lo + 0.8]
            hi_seed = [p for p in pts if p[1] >= y_hi - 0.8]
            sx = sum(p[0] for p in hi_seed) / len(hi_seed) - sum(p[0] for p in lo_seed) / len(lo_seed)
            sz = sum(p[2] for p in hi_seed) / len(hi_seed) - sum(p[2] for p in lo_seed) / len(lo_seed)
            slen = math.hypot(sx, sz)
            if slen < 4.0:
                continue
            dx, dz = sx / slen, sz / slen
            projs = [(p[0] - cx) * dx + (p[2] - cz) * dz for p in pts]
            u_min, u_max = min(projs), max(projs)
            if u_max - u_min < 8.0:
                continue
            lo_end = [p for p, u in zip(pts, projs) if u <= u_min + 1.5]
            hi_end = [p for p, u in zip(pts, projs) if u >= u_max - 1.5]
            lmx = sum(p[0] for p in lo_end) / len(lo_end)
            lmy = sum(p[1] for p in lo_end) / len(lo_end)
            lmz = sum(p[2] for p in lo_end) / len(lo_end)
            hmx = sum(p[0] for p in hi_end) / len(hi_end)
            hmy = sum(p[1] for p in hi_end) / len(hi_end)
            hmz = sum(p[2] for p in hi_end) / len(hi_end)
            vx, vy, vz = hmx - lmx, hmy - lmy, hmz - lmz
            vlen = math.sqrt(vx * vx + vy * vy + vz * vz)
            if vlen < 6.0 or vy / vlen < 0.08:
                continue
            vx, vy, vz = vx / vlen, vy / vlen, vz / vlen
            w = init_axes[:9]
            local_axis = (
                vx * w[0] + vy * w[1] + vz * w[2],
                vx * w[3] + vy * w[4] + vz * w[5],
                vx * w[6] + vy * w[7] + vz * w[8],
            )
            low_at = (lmx, max(p[1] for p in lo_end), lmz)
            high_at = (hmx, max(p[1] for p in hi_end), hmz)
            # Prefer Wood when reachable so Paper/Wood sectors do not hunt far for Stone.
            probe = TipSeesaw(part.name, body, low_at, high_at, (dx, dz), local_axis)
            if probe.reached(start):
                continue
            app_node = nearest(ways.ground, probe.approach, 3)
            if app_node is None or math.hypot(
                ways.place(app_node)[0] - probe.approach[0],
                ways.place(app_node)[2] - probe.approach[2],
            ) > 4.0:
                continue
            mat = self._pick_heavy_ball(ways, start, probe.approach, stone_bias=-40.0)
            if mat is None:
                continue
            trafo_island = False
            if not on_blocked:
                # Tip a seesaw leading onto a transformer island whose return as the
                # requested target ball is blocked until the plank is latched down.
                land = (high_at[0] + 4.0 * dx, low_at[1], high_at[2] + 4.0 * dz)
                ft_land = ways.forward_tree(land, mat)
                ft_app_mat = ways.forward_tree(probe.approach, mat)
                for (tball, _, _), tp in trafo_clusters.items():
                    if tball == mat:
                        continue
                    if (
                        abs(tp[1] - low_at[1]) > 6.0
                        or math.hypot(tp[0] - high_at[0], tp[2] - high_at[2]) > 36.0
                        or (tp[0] - cx) * dx + (tp[2] - cz) * dz <= 0.0
                    ):
                        continue
                    rem_to_t = ft_land.cost(tp) if ft_land is not None else math.inf
                    if not math.isfinite(rem_to_t):
                        g_to_t = Guide(ways, tp, goal_ball=None)
                        g_to_t.start_from(land, mat)
                        rem_to_t = g_to_t.remaining(land, mat)
                    if rem_to_t >= 80.0:
                        continue
                    ft_tp = ways.forward_tree(tp, tball)
                    rem_ret = (
                        ft_tp.cost(probe.approach, goal_ball=tball)
                        if ft_tp is not None else math.inf
                    )
                    if not math.isfinite(rem_ret):
                        g_ret = Guide(ways, probe.approach, goal_ball=tball)
                        g_ret.start_from(tp, tball)
                        rem_ret = g_ret.remaining(tp, tball)
                    if rem_ret <= 500.0:
                        continue
                    ft_app_tb = ways.forward_tree(probe.approach, tball)
                    for tgt, tgt_ball in check_targets:
                        if tgt_ball != tball:
                            continue
                        rem_tb = (
                            ft_app_tb.cost(tgt, goal_ball=tball)
                            if ft_app_tb is not None else math.inf
                        )
                        g_tgt: Guide | None = None
                        if not math.isfinite(rem_tb):
                            g_tgt = Guide(ways, tgt, goal_ball=tball)
                            g_tgt.start_from(probe.approach, tball)
                            rem_tb = g_tgt.remaining(probe.approach, tball)
                        if rem_tb >= NOWHERE:
                            continue
                        rem_mat = (
                            ft_app_mat.cost(tgt, goal_ball=tball)
                            if ft_app_mat is not None else math.inf
                        )
                        if not math.isfinite(rem_mat):
                            if g_tgt is None:
                                g_tgt = Guide(ways, tgt, goal_ball=tball)
                            g_tgt.start_from(probe.approach, mat)
                            rem_mat = g_tgt.remaining(probe.approach, mat)
                        if rem_mat > rem_tb + 200.0:
                            trafo_island = True
                            break
                    if trafo_island:
                        break
                if not trafo_island:
                    continue
            found.append(replace(probe, material=mat, through=trafo_island))
        return found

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
            mat = self._pick_heavy_ball(ways, start, probe.approach)
            if mat is None:
                continue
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
        ft = ways.forward_tree(start.at, start.ball)
        for idx, mech in enumerate(mechanisms):
            rem = ft.cost(mech.approach, goal_ball=mech.material) if ft is not None else math.inf
            if math.isfinite(rem):
                steps = ft.steps_to(mech.approach, goal_ball=mech.material)
            else:
                guide = Guide(ways, mech.approach, goal_ball=mech.material)
                guide.start_from(start.at, start.ball)
                rem = guide.remaining(start.at, start.ball)
                steps = guide.steps(start.at, start.ball, math.inf)
            keys.append((rem, math.dist(mech.approach, start.at), idx))
            touched: set[str] = set()
            for prev, node, _, _ in steps:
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

    def _surf_balls(
        self, there: State, loose: dict[int, SceneObject], ways: Ways,
    ) -> list[SurfBall]:
        """Detect loose Paper balls on lower twin rails launched from a fan onto a higher exit."""
        bodies = there.bodies or {}
        fans = getattr(self, 'fans', ()) or ()
        if not bodies or not fans:
            return []
        layers = ways.ground.layers
        rails = ways.ground.rails
        spans = ways.ground.spans or {}
        found: list[SurfBall] = []
        for body, part in loose.items():
            if body not in bodies or not part_kind(part.name).startswith('P_Ball_Paper'):
                continue
            px, py, pz = bodies[body][1]
            pb_ci, pb_cj = math.floor(px / CELL), math.floor(pz / CELL)
            base_h = None
            for di in range(-1, 2):
                for dj in range(-1, 2):
                    for h in layers.get((pb_ci + di, pb_cj + dj), ()):
                        if abs(h - (py - BALL_UP)) <= 2.5:
                            if base_h is None or abs(h - (py - BALL_UP)) < abs(base_h - (py - BALL_UP)):
                                base_h = h
            if base_h is None:
                continue
            matched: SurfBall | None = None
            for ff in fans:
                fx = 0.5 * (ff.low[0] + ff.high[0])
                fz = 0.5 * (ff.low[2] + ff.high[2])
                if ff.high[1] <= py + 8.0 or ff.low[1] > py + 4.0:
                    continue
                for dx, dz in ((1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)):
                    dist = (px - fx) * dx + (pz - fz) * dz
                    perp = -(px - fx) * dz + (pz - fz) * dx
                    if not (8.0 <= dist <= 28.0 and abs(perp) <= 3.5):
                        continue
                    prev_h = base_h
                    end_s = 0
                    end_h = base_h
                    narrow_steps = 0
                    rail_trace: dict[int, float] = {0: base_h}
                    gap = 0
                    for s in range(2, 142):
                        best_h = None
                        for lat in (-1, 0, 1):
                            ci = math.floor((px + s * dx - lat * dz) / CELL)
                            cj = math.floor((pz + s * dz + lat * dx) / CELL)
                            for h in layers.get((ci, cj), ()):
                                if prev_h - 1.2 <= h <= prev_h + 0.5:
                                    if best_h is None or abs(h - prev_h) < abs(best_h - prev_h):
                                        best_h = h
                        if best_h is None:
                            gap += 1
                            if gap > 2:
                                break
                            continue
                        # Stop if lower track widens into a flat road or disappears beneath an upper deck.
                        width_cnt = sum(
                            1 for lat in range(-3, 4)
                            if any(
                                abs(h - best_h) <= 1.0
                                for h in layers.get(
                                    (math.floor((px + s * dx - lat * dz) / CELL),
                                     math.floor((pz + s * dz + lat * dx) / CELL)),
                                    (),
                                )
                            )
                        )
                        if s >= 6 and width_cnt <= 3:
                            narrow_steps += 1
                        gap = 0
                        prev_h = best_h
                        end_s = s
                        end_h = best_h
                        rail_trace[s] = best_h
                    if end_s < 25 or narrow_steps < int(0.6 * (end_s - 4)):
                        continue
                    # Require upper side-guard tubes flanking both sides of the lower rail.
                    left_ok = right_ok = False
                    for s in range(6, min(end_s - 4, 48), 4):
                        rh = rail_trace.get(s)
                        if rh is None:
                            continue
                        for side_sign in (-1, 1):
                            for lat in (2, 3, 4):
                                ci = math.floor((px + s * dx - side_sign * lat * dz) / CELL)
                                cj = math.floor((pz + s * dz + side_sign * lat * dx) / CELL)
                                for lo, hi in spans.get((ci, cj), ()):
                                    if hi > rh + 2.0 and lo < rh + 8.5:
                                        if side_sign < 0:
                                            left_ok = True
                                        else:
                                            right_ok = True
                    if not (left_ok and right_ok):
                        continue
                    # Require an upper catch/landing floor higher than the lower rail's dead end,
                    # widening into a solid >=4-cell flat deck beyond the drop.
                    land_s = None
                    land_h = None
                    for s in range(end_s, end_s + 22):
                        ci = math.floor((px + s * dx) / CELL)
                        cj = math.floor((pz + s * dz) / CELL)
                        for h in layers.get((ci, cj), ()):
                            if (ci, cj, h) not in rails and end_h + 1.5 < h <= end_h + 7.0:
                                w_land = sum(
                                    1 for lat in range(-3, 4)
                                    if any(
                                        abs(hh - h) <= 1.2
                                        for hh in layers.get(
                                            (math.floor((px + s * dx - lat * dz) / CELL),
                                             math.floor((pz + s * dz + lat * dx) / CELL)),
                                            (),
                                        )
                                    )
                                )
                                if w_land >= 4:
                                    land_s = s
                                    land_h = h
                                    break
                        if land_s is not None:
                            break
                    if land_s is None or land_h is None:
                        continue
                    roll_s = land_s
                    for s in range(land_s + 1, land_s + 26):
                        ci = math.floor((px + s * dx) / CELL)
                        cj = math.floor((pz + s * dz) / CELL)
                        hs = layers.get((ci, cj), ())
                        if any(abs(h - land_h) <= 2.5 for h in hs):
                            roll_s = s
                        else:
                            break
                    fci, fcj = math.floor(fx / CELL), math.floor(fz / CELL)
                    fhs = layers.get((fci, fcj), ())
                    fan_y = min(
                        (h for h in fhs if ff.low[1] - 4.0 <= h <= ff.low[1] + 4.0),
                        key=lambda h: abs(h - ff.low[1]),
                        default=ff.low[1],
                    )
                    matched = SurfBall(
                        part=part.name,
                        body=body,
                        fan_at=(fx, fan_y, fz),
                        pb_start=(px, py, pz),
                        axis=(dx, dz),
                        drop_s=float(end_s),
                        land_at=(px + roll_s * dx, land_h, pz + roll_s * dz),
                    )
                    break
                if matched is not None:
                    break
            if matched is not None:
                found.append(matched)
        return found

    def _helices(self, sector: int, start: State, ways: Ways) -> list[ClimbHelix]:
        """Detect vertical multi-turn climbing spiral rail towers leading toward the sector goal."""
        layers = ways.ground.layers
        rails = ways.ground.rails
        deep = [cell for cell, hs in layers.items() if len(hs) >= 6]
        if len(deep) < 12:
            return []
        goal = self.ground.marks[self.goals[sector - 1]]
        seen: set[tuple[int, int]] = set()
        found: list[ClimbHelix] = []
        for seed in deep:
            if seed in seen:
                continue
            comp: list[tuple[int, int]] = []
            stack = [seed]
            seen.add(seed)
            while stack:
                u = stack.pop()
                comp.append(u)
                for v in deep:
                    if v not in seen and abs(u[0] - v[0]) <= 10 and abs(u[1] - v[1]) <= 10:
                        seen.add(v)
                        stack.append(v)
            if len(comp) < 12:
                continue
            dhs = sorted(
                b - a for c in comp for a, b in zip(layers[c], layers[c][1:])
                if 1.5 <= b - a <= 12.0
            )
            if len(dhs) < 20:
                continue
            pitch = dhs[len(dhs) // 2]
            if not (2.0 <= pitch <= 10.0):
                continue
            if sum(1 for d in dhs if abs(d - pitch) <= 0.75) < 0.6 * len(dhs):
                continue
            # Fit ring center weighted by vertical coil depth (and algebraic circle fit).
            max_n = max(len(layers[c]) for c in comp)
            core = [c for c in comp if len(layers[c]) >= max(6, max_n - 3)] or comp
            cxs = [c[0] + 0.5 for c in core]
            czs = [c[1] + 0.5 for c in core]
            cx = sum(cxs) / len(cxs)
            cz = sum(czs) / len(czs)
            if len(core) >= 6:
                a_mat = [[2.0 * (x - cx), 2.0 * (z - cz), 1.0] for x, z in zip(cxs, czs)]
                b_vec = [(x - cx) ** 2 + (z - cz) ** 2 for x, z in zip(cxs, czs)]
                ata = [[sum(a_mat[r][i] * a_mat[r][j] for r in range(len(core))) for j in range(3)] for i in range(3)]
                atb = [sum(a_mat[r][i] * b_vec[r] for r in range(len(core))) for i in range(3)]
                # 3x3 Cramer's rule
                def _det3(m: list[list[float]]) -> float:
                    return (
                        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
                        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
                    )
                det = _det3(ata)
                if abs(det) > 1e-6:
                    dx_c = _det3([[atb[r] if j == 0 else ata[r][j] for j in range(3)] for r in range(3)]) / det
                    dz_c = _det3([[atb[r] if j == 1 else ata[r][j] for j in range(3)] for r in range(3)]) / det
                    if math.hypot(dx_c, dz_c) <= 3.0:
                        cx += dx_c
                        cz += dz_c
            xs = [c[0] + 0.5 for c in comp]
            zs = [c[1] + 0.5 for c in comp]
            radii = sorted(math.hypot(x - cx, z - cz) for x, z in zip(xs, zs))
            radius = radii[len(radii) // 2]
            if not (2.5 <= radius <= 12.0):
                continue
            if sum(1 for r in radii if abs(r - radius) <= 2.2) < 0.75 * len(radii):
                continue
            all_y = sorted(h for c in comp for h in layers[c])
            y_bot, y_top = all_y[0], all_y[-1]
            if y_top - y_bot < 4.0 * pitch:
                continue
            if goal[1] < y_top - 3.0 * pitch or math.hypot(goal[0] - cx, goal[2] - cz) > 120.0:
                continue
            # Vote on CCW (+1) vs CW (-1) climb winding from adjacent mid-height ring cells.
            y_mid = 0.5 * (y_bot + y_top)
            ring_pts = [
                (
                    math.atan2(c[1] + 0.5 - cz, c[0] + 0.5 - cx),
                    [h for h in layers[c] if abs(h - y_mid) <= 1.2 * pitch],
                )
                for c in comp
            ]
            ring_pts = [(a, hs) for a, hs in ring_pts if hs]
            votes = 0.0
            for idx_a, (a1, hs1) in enumerate(ring_pts):
                for a2, hs2 in ring_pts[idx_a + 1:]:
                    da = (a2 - a1 + math.pi) % (2.0 * math.pi) - math.pi
                    if not (0.15 <= abs(da) <= 0.85):
                        continue
                    best_dh = None
                    for h1 in hs1:
                        for h2 in hs2:
                            dh = h2 - h1
                            if abs(dh) < 0.45 * pitch and (best_dh is None or abs(dh) < abs(best_dh)):
                                best_dh = dh
                    if best_dh is not None and abs(best_dh) > 0.05:
                        votes += 1.0 if (best_dh * da) > 0.0 else -1.0
            if abs(votes) < 5.0:
                continue
            winding = 1.0 if votes > 0.0 else -1.0
            # Locate bottom entry platform outside the ring whose tangent matches winding.
            best_entry: tuple[float, Point3, tuple[float, float]] | None = None
            ci0, cj0 = math.floor(cx / CELL), math.floor(cz / CELL)
            span = int(radius) + 22
            for ci in range(ci0 - span, ci0 + span + 1):
                for cj in range(cj0 - span, cj0 + span + 1):
                    px, pz = (ci + 0.5) * CELL, (cj + 0.5) * CELL
                    dist = math.hypot(px - cx, pz - cz)
                    if not (radius + 6.0 <= dist <= radius + 22.0):
                        continue
                    for h in layers.get((ci, cj), ()):
                        if (ci, cj, h) in rails or not (y_bot - 4.0 <= h <= y_bot + 6.0):
                            continue
                        # Count nearby flat floor cells and rail corridor steps toward the ring.
                        open_cnt = sum(
                            1 for di in (-1, 0, 1) for dj in (-1, 0, 1)
                            if any(
                                (ci + di, cj + dj, hh) not in rails and abs(hh - h) <= 1.0
                                for hh in layers.get((ci + di, cj + dj), ())
                            )
                        )
                        if open_cnt < 5:
                            continue
                        # Tangent point on circle (cx, cz, radius) approached with winding sign.
                        base_ang = math.atan2(pz - cz, px - cx)
                        alpha = math.acos(max(-1.0, min(1.0, radius / dist)))
                        tang_ang = base_ang + winding * alpha
                        rx = cx + radius * math.cos(tang_ang)
                        rz = cz + radius * math.sin(tang_ang)
                        seg_len = math.hypot(rx - px, rz - pz)
                        if seg_len < 4.0:
                            continue
                        rail_hits = 0
                        steps_n = max(4, int(seg_len))
                        for k in range(1, steps_n):
                            t = k / steps_n
                            si = math.floor((px + t * (rx - px)) / CELL)
                            sj = math.floor((pz + t * (rz - pz)) / CELL)
                            if any(
                                (si + di, sj + dj, hh) in rails and y_bot - 4.0 <= hh <= y_bot + 6.0
                                for di in (-1, 0, 1) for dj in (-1, 0, 1)
                                for hh in layers.get((si + di, sj + dj), ())
                            ):
                                rail_hits += 1
                        score = rail_hits / steps_n
                        if score < 0.35:
                            continue
                        key = score * 100.0 - abs(dist - (radius + 11.0)) + 0.5 * open_cnt
                        if best_entry is None or key > best_entry[0]:
                            best_entry = (key, (px, h, pz), (rx, rz))
            if best_entry is None:
                continue
            _, entry_at, ring_at = best_entry
            # Snap entry_at and ring_at laterally onto the lowest twin-rail trough centerline.
            edx, edz = ring_at[0] - entry_at[0], ring_at[1] - entry_at[2]
            elen = math.hypot(edx, edz) or 1.0
            eux, euz = edx / elen, edz / elen
            epx, epz = -euz, eux
            trough_offs: list[float] = []
            for frac in (0.25, 0.4, 0.55, 0.7, 0.85, 1.0):
                bx = entry_at[0] + frac * edx
                bz = entry_at[2] + frac * edz
                low_pt: tuple[float, float] | None = None
                for off in (-3.0, -2.0, -1.0, 0.0, 1.0, 2.0, 3.0):
                    si = math.floor((bx + off * epx) / CELL)
                    sj = math.floor((bz + off * epz) / CELL)
                    for h in layers.get((si, sj), ()):
                        if y_bot - 4.0 <= h <= y_bot + 4.0:
                            if low_pt is None or h < low_pt[0]:
                                low_pt = (h, off)
                if low_pt is not None:
                    trough_offs.append(low_pt[1])
            if trough_offs:
                trough_offs.sort()
                med_off = trough_offs[len(trough_offs) // 2]
                entry_at = (entry_at[0] + med_off * epx, entry_at[1], entry_at[2] + med_off * epz)
                ring_at = (ring_at[0] + med_off * epx, ring_at[1] + med_off * epz)
            # Confirm entry cannot already roll smoothly to goal without an unknown break.
            g_chk = Guide(ways, goal, goal_ball=None)
            g_chk.start_from(entry_at, 'Wood')
            chk_steps = g_chk.steps(entry_at, 'Wood', math.inf)
            if not any(ways.kinds[k][0] == 'unknown' for _, _, _, k in chk_steps):
                continue
            mat = self._pick_heavy_ball(ways, start, entry_at, stone_bias=-40.0) or 'Wood'
            # Build exit path along the high deck heading toward the sector goal.
            ex_dir_x, ex_dir_z = goal[0] - cx, goal[2] - cz
            ex_len = math.hypot(ex_dir_x, ex_dir_z) or 1.0
            ex_ux, ex_uz = ex_dir_x / ex_len, ex_dir_z / ex_len
            tang_ex = math.atan2(ex_uz, ex_ux) - winding * (0.5 * math.pi)
            sx_e = cx + radius * math.cos(tang_ex)
            sz_e = cz + radius * math.sin(tang_ex)
            mid_1 = (sx_e + ex_ux * max(10.0, ex_len * 0.45), sz_e + ex_uz * max(10.0, ex_len * 0.45))
            exit_path = (
                (round(mid_1[0], 2), round(mid_1[1], 2)),
                (round(goal[0], 2), round(goal[2], 2)),
            )
            exit_y = min(y_top, goal[1] + 0.5)
            found.append(ClimbHelix(
                part=f'Helix_{round(cx)}_{round(cz)}',
                center=(cx, cz),
                radius=radius,
                pitch=pitch,
                winding=winding,
                entry_at=entry_at,
                ring_at=ring_at,
                exit_y=exit_y,
                exit_path=exit_path,
                material=mat,
            ))
        return found

    @staticmethod
    def _probe_key_axes(sim: Sim) -> dict[tuple[int, int], int]:
        """Map cardinal world directions (dx, dz) to single-key bitmasks on the live camera."""
        default = {(0, -1): UP, (0, 1): DOWN, (1, 0): LEFT, (-1, 0): RIGHT}
        base_v = sim.state.velocity
        br = sim.fork()
        try:
            st = br.run(f'step 6 {UP}')
        finally:
            br.close()
        dvx, dvz = st.velocity[0] - base_v[0], st.velocity[2] - base_v[2]
        if math.hypot(dvx, dvz) < 1e-3:
            return default
        if abs(dvz) >= abs(dvx):
            u = (0, -1 if dvz < 0 else 1)
        else:
            u = (-1 if dvx < 0 else 1, 0)
        d = (-u[0], -u[1])
        # Probe LEFT to get exact horizontal handedness.
        br2 = sim.fork()
        try:
            st2 = br2.run(f'step 6 {LEFT}')
        finally:
            br2.close()
        lvx, lvz = st2.velocity[0] - base_v[0], st2.velocity[2] - base_v[2]
        if abs(lvx) >= abs(lvz):
            l_dir = (1 if lvx > 0 else -1, 0)
        else:
            l_dir = (0, 1 if lvz > 0 else -1)
        if l_dir in (u, d):
            return default
        r_dir = (-l_dir[0], -l_dir[1])
        return {u: UP, d: DOWN, l_dir: LEFT, r_dir: RIGHT}

    def _run_surf(self, obj: SurfBall, entry: Sim) -> tuple[list[str], Sim] | None:
        """Closed-loop 1-frame PD controller launching from a fan and surfing a loose Paper ball."""
        fx, _, fz = obj.fan_at
        dx, dz = obj.axis
        adx, adz = int(round(dx)), int(round(dz))
        px_dir = (-adz, adx)
        base_deaths = entry.state.deaths
        prep_cmds: list[str] = []
        hover = entry.fork()
        try:
            st = hover.state
            if math.hypot(st.at[0] - fx, st.at[2] - fz) > 1.2:
                cmd = f'steer 160 0 {fx:.2f},{fz:.2f},,precision'
                st = hover.run(cmd)
                prep_cmds.append(cmd)
                if st.deaths > base_deaths or st.ball != obj.material:
                    return None
            # Float up into the fan air column until vertical velocity settles near apex.
            for _ in range(20):
                if st.at[1] >= obj.pb_start[1] + 10.0 and abs(st.velocity[1]) < 0.08:
                    break
                st = hover.run('step 10 0')
                prep_cmds.append('step 10 0')
                if st.deaths > base_deaths or st.ball != obj.material:
                    return None
            # Re-center horizontally if drifting while rising in the fan.
            if math.hypot(st.at[0] - fx, st.at[2] - fz) > 0.8:
                cmd = f'steer 80 0 {fx:.2f},{fz:.2f},,precision'
                st = hover.run(cmd)
                prep_cmds.append(cmd)
                if st.deaths > base_deaths:
                    return None
            if st.at[1] < obj.pb_start[1] + 6.0:
                return None
            pb_info = (st.bodies or {}).get(obj.body)
            if pb_info is None:
                return None
            pb0 = pb_info[1]
            key_map = self._probe_key_axes(hover)
            k_fwd = key_map[(adx, adz)]
            k_bwd = key_map[(-adx, -adz)]
            k_pos_p = key_map[px_dir]
            k_neg_p = key_map[(-px_dir[0], -px_dir[1])]
            dist_a = (pb0[0] - st.at[0]) * dx + (pb0[2] - st.at[2]) * dz
            t0 = max(12, int(round(dist_a / 0.41)))
            for dt in (0, -2, 2, -4, 4, -6, 6):
                t_push = max(8, t0 + dt)
                land_sim = hover.fork()
                try:
                    s_d = land_sim.run(f'step {t_push} {k_fwd}')
                    coast = 0
                    pb_now = (s_d.bodies or {}).get(obj.body)
                    while (
                        coast < 60
                        and s_d.deaths == base_deaths
                        and pb_now is not None
                        and s_d.at[1] > pb_now[1][1] + 4.25
                    ):
                        s_d = land_sim.run('step 1 0')
                        coast += 1
                        pb_now = (s_d.bodies or {}).get(obj.body)
                    if (
                        s_d.deaths > base_deaths
                        or pb_now is None
                        or s_d.at[1] < pb_now[1][1] + 2.8
                        or math.hypot(s_d.at[0] - pb_now[1][0], s_d.at[2] - pb_now[1][2]) > 2.2
                    ):
                        continue
                    for lag, kd in (
                        (1.3, 14.0), (1.4, 14.0), (1.2, 14.0),
                        (1.5, 14.0), (1.3, 12.0), (1.0, 14.0), (0.7, 12.0),
                    ):
                        br = land_sim.fork()
                        keep_br = False
                        try:
                            cur = br.state
                            pb_p = cur.bodies[obj.body][1]
                            prev_px, prev_pz = pb_p[0], pb_p[2]
                            keys: list[int] = []
                            arrived = False
                            for _ in range(1400):
                                info = (cur.bodies or {}).get(obj.body)
                                pbp = info[1] if info is not None else None
                                along_prog = (
                                    (cur.at[0] - obj.pb_start[0]) * dx
                                    + (cur.at[2] - obj.pb_start[2]) * dz
                                )
                                if pbp is None or along_prog >= obj.drop_s - 0.8:
                                    arrived = True
                                    break
                                if cur.deaths > base_deaths or cur.at[1] < pbp[1] + 2.3:
                                    break
                                vpx, vpz = pbp[0] - prev_px, pbp[2] - prev_pz
                                prev_px, prev_pz = pbp[0], pbp[2]
                                err_a = (
                                    (cur.at[0] - pbp[0]) * (-dx)
                                    + (cur.at[2] - pbp[2]) * (-dz)
                                ) - lag
                                vel_a = (
                                    (cur.velocity[0] - vpx) * (-dx)
                                    + (cur.velocity[2] - vpz) * (-dz)
                                )
                                ua = err_a + kd * vel_a
                                err_p = (
                                    (cur.at[0] - pbp[0]) * px_dir[0]
                                    + (cur.at[2] - pbp[2]) * px_dir[1]
                                )
                                vel_p = (
                                    (cur.velocity[0] - vpx) * px_dir[0]
                                    + (cur.velocity[2] - vpz) * px_dir[1]
                                )
                                up = err_p + 8.0 * vel_p
                                k_mask = 0
                                if ua > 0.04:
                                    k_mask |= k_fwd
                                elif ua < -0.04:
                                    k_mask |= k_bwd
                                if up > 0.05:
                                    k_mask |= k_neg_p
                                elif up < -0.05:
                                    k_mask |= k_pos_p
                                cur = br.run(f'step 1 {k_mask}')
                                keys.append(k_mask)
                            if not arrived:
                                continue
                            exit_cmd = (
                                f'steer 250 0 {obj.land_at[0]:.2f},{obj.land_at[2]:.2f},,precision'
                            )
                            cur = br.run(exit_cmd)
                            if cur.deaths == base_deaths and obj.reached(cur):
                                cmds = list(prep_cmds)
                                cmds.append(f'step {t_push} {k_fwd}')
                                cmds.extend(['step 1 0'] * coast)
                                cmds.extend(f'step 1 {k}' for k in keys)
                                cmds.append(exit_cmd)
                                keep_br = True
                                return cmds, br
                        finally:
                            if not keep_br:
                                br.close()
                finally:
                    land_sim.close()
            return None
        finally:
            hover.close()

    def _run_helix(self, obj: ClimbHelix, entry: Sim) -> tuple[list[str], Sim] | None:
        """Climb a vertical multi-turn spiral rail tower via tangential-outward steering."""
        cx, cz = obj.center
        rx, rz = obj.ring_at
        ex, ey, ez = obj.entry_at
        base_deaths = entry.state.deaths
        y_floor = min(ey, entry.state.at[1]) - 10.0
        exit_pts = ';'.join(f'{px:.2f},{pz:.2f}' for px, pz in obj.exit_path)
        gx, gz = obj.exit_path[-1]
        # Midpoint along the tangent entry corridor straight into the coil.
        mid_x, mid_z = 0.25 * ex + 0.75 * rx, 0.25 * ez + 0.75 * rz
        edx, edz = rx - ex, rz - ez
        elen = math.hypot(edx, edz) or 1.0
        epx, epz = -edz / elen, edx / elen
        max_frames = max(600, int(100.0 * max(1.0, obj.exit_y - ey) / max(1.0, obj.pitch)) + 400)
        for lead, in_off in ((0.9, 0.0), (0.9, -0.6), (0.9, 0.6), (1.05, 0.0), (0.75, 0.0)):
            br = entry.fork()
            keep_br = False
            try:
                cmds: list[str] = []
                if math.hypot(br.state.at[0] - ex, br.state.at[2] - ez) > 5.0:
                    pre_cmd = f'steer 240 0 {ex:.2f},{ez:.2f},,precision'
                    pst = br.run(pre_cmd)
                    if pst.deaths > base_deaths or pst.at[1] < y_floor:
                        continue
                    cmds.append(pre_cmd)
                in_cmd = (
                    f'steer 220 1 {mid_x + in_off * epx:.2f},{mid_z + in_off * epz:.2f};'
                    f'{rx + in_off * epx:.2f},{rz + in_off * epz:.2f},,precision'
                )
                st = br.run(in_cmd)
                if st.deaths > base_deaths or st.at[1] < y_floor:
                    continue
                cmds.append(in_cmd)
                out_r = obj.radius + 5.0
                for step_i in range(max_frames):
                    ang = math.atan2(st.at[2] - cz, st.at[0] - cx) + obj.winding * lead
                    tx, tz = cx + out_r * math.cos(ang), cz + out_r * math.sin(ang)
                    cmd = f'steer 12 1 {tx:.2f},{tz:.2f},,rush'
                    st = br.run(cmd)
                    cmds.append(cmd)
                    if st.deaths > base_deaths or st.at[1] < y_floor:
                        break
                    if st.finished:
                        keep_br = True
                        return cmds, br
                    if step_i > 200 and st.at[1] < ey - 2.0:
                        break
                    if st.at[1] >= obj.exit_y - 2.5 and step_i % 6 == 0:
                        # Check whether rolling tangentially out joins the top exit deck.
                        cur_a = math.atan2(st.at[2] - cz, st.at[0] - cx)
                        tan_x = -obj.winding * math.sin(cur_a)
                        tan_z = obj.winding * math.cos(cur_a)
                        to_x, to_z = gx - st.at[0], gz - st.at[2]
                        to_n = math.hypot(to_x, to_z) or 1.0
                        if (tan_x * to_x + tan_z * to_z) / to_n > 0.65:
                            mx = 0.5 * (st.at[0] + gx)
                            mz = 0.5 * (st.at[2] + gz)
                            for e_cmd in (
                                f'steer 500 0 {st.at[0] + 12.0 * tan_x:.2f},{st.at[2] + 12.0 * tan_z:.2f};{mx:.2f},{mz:.2f};{gx:.2f},{gz:.2f},,precision',
                                f'steer 500 0 {exit_pts},,precision',
                            ):
                                probe = br.fork()
                                keep_p = False
                                try:
                                    res = probe.run(e_cmd)
                                    if res.deaths == base_deaths and obj.reached(res):
                                        cmds.append(e_cmd)
                                        keep_p = True
                                        return cmds, probe
                                finally:
                                    if not keep_p:
                                        probe.close()
            finally:
                if not keep_br:
                    br.close()
        return None

    def _rafts(
        self, sector: int, there: State, start: State, ways: Ways,
    ) -> list[RideRaft]:
        """Detect parallel twin-rail 2xK loose-ball convoys whose 4-ball saddles form a raft."""
        bodies = there.bodies or {}
        balls = [
            (body, pos)
            for body, (name, pos) in bodies.items()
            if name.startswith('P_Ball_')
        ]
        if len(balls) < 4:
            return []
        goal = self.ground.marks[self.goals[sector - 1]]
        gdx, gdz = goal[0] - start.at[0], goal[2] - start.at[2]
        gnorm = math.hypot(gdx, gdz)
        if gnorm < 40.0:
            return []
        ugx, ugz = gdx / gnorm, gdz / gnorm
        # Infer unit track axis from touching loose-ball pairs aligned toward the goal.
        ax_sum = az_sum = 0.0
        pair_hits = 0
        for i, (_, pa) in enumerate(balls):
            for _, pb in balls[i + 1:]:
                if abs(pa[1] - pb[1]) > 0.8:
                    continue
                vx, vz = pb[0] - pa[0], pb[2] - pa[2]
                dist = math.hypot(vx, vz)
                if not (3.4 <= dist <= 4.6):
                    continue
                ux, uz = vx / dist, vz / dist
                dot = ux * ugx + uz * ugz
                if abs(dot) >= 0.8:
                    s = 1.0 if dot > 0.0 else -1.0
                    ax_sum += s * ux
                    az_sum += s * uz
                    pair_hits += 1
        if pair_hits < 2:
            return []
        anorm = math.hypot(ax_sum, az_sum)
        if anorm < 1e-6:
            return []
        dx, dz = ax_sum / anorm, az_sum / anorm
        px, pz = -dz, dx

        # Cluster into parallel lanes and contiguous longitudinal trains (>= 2 balls).
        lanes: list[tuple[float, list[tuple[float, float, int, Point3]]]] = []
        for body, pos in balls:
            lon = pos[0] * dx + pos[2] * dz
            lat = pos[0] * px + pos[2] * pz
            placed = False
            for idx, (llat, items) in enumerate(lanes):
                if abs(lat - llat) <= 0.65:
                    items.append((lon, lat, body, pos))
                    lanes[idx] = (sum(it[1] for it in items) / len(items), items)
                    placed = True
                    break
            if not placed:
                lanes.append((lat, [(lon, lat, body, pos)]))
        trains: list[tuple[float, list[tuple[float, int, Point3]]]] = []
        for llat, items in lanes:
            items.sort(key=lambda it: it[0])
            run: list[tuple[float, int, Point3]] = []
            for lon, _, body, pos in items:
                if run and (not (3.4 <= lon - run[-1][0] <= 4.6) or abs(pos[1] - run[-1][2][1]) > 0.8):
                    if len(run) >= 2:
                        trains.append((llat, run))
                    run = []
                run.append((lon, body, pos))
            if len(run) >= 2:
                trains.append((llat, run))
        if len(trains) < 2:
            return []

        # Match side-by-side train pairs into 2x2 rear-saddle quads.
        used: set[int] = set()
        cand_pairs: list[tuple[float, int, int, tuple[int, int, int, int], float, float, float]] = []
        for i, (la, ta) in enumerate(trains):
            for j in range(i + 1, len(trains)):
                lb, tb = trains[j]
                sep = abs(la - lb)
                if not (3.6 <= sep <= 5.0):
                    continue
                for ia in range(len(ta) - 1):
                    lon_ra, ra, pra = ta[ia]
                    lon_fa, fa, _ = ta[ia + 1]
                    for ib in range(len(tb) - 1):
                        lon_rb, rb, prb = tb[ib]
                        lon_fb, fb, _ = tb[ib + 1]
                        if (
                            abs(lon_ra - lon_rb) <= 0.9
                            and abs(lon_fa - lon_fb) <= 0.9
                            and abs(pra[1] - prb[1]) <= 0.8
                        ):
                            cand_pairs.append((
                                sep, i, j, (ra, rb, fa, fb),
                                0.5 * (lon_ra + lon_rb), 0.5 * (la + lb), 0.5 * (pra[1] + prb[1]),
                            ))
                            break
                    else:
                        continue
                    break
        cand_pairs.sort(key=lambda item: item[0])
        convoys: list[tuple[float, float, float, tuple[int, int, int, int]]] = []
        lon_start = start.at[0] * dx + start.at[2] * dz
        lat_start = start.at[0] * px + start.at[2] * pz
        lon_goal = goal[0] * dx + goal[2] * dz
        for _, i, j, quad, mlon, mlat, my in cand_pairs:
            if i in used or j in used:
                continue
            if lon_start - 10.0 <= mlon <= lon_goal - 20.0 and abs(mlat - lat_start) <= 24.0:
                used.add(i)
                used.add(j)
                convoys.append((mlon, mlat, my, quad))
        if not convoys:
            return []
        convoys.sort(key=lambda c: c[0])
        lon0, lat0, y0, _ = convoys[0]
        if not (0.0 < lon0 - lon_start <= 120.0 and abs(lat0 - lat_start) <= 12.0 and start.at[1] >= y0 - 2.0):
            return []

        # Walk along the final convoy corridor to find the first full flat non-rail landing deck
        # (and optional adjacent side dock just before the rail ends).
        layers = ways.ground.layers
        rails = ways.ground.rails
        last_lon, last_lat, cur_y, _ = convoys[-1]
        full_deck: tuple[float, float, float] | None = None

        def _flat_spans(lon_s: float, ref_y: float, r_min: int, r_max: int) -> list[tuple[float, float, int]]:
            spans: list[tuple[float, float, int]] = []
            run_lats: list[float] = []
            run_ys: list[float] = []
            for loff in range(r_min, r_max + 1):
                lat_q = last_lat + loff
                wx, wz = lon_s * dx + lat_q * px, lon_s * dz + lat_q * pz
                ci, cj = math.floor(wx / CELL), math.floor(wz / CELL)
                hs = layers.get((ci, cj))
                h = min(hs, key=lambda v: abs(v - ref_y)) if hs else None
                ok = (
                    h is not None
                    and abs(h - ref_y) <= 4.0
                    and (ci, cj, h) not in rails
                    and (not run_ys or abs(h - run_ys[-1]) <= 0.12)
                )
                if ok:
                    assert h is not None
                    run_lats.append(lat_q)
                    run_ys.append(h)
                else:
                    if len(run_lats) >= 5:
                        spans.append((0.5 * (run_lats[0] + run_lats[-1]), sum(run_ys) / len(run_ys), len(run_lats)))
                    run_lats.clear()
                    run_ys.clear()
            if len(run_lats) >= 5:
                spans.append((0.5 * (run_lats[0] + run_lats[-1]), sum(run_ys) / len(run_ys), len(run_lats)))
            return spans

        step_lon = float(math.floor(last_lon) + 4)
        goal_lat = goal[0] * px + goal[2] * pz
        while step_lon <= lon_goal:
            wx, wz = step_lon * dx + last_lat * px, step_lon * dz + last_lat * pz
            hs = layers.get((math.floor(wx / CELL), math.floor(wz / CELL)))
            if hs:
                nh = min(hs, key=lambda v: abs(v - cur_y))
                if abs(nh - cur_y) <= 4.5:
                    cur_y = nh
            if step_lon > last_lon + 40.0:
                spans = [
                    sp for sp in _flat_spans(step_lon, cur_y, -8, 12)
                    if sp[2] >= 7 and abs(sp[0] - last_lat) <= 5.5
                ]
                if spans:
                    slat, sy, _ = max(spans, key=lambda sp: (sp[2], -abs(sp[0] - goal_lat)))
                    full_deck = (step_lon, slat, sy)
                    break
            step_lon += 1.0
        if full_deck is None:
            return []
        f_lon, f_lat, f_y = full_deck
        # Recenter on the widest flat landing span slightly beyond the deck's front edge.
        beyond_spans = _flat_spans(f_lon + 6.0, f_y, -10, 14)
        if beyond_spans:
            f_lat, f_y, _ = max(beyond_spans, key=lambda sp: (sp[2], -abs(sp[0] - goal_lat)))
        # Detect overhead hurdles over the final convoy corridor paired with adjacent lift fans.
        hurdle_fans: list[tuple[Point3, float]] = []
        fans = getattr(self, 'fans', ()) or ()
        if fans:
            ov_runs: list[list[float]] = []
            for ilon in range(int(math.ceil(last_lon + 20.0)), int(math.floor(f_lon - 6.0))):
                col_h: list[float] = []
                for loff in (-2, 0, 2):
                    lat_q = last_lat + loff
                    wx, wz = ilon * dx + lat_q * px, ilon * dz + lat_q * pz
                    col_h.extend(layers.get((math.floor(wx / CELL), math.floor(wz / CELL))) or ())
                if len(col_h) >= 2:
                    lo_h, hi_h = min(col_h), max(col_h)
                    if 4.5 <= hi_h - lo_h <= 10.0:
                        if ov_runs and ilon - ov_runs[-1][1] <= 2.0:
                            ov_runs[-1][1] = float(ilon)
                            ov_runs[-1][2] = min(ov_runs[-1][2], lo_h)
                        else:
                            ov_runs.append([float(ilon), float(ilon), lo_h])
            used_fans: set[int] = set()
            for h_start, h_end, h_lo in ov_runs:
                best_f: tuple[float, int, Point3] | None = None
                for fi, ff in enumerate(fans):
                    if fi in used_fans:
                        continue
                    fx = 0.5 * (ff.low[0] + ff.high[0])
                    fz = 0.5 * (ff.low[2] + ff.high[2])
                    flon = fx * dx + fz * dz
                    flat = fx * px + fz * pz
                    if (
                        10.0 <= h_start - flon <= 32.0
                        and 3.0 <= abs(flat - last_lat) <= 12.0
                        and abs(ff.low[1] - h_lo) <= 8.0
                    ):
                        gap = h_start - flon
                        if best_f is None or gap < best_f[0]:
                            best_f = (gap, fi, (fx, ff.low[1], fz))
                if best_f is not None:
                    used_fans.add(best_f[1])
                    hurdle_fans.append((best_f[2], h_end))

        dock_lon, dock_lat, dock_y = f_lon + 6.0, f_lat, f_y
        exit_lon = f_lon - 10.0
        if not hurdle_fans:
            dock_lon = f_lon + 2.0
            # Prefer a side wooden dock starting slightly before the full deck (clear of rail-end drop pits).
            for probe_lon in range(int(f_lon) - 16, int(f_lon) - 4, 2):
                side = _flat_spans(float(probe_lon), f_y, -10, 12)
                near_side = [sp for sp in side if 3.0 <= abs(sp[0] - last_lat) <= 10.0]
                if near_side:
                    slat, sy, _ = min(near_side, key=lambda sp: abs(sp[0] - last_lat))
                    dock_lon, dock_lat, dock_y = float(probe_lon) + 4.0, slat, sy
                    break
            exit_lon = min(dock_lon - 14.0, f_lon - 24.0)
        dock_at = (dock_lon * dx + dock_lat * px, dock_y, dock_lon * dz + dock_lat * pz)
        return [RideRaft(
            part=f'Raft_{round(lon0)}_{round(lat0)}',
            axis=(dx, dz),
            entry_at=start.at,
            rafts=tuple(c[3] for c in convoys),
            exit_lon=exit_lon,
            dock_at=dock_at,
            hurdle_fans=tuple(hurdle_fans),
        )]

    def _run_raft(self, obj: RideRaft, entry: Sim) -> tuple[list[str], Sim] | None:
        """Launch onto the leading 4-ball saddle, track and transfer across convoys, then exit."""
        dx, dz = obj.axis
        px, pz = -dz, dx
        base_deaths = entry.state.deaths
        dock_lon = obj.dock_at[0] * dx + obj.dock_at[2] * dz
        dock_lat = obj.dock_at[0] * px + obj.dock_at[2] * pz
        beyond_x = (dock_lon + 16.0) * dx + dock_lat * px
        beyond_z = (dock_lon + 16.0) * dz + dock_lat * pz
        configs = (
            ((10, 0.5, 250, 0), (15, 0.4, 250, 0), (20, 0.4, 250, 0))
            if obj.hurdle_fans
            else ((30, 0.0, 250, 0), (20, 0.4, 250, 0), (12, 0.6, 250, 110))
        )
        for step_f, lead, launch_f, boost_f in configs:
            br = entry.fork()
            keep_br = False
            try:
                st = br.state
                bodies = st.bodies or {}
                r0 = obj.rafts[0]
                if not all(b in bodies for b in r0):
                    continue
                p_ra, p_rb = bodies[r0[0]][1], bodies[r0[1]][1]
                lon0 = 0.5 * (p_ra[0] + p_rb[0]) * dx + 0.5 * (p_ra[2] + p_rb[2]) * dz
                lat0 = 0.5 * (p_ra[0] + p_rb[0]) * px + 0.5 * (p_ra[2] + p_rb[2]) * pz
                # Align laterally on approach ramp then rush across into the moving 4-ball saddle.
                s1_lon = lon0 - 17.0
                s2_lon = lon0 + 22.0
                cmd1 = (
                    f'steer {launch_f} 0 '
                    f'{s1_lon * dx + lat0 * px:.2f},{s1_lon * dz + lat0 * pz:.2f};'
                    f'{s2_lon * dx + lat0 * px:.2f},{s2_lon * dz + lat0 * pz:.2f},,rush'
                )
                cmds = [cmd1]
                st = br.run(cmd1)
                if st.deaths > base_deaths:
                    continue
                if boost_f > 0:
                    s3_lon = lon0 + 28.0
                    cmd2 = f'steer {boost_f} 0 {s3_lon * dx + lat0 * px:.2f},{s3_lon * dz + lat0 * pz:.2f},,rush'
                    cmds.append(cmd2)
                    st = br.run(cmd2)
                    if st.deaths > base_deaths:
                        continue
                r_idx = 0
                hf_idx = 0
                max_iters = max(200, int(10500 // step_f))
                for _ in range(max_iters):
                    if st.deaths > base_deaths:
                        break
                    b_lon = st.at[0] * dx + st.at[2] * dz
                    bodies = st.bodies or {}
                    cur = obj.rafts[r_idx]
                    if r_idx == len(obj.rafts) - 1 and (
                        b_lon >= obj.exit_lon
                        or (all(b in bodies for b in cur) and (
                            0.5 * (bodies[cur[0]][1][0] + bodies[cur[1]][1][0]) * dx
                            + 0.5 * (bodies[cur[0]][1][2] + bodies[cur[1]][1][2]) * dz
                        ) >= obj.exit_lon)
                        or not all(b in bodies for b in cur)
                    ):
                        # Exit onto the flat wooden dock, then forward onto the full landing deck.
                        for exit_cmds in (
                            (
                                f'steer 220 0 {obj.dock_at[0]:.2f},{obj.dock_at[2]:.2f},,rush',
                                f'steer 220 0 {beyond_x:.2f},{beyond_z:.2f},,precision',
                            ),
                            (
                                f'steer 260 0 {obj.dock_at[0]:.2f},{obj.dock_at[2]:.2f}',
                                f'steer 240 0 {beyond_x:.2f},{beyond_z:.2f}',
                            ),
                        ):
                            pr = br.fork()
                            keep_p = False
                            try:
                                ps = pr.state
                                for ec in exit_cmds:
                                    ps = pr.run(ec)
                                    if ps.deaths > base_deaths:
                                        break
                                if ps.deaths == base_deaths and obj.reached(ps):
                                    cmds.extend(exit_cmds)
                                    keep_p = True
                                    return cmds, pr
                            finally:
                                if not keep_p:
                                    pr.close()
                        break
                    if not all(b in bodies for b in cur):
                        break
                    cra, crb, cfa, _ = (bodies[b][1] for b in cur)
                    c_lon = 0.5 * (cra[0] + crb[0]) * dx + 0.5 * (cra[2] + crb[2]) * dz
                    c_lat = 0.5 * (cra[0] + crb[0]) * px + 0.5 * (cra[2] + crb[2]) * pz
                    c_y = 0.5 * (cra[1] + crb[1])
                    # Hop off onto an adjacent lift fan to vault an overhead hurdle, then re-board.
                    if r_idx == len(obj.rafts) - 1 and hf_idx < len(obj.hurdle_fans) and st.ball == 'Paper':
                        fan_pt, h_end = obj.hurdle_fans[hf_idx]
                        f_lon = fan_pt[0] * dx + fan_pt[2] * dz
                        if c_lon >= f_lon - 2.0:
                            hf_idx += 1
                            for fc in (
                                f'steer 65 0 {fan_pt[0]:.2f},{fan_pt[2]:.2f},,rush',
                                f'steer 65 0 {fan_pt[0]:.2f},{fan_pt[2]:.2f},,precision',
                            ):
                                cmds.append(fc)
                                st = br.run(fc)
                                if st.deaths > base_deaths:
                                    break
                            for _ in range(40):
                                if st.deaths > base_deaths or not all(b in (st.bodies or {}) for b in cur):
                                    break
                                r_a, r_b = st.bodies[cur[0]][1], st.bodies[cur[1]][1]
                                if 0.5 * (r_a[0] + r_b[0]) * dx + 0.5 * (r_a[2] + r_b[2]) * dz >= h_end + 1.0:
                                    break
                                hc = f'steer 15 0 {fan_pt[0]:.2f},{fan_pt[2]:.2f}'
                                cmds.append(hc)
                                st = br.run(hc)
                            for _ in range(30):
                                if st.deaths > base_deaths or not all(b in (st.bodies or {}) for b in cur):
                                    break
                                r_a = st.bodies[cur[0]][1]
                                f_a = st.bodies[cur[2]][1]
                                fl = f_a[0] * dx + f_a[2] * dz + 0.8
                                rc = f'steer 15 0 {fl * dx + c_lat * px:.2f},{fl * dz + c_lat * pz:.2f},,rush'
                                cmds.append(rc)
                                st = br.run(rc)
                                bl = st.at[0] * px + st.at[2] * pz
                                if abs(bl - c_lat) < 1.2 and st.at[1] - r_a[1] < 4.2:
                                    break
                            continue
                    # Transfer to next raft once it aligns longitudinally and matches elevation.
                    if r_idx + 1 < len(obj.rafts):
                        nxt = obj.rafts[r_idx + 1]
                        if all(b in bodies for b in nxt):
                            nra, nrb, nfa, _ = (bodies[b][1] for b in nxt)
                            n_lon = 0.5 * (nra[0] + nrb[0]) * dx + 0.5 * (nra[2] + nrb[2]) * dz
                            n_y = 0.5 * (nra[1] + nrb[1])
                            if n_lon >= c_lon - 5.0 and abs(n_y - c_y) <= 1.8 and b_lon >= c_lon - 4.0:
                                r_idx += 1
                                n_lat = 0.5 * (nra[0] + nrb[0]) * px + 0.5 * (nra[2] + nrb[2]) * pz
                                nfl = nfa[0] * dx + nfa[2] * dz + 1.0
                                xcmd = f'steer 45 0 {nfl * dx + n_lat * px:.2f},{nfl * dz + n_lat * pz:.2f},,rush'
                                cmds.append(xcmd)
                                st = br.run(xcmd)
                                continue
                    t_lon = 0.5 * (cra[0] + cfa[0]) * dx + 0.5 * (cra[2] + cfa[2]) * dz + lead
                    tx, tz = t_lon * dx + c_lat * px, t_lon * dz + c_lat * pz
                    cmd = f'steer {step_f} 0 {tx:.2f},{tz:.2f}'
                    cmds.append(cmd)
                    st = br.run(cmd)
            finally:
                if not keep_br:
                    br.close()
        return None

    def _escort_chutes(
        self, sector: int, there: State, start: State, ways: Ways,
    ) -> list[EscortChute]:
        """Detect enclosed downward fan-chute piston puzzles escorted by a loose Stone ball."""
        bodies = there.bodies or {}
        fans = getattr(self, 'fans', ()) or ()
        if not bodies or not fans:
            return []
        layers = ways.ground.layers
        rails = ways.ground.rails
        goal = self.ground.marks[self.goals[sector - 1]]
        all_balls = [
            (body, name, pos) for body, (name, pos) in bodies.items()
            if name.startswith('P_Ball_')
        ]
        stone_balls = [
            (body, pos) for body, name, pos in all_balls
            if 'Stone' in name
            and not any(
                ob != body and math.hypot(op[0] - pos[0], op[2] - pos[2]) <= 6.0
                for ob, _, op in all_balls
            )
        ]
        if not stone_balls:
            return []
        paper_trafos = [
            pos for name, pos in self.ground.marks.items()
            if name.startswith('P_Trafo_Paper')
        ]
        if not paper_trafos:
            return []

        def _is_down_chute(ff: object) -> bool:
            low, high = ff.low, ff.high  # type: ignore[attr-defined]
            fx = 0.5 * (low[0] + high[0])
            fz = 0.5 * (low[2] + high[2])
            ci, cj = math.floor(fx / CELL), math.floor(fz / CELL)
            hs = layers.get((ci, cj)) or ()
            if len(hs) < 3 or not any(low[1] + 2.0 < h < high[1] - 2.0 for h in hs):
                return False
            for di in range(-2, 3):
                for dj in range(-2, 3):
                    for h in layers.get((ci + di, cj + dj)) or ():
                        if (ci + di, cj + dj, h) in rails and h >= low[1] + 12.0:
                            return True
            return False

        fan_pts = [
            (0.5 * (ff.low[0] + ff.high[0]), ff.low[1], 0.5 * (ff.low[2] + ff.high[2]), ff)
            for ff in fans
        ]
        chute_fans = [(fx, fy, fz, ff) for fx, fy, fz, ff in fan_pts if _is_down_chute(ff)]
        if not chute_fans:
            return []

        found: list[EscortChute] = []
        for pb, ppos in stone_balls:
            if (
                math.hypot(ppos[0] - start.at[0], ppos[2] - start.at[2]) > 60.0
                or abs(ppos[1] - start.at[1]) > 8.0
            ):
                continue
            # Match nearest enclosed downward chute downhill of the piston along a cardinal axis.
            best_first: tuple[float, float, float, float, float, float] | None = None
            for fx, fy, fz, _ in chute_fans:
                if fy >= ppos[1] - 8.0:
                    continue
                vx, vz = fx - ppos[0], fz - ppos[2]
                if abs(vx) >= abs(vz):
                    dx, dz = (1.0 if vx > 0.0 else -1.0), 0.0
                else:
                    dx, dz = 0.0, (1.0 if vz > 0.0 else -1.0)
                px, pz = -dz, dx
                dlon = vx * dx + vz * dz
                dlat = abs(vx * px + vz * pz)
                if 20.0 <= dlon <= 130.0 and dlat <= 10.0:
                    if best_first is None or dlon < best_first[0]:
                        best_first = (dlon, fx, fy, fz, dx, dz)
            if best_first is None:
                continue
            _, f1x, f1y, f1z, dx, dz = best_first
            px, pz = -dz, dx
            lat_rail = f1x * px + f1z * pz
            lon_f1 = f1x * dx + f1z * dz
            lon_pb = ppos[0] * dx + ppos[2] * dz
            # Require a Paper transformer near the first chute entry.
            near_trafos = [
                tp for tp in paper_trafos
                if lon_pb - 10.0 <= tp[0] * dx + tp[2] * dz <= lon_f1 + 5.0
                and math.hypot(tp[0] - f1x, tp[2] - f1z) <= 60.0
                and ppos[1] - 14.0 <= tp[1] <= start.at[1] + 2.0
            ]
            if not near_trafos:
                continue
            trafo_at = min(near_trafos, key=lambda tp: math.hypot(tp[0] - f1x, tp[2] - f1z))

            # Collect all aligned downhill chutes along this corridor.
            corridor_chutes = sorted(
                (
                    (fx * dx + fz * dz, (fx, fy, fz))
                    for fx, fy, fz, _ in chute_fans
                    if fx * dx + fz * dz >= lon_f1 - 1.0
                    and abs(fx * px + fz * pz - lat_rail) <= 2.5
                    and fy <= f1y + 1.0
                ),
                key=lambda item: item[0],
            )
            chutes = tuple(pt for _, pt in corridor_chutes)
            last_chute_lon = corridor_chutes[-1][0]
            last_chute_y = chutes[-1][1]

            # Look for a downstream Newton's-cradle relay Stone ball preceded by a lift fan.
            relay_info: (
                tuple[Point3, int, Point3, tuple[float, float], Point3, Point3 | None] | None
            ) = None
            cutout_end_lon = last_chute_lon + 220.0
            relay_cands = sorted(
                (
                    (rp[0] * dx + rp[2] * dz, rb, rp)
                    for rb, rp in stone_balls
                    if rb != pb
                    and rp[0] * dx + rp[2] * dz > last_chute_lon + 40.0
                    and abs(rp[0] * px + rp[2] * pz - lat_rail) <= 2.5
                    and rp[1] <= last_chute_y + 4.0
                ),
                key=lambda item: item[0],
            )
            for rlon, rb, rpos in relay_cands:
                cradles = [
                    (fx, fy, fz) for fx, fy, fz, ff in fan_pts
                    if not _is_down_chute(ff)
                    and 1.5 <= rlon - (fx * dx + fz * dz) <= 12.0
                    and abs(fx * px + fz * pz - lat_rail) <= 2.5
                    and fy < rpos[1] - 2.0
                ]
                if not cradles:
                    continue
                cradle_fan = min(cradles, key=lambda c: abs((c[0] * dx + c[2] * dz) - (rlon - 4.0)))
                corners = [
                    (fx, fy, fz) for fx, fy, fz, ff in fan_pts
                    if not _is_down_chute(ff)
                    and 5.0 <= (fx * dx + fz * dz) - rlon <= 28.0
                    and abs(fx * px + fz * pz - lat_rail) <= 10.0
                    and abs(fy - cradle_fan[1]) <= 8.0
                ]
                if not corners:
                    continue
                corner_fan = min(
                    corners,
                    key=lambda c: math.hypot(c[0] - rpos[0], c[2] - rpos[2]),
                )
                # Perpendicular axis from corner fan toward a relay downward chute & goal.
                for sgn in (1.0, -1.0):
                    rdx, rdz = sgn * px, sgn * pz
                    rpx, rpz = -rdz, rdx
                    c_rlon = corner_fan[0] * rdx + corner_fan[2] * rdz
                    c_rlat = corner_fan[0] * rpx + corner_fan[2] * rpz
                    rchutes = sorted(
                        (
                            (fx * rdx + fz * rdz, (fx, fy, fz))
                            for fx, fy, fz, _ in chute_fans
                            if fx * rdx + fz * rdz > c_rlon + 20.0
                            and abs(fx * rpx + fz * rpz - c_rlat) <= 4.0
                            and fy < corner_fan[1] - 4.0
                        ),
                        key=lambda item: item[0],
                    )
                    if not rchutes:
                        continue
                    r_chute_lon, r_chute = rchutes[0]
                    r_chute_lat = r_chute[0] * rpx + r_chute[2] * rpz
                    exits = [
                        (fx, fy, fz) for fx, fy, fz, ff in fan_pts
                        if not _is_down_chute(ff)
                        and 10.0 <= (fx * rdx + fz * rdz) - r_chute_lon <= 40.0
                        and abs(fx * rpx + fz * rpz - r_chute_lat) <= 3.0
                        and abs(fy - r_chute[1]) <= 6.0
                    ]
                    exit_fan = min(
                        exits, key=lambda c: (c[0] * rdx + c[2] * rdz) - r_chute_lon,
                    ) if exits else None
                    relay_info = (cradle_fan, rb, corner_fan, (rdx, rdz), r_chute, exit_fan)
                    cutout_end_lon = rlon - 14.0
                    break
                if relay_info is not None:
                    break

            # Scan for 1-sided rail cutouts above a lower floor along the primary corridor.
            def _rail_ys(lon_q: float, side_s: int, ref_y: float | None) -> list[float]:
                out_y: list[float] = []
                for d in (1.0, 1.5, 2.0, 2.5):
                    lat_q = lat_rail + side_s * d
                    ci = math.floor((lon_q * dx + lat_q * px) / CELL)
                    cj = math.floor((lon_q * dz + lat_q * pz) / CELL)
                    for h in layers.get((ci, cj)) or ():
                        if (ci, cj, h) in rails and (ref_y is None or abs(h - ref_y) <= 2.5):
                            out_y.append(h)
                return out_y

            def _has_floor_below(lon_q: float, rail_y: float, side_s: int) -> bool:
                for off in (1.0, 2.0, 3.0):
                    lat_q = lat_rail + side_s * off
                    ci = math.floor((lon_q * dx + lat_q * px) / CELL)
                    cj = math.floor((lon_q * dz + lat_q * pz) / CELL)
                    if any(
                        (ci, cj, h) not in rails and 2.0 <= rail_y - h <= 7.0
                        for h in layers.get((ci, cj)) or ()
                    ):
                        return True
                return False

            raw_cuts: list[tuple[int, int]] = []
            cur_ry: float | None = None
            for ilon in range(int(math.ceil(last_chute_lon + 16.0)), int(math.floor(cutout_end_lon))):
                yp = _rail_ys(float(ilon), 1, cur_ry)
                ym = _rail_ys(float(ilon), -1, cur_ry)
                if cur_ry is None:
                    yp = [h for h in yp if h <= last_chute_y + 8.0]
                    ym = [h for h in ym if h <= last_chute_y + 8.0]
                if yp and ym:
                    cur_ry = 0.5 * (max(yp) + max(ym))
                    continue
                if bool(yp) == bool(ym):
                    continue
                ry = max(yp) if yp else max(ym)
                missing = -1 if yp else 1
                if (
                    _has_floor_below(float(ilon), ry, missing)
                    and _rail_ys(float(ilon - 3), 1, ry)
                    and _rail_ys(float(ilon - 3), -1, ry)
                    and _rail_ys(float(ilon + 3), 1, ry)
                    and _rail_ys(float(ilon + 3), -1, ry)
                ):
                    raw_cuts.append((ilon, missing))
                    cur_ry = ry
            cutouts: list[tuple[float, float, int]] = []
            run_lons: list[int] = []
            run_side = 0
            for ilon, side_s in raw_cuts:
                if run_lons and (side_s != run_side or ilon - run_lons[-1] > 2):
                    cutouts.append((0.5 * (run_lons[0] + run_lons[-1]), lat_rail, run_side))
                    run_lons = []
                run_lons.append(ilon)
                run_side = side_s
            if run_lons:
                cutouts.append((0.5 * (run_lons[0] + run_lons[-1]), lat_rail, run_side))

            if relay_info is not None:
                exit_at = goal
            else:
                el = last_chute_lon + 18.0
                exit_at = (el * dx + lat_rail * px, last_chute_y + 2.0, el * dz + lat_rail * pz)
            found.append(EscortChute(
                part=f'Escort_{round(f1x)}_{round(f1z)}',
                entry_at=start.at,
                piston=pb,
                axis=(dx, dz),
                trafo_at=trafo_at,
                chutes=chutes,
                cutouts=tuple(cutouts),
                relay=relay_info,
                exit_at=exit_at,
                material='Stone',
            ))
        return found

    def _run_escort(self, obj: EscortChute, entry: Sim) -> tuple[list[str], Sim] | None:
        """Nudge loose Stone piston onto the rail, transform to Paper, ride chutes and brace cutouts."""
        dx, dz = obj.axis
        px, pz = -dz, dx
        adx, adz = int(round(dx)), int(round(dz))
        apx, apz = int(round(px)), int(round(pz))
        key_map = self._probe_key_axes(entry)
        fwd_k = key_map.get((adx, adz))
        if fwd_k is None:
            return None
        base_deaths = entry.state.deaths
        base_ck = entry.state.checkpoints
        bodies0 = entry.state.bodies or {}
        if obj.piston not in bodies0:
            return None
        p0 = bodies0[obj.piston][1]
        lon_p = p0[0] * dx + p0[2] * dz
        lat_p = p0[0] * px + p0[2] * pz
        f1 = obj.chutes[0]
        lon_f1 = f1[0] * dx + f1[2] * dz
        lat_rail = f1[0] * px + f1[2] * pz
        lon_t = obj.trafo_at[0] * dx + obj.trafo_at[2] * dz
        lat_t = obj.trafo_at[0] * px + obj.trafo_at[2] * pz

        def _xy(lon_v: float, lat_v: float) -> str:
            return f'{lon_v * dx + lat_v * px:.2f},{lon_v * dz + lat_v * pz:.2f}'

        lat_diff = lat_p - lat_rail
        sign_p = 1.0 if lat_diff >= 0.0 else -1.0
        aim_offsets = (1.9, 1.5, 2.3, 1.1) if abs(lat_diff) > 1.0 else (0.0, 0.5, -0.5)
        for aim_off in aim_offsets:
            br = entry.fork()
            keep_br = False
            try:
                cmds: list[str] = []

                def _do(cmd: str) -> State:
                    cmds.append(cmd)
                    return br.run(cmd)

                back_lat = lat_p + sign_p * (2.1 if abs(lat_diff) > 1.0 else 0.0)
                tgt_lat = lat_p - sign_p * aim_off
                st = _do(f'steer 180 0 {_xy(lon_p - 5.5, back_lat)};{_xy(lon_p + 3.5, tgt_lat)},,precision')
                if st.deaths > base_deaths or obj.piston not in (st.bodies or {}):
                    continue
                st = _do(f'steer 160 0 {obj.trafo_at[0]:.2f},{obj.trafo_at[2]:.2f},,rush')
                if st.deaths > base_deaths:
                    continue
                if st.ball != 'Paper':
                    st = _do('step 90 0')
                if st.deaths > base_deaths:
                    continue
                # Enter first enclosed downward fan chute ahead of the piston via clean corridor ramp.
                mid_lat = 0.5 * (lat_t + lat_rail)
                st = _do(
                    f'steer 240 0 {_xy(lon_t, mid_lat)};'
                    f'{_xy(lon_f1 - 11.5, lat_rail)};'
                    f'{_xy(lon_f1 - 1.5, lat_rail)},,rush'
                )
                if st.deaths > base_deaths or st.ball != 'Paper':
                    continue
                ok = True
                for c_idx, (fx, _, fz) in enumerate(obj.chutes):
                    c_lon = fx * dx + fz * dz
                    c_lat = fx * px + fz * pz
                    if c_idx > 0:
                        st = _do(f'steer 320 0 {_xy(c_lon - 1.5, c_lat)},,rush')
                        if st.deaths > base_deaths:
                            ok = False
                            break
                    for _ in range(30):
                        if st.deaths > base_deaths:
                            ok = False
                            break
                        if st.at[0] * dx + st.at[2] * dz > c_lon + 12.0:
                            break
                        st = _do(f'step 40 {fwd_k}')
                    if not ok or st.at[0] * dx + st.at[2] * dz <= c_lon + 12.0:
                        ok = False
                        break
                if not ok:
                    continue

                # Brace each 1-sided rail cutout on the open side until the piston clears past it.
                prev_lon = obj.chutes[-1][0] * dx + obj.chutes[-1][2] * dz
                prev_side = 0
                for c_idx, (cut_lon, c_lat_r, side_s) in enumerate(obj.cutouts):
                    push_k = key_map.get((-side_s * apx, -side_s * apz))
                    if push_k is None:
                        ok = False
                        break
                    if c_idx == 0:
                        st = _do(f'steer 160 0 {_xy(cut_lon, c_lat_r + side_s * 0.9)},,precision')
                    else:
                        prev_out_k = key_map.get((prev_side * apx, prev_side * apz))
                        if prev_out_k is None:
                            ok = False
                            break
                        st = _do(f'step 16 {prev_out_k}')
                        lane_lat = c_lat_r + side_s * 3.2
                        st = _do(
                            f'steer 110 0 {_xy(prev_lon + 10.5, lane_lat)};'
                            f'{_xy(cut_lon, lane_lat)},,rush'
                        )
                        st = _do(f'steer 70 0 {_xy(cut_lon, c_lat_r + side_s * 0.9)},,precision')
                    if st.deaths > base_deaths or obj.piston not in (st.bodies or {}):
                        ok = False
                        break
                    ref_py = st.bodies[obj.piston][1][1]
                    for _ in range(90):
                        if st.deaths > base_deaths or obj.piston not in (st.bodies or {}):
                            ok = False
                            break
                        pp = st.bodies[obj.piston][1]
                        if pp[1] < ref_py - 6.0:
                            ok = False
                            break
                        if pp[0] * dx + pp[2] * dz >= cut_lon + 3.5:
                            break
                        st = _do(f'step 6 {push_k}')
                    if not ok or obj.piston not in (st.bodies or {}):
                        ok = False
                        break
                    if st.bodies[obj.piston][1][0] * dx + st.bodies[obj.piston][1][2] * dz < cut_lon + 3.0:
                        ok = False
                        break
                    prev_lon = cut_lon
                    prev_side = side_s
                if not ok:
                    continue

                if obj.relay is None:
                    if obj.reached(st):
                        keep_br = True
                        return cmds, br
                    continue

                # Newton's-cradle relay: bridge the cradle fan until the relay Stone launches,
                # then sprint via the corner fan into the relay chute ahead of it.
                cradle_fan, relay_b, corner_fan, (rdx, rdz), r_chute, exit_fan = obj.relay
                rfwd_k = key_map.get((int(round(rdx)), int(round(rdz))))
                if rfwd_k is None:
                    continue
                if prev_side != 0:
                    last_out_k = key_map.get((prev_side * apx, prev_side * apz))
                    if last_out_k is not None:
                        st = _do(f'step 16 {last_out_k}')
                cr_lon = cradle_fan[0] * dx + cradle_fan[2] * dz
                cr_lat = cradle_fan[0] * px + cradle_fan[2] * pz
                app_side = prev_side if prev_side != 0 else 1
                st = _do(
                    f'steer 240 0 {_xy(cr_lon - 12.5, lat_rail + app_side * 2.8)};'
                    f'{cradle_fan[0]:.2f},{cradle_fan[2]:.2f},,precision'
                )
                if st.deaths > base_deaths or relay_b not in (st.bodies or {}):
                    continue
                r_start_lon = st.bodies[relay_b][1][0] * dx + st.bodies[relay_b][1][2] * dz
                for _ in range(120):
                    if st.deaths > base_deaths or relay_b not in (st.bodies or {}):
                        ok = False
                        break
                    if st.bodies[relay_b][1][0] * dx + st.bodies[relay_b][1][2] * dz >= r_start_lon + 2.2:
                        break
                    st = _do('step 4 0')
                if not ok or relay_b not in (st.bodies or {}):
                    continue
                if st.bodies[relay_b][1][0] * dx + st.bodies[relay_b][1][2] * dz < r_start_lon + 2.0:
                    continue
                c_lat = corner_fan[0] * px + corner_fan[2] * pz
                c_side = 1 if c_lat >= cr_lat else -1
                esc_k = key_map.get((c_side * apx, c_side * apz))
                if esc_k is None:
                    continue
                rc_lon = r_chute[0] * rdx + r_chute[2] * rdz
                for out_f in (16, 22, 12, 28):
                    for lift_f in (45, 70):
                        pr = br.fork()
                        keep_p = False
                        try:
                            tail: list[str] = []

                            def _t(cmd: str) -> State:
                                tail.append(cmd)
                                return pr.run(cmd)

                            ps = _t(f'step {out_f} {esc_k}')
                            ps = _t(f'steer 140 0 {corner_fan[0]:.2f},{corner_fan[2]:.2f},,rush')
                            if ps.deaths > base_deaths:
                                continue
                            ps = _t(f'steer {lift_f} 0 {corner_fan[0]:.2f},{corner_fan[2]:.2f}')
                            en_x = r_chute[0] - 3.6 * rdx
                            en_z = r_chute[2] - 3.6 * rdz
                            ps = _t(f'steer 180 0 {en_x:.2f},{en_z:.2f},,rush')
                            for _ in range(20):
                                if ps.deaths > base_deaths:
                                    break
                                if ps.at[0] * rdx + ps.at[2] * rdz > rc_lon + 8.0:
                                    break
                                ps = _t(f'step 40 {rfwd_k}')
                            if ps.deaths > base_deaths or ps.at[0] * rdx + ps.at[2] * rdz <= rc_lon + 8.0:
                                continue
                            if exit_fan is not None:
                                ps = _t(
                                    f'steer 250 0 {exit_fan[0]:.2f},{exit_fan[2]:.2f},'
                                    f'{exit_fan[1] + 14.5:.2f}'
                                )
                            ps = _t(f'steer 250 0 {obj.exit_at[0]:.2f},{obj.exit_at[2]:.2f}')
                            if ps.deaths == base_deaths and (
                                ps.checkpoints > base_ck or ps.finished or obj.reached(ps)
                            ):
                                keep_p = True
                                return cmds + tail, pr
                        finally:
                            if not keep_p:
                                pr.close()
            finally:
                if not keep_br:
                    br.close()
        return None

    @staticmethod
    def _convoy_pockets(
        layers_get: Callable[[tuple[int, int]], tuple[float, ...] | None],
        dx: float, dz: float, px: float, pz: float,
        track_lat: float, lon_start: float, lon_end: float,
        *, enter_pad: float = 1.0, exit_pad: float = 6.0, qoff: float = 0.0,
    ) -> list[tuple[float, float, float]]:
        """Scan wide banked passing pockets along a straight downhill convoy track."""
        i0 = int(math.floor(lon_start))
        i1 = int(math.ceil(lon_end))
        if i1 <= i0:
            return []
        c_lat = int(round(track_lat))
        out: list[tuple[float, float, float]] = []
        for side in (-1, 1):
            q_lat = int(round(track_lat + side * 7.0))
            p_lat = track_lat + side * (6.65 + qoff)
            run: list[int] = []
            for ilon in range(i0, i1 + 1):
                ci_c = int(round((ilon * dx + c_lat * px) / CELL))
                cj_c = int(round((ilon * dz + c_lat * pz) / CELL))
                ci_s = int(round((ilon * dx + q_lat * px) / CELL))
                cj_s = int(round((ilon * dz + q_lat * pz) / CELL))
                hc = layers_get((ci_c, cj_c))
                hs = layers_get((ci_s, cj_s))
                if hc and hs and abs(max(hs) - max(hc)) <= 3.5:
                    run.append(ilon)
                else:
                    if len(run) >= 22:
                        out.append((float(run[0]) - enter_pad, float(run[-1]) - exit_pad, p_lat))
                    run = []
            if len(run) >= 22:
                out.append((float(run[0]) - enter_pad, float(run[-1]) - exit_pad, p_lat))
        out.sort()
        return out

    def _escort_convoys(
        self, sector: int, there: State, start: State, ways: Ways,
    ) -> list[EscortConvoy]:
        """Detect single-lane downhill loose-Stone convoys escorted into a terminal trough."""
        bodies = there.bodies or {}
        fans = getattr(self, 'fans', ()) or ()
        if not bodies or not fans:
            return []
        stone_balls = [
            (body, pos) for body, (name, pos) in bodies.items()
            if name.startswith('P_Ball_Stone_')
        ]
        if len(stone_balls) < 6:
            return []
        marks = self.ground.marks
        goal = marks[self.goals[sector - 1]]
        stone_trafos = [pos for name, pos in marks.items() if name.startswith('P_Trafo_Stone')]
        paper_trafos = [pos for name, pos in marks.items() if name.startswith('P_Trafo_Paper')]
        if not stone_trafos or not paper_trafos:
            return []
        layers = ways.ground.layers
        rails = ways.ground.rails
        fan_pts = [
            (0.5 * (ff.low[0] + ff.high[0]), ff.low[1], 0.5 * (ff.low[2] + ff.high[2]), ff.high[1])
            for ff in fans
        ]
        kiste_bodies = [
            (body, pos) for body, (name, pos) in bodies.items()
            if '34_Kiste' in name
        ]
        schiebe_bodies = [
            (body, pos) for body, (name, pos) in bodies.items()
            if '34_Schiebestein' in name
        ]
        sack_bodies = [
            (body, pos) for body, (name, pos) in bodies.items()
            if '26_Sack' in name
        ]

        found: list[EscortConvoy] = []
        for dx, dz in ((1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)):
            px, pz = -dz, dx
            start_lon = start.at[0] * dx + start.at[2] * dz
            start_lat = start.at[0] * px + start.at[2] * pz
            goal_lon = goal[0] * dx + goal[2] * dz
            goal_lat = goal[0] * px + goal[2] * pz

            # Collect collinear stones downhill of the start position.
            cand = [
                (pos[0] * dx + pos[2] * dz, pos[0] * px + pos[2] * pz, pos[1], body)
                for body, pos in stone_balls
                if pos[0] * dx + pos[2] * dz > start_lon + 20.0
                and pos[1] < start.at[1] - 2.0
                and abs(pos[0] * px + pos[2] * pz - start_lat) <= 6.0
            ]
            if len(cand) < 6:
                continue
            cand.sort()
            lats_sorted = sorted(item[1] for item in cand)
            track_lat = lats_sorted[len(lats_sorted) // 2]
            line = [item for item in cand if abs(item[1] - track_lat) <= 1.5]
            if len(line) < 6:
                continue
            gaps = [line[i + 1][0] - line[i][0] for i in range(len(line) - 1)]
            if not all(8.0 <= g <= 25.0 for g in gaps):
                continue
            track_lat = sorted(item[1] for item in line)[len(line) // 2]
            max_stone_lon = line[-1][0]
            if goal_lon <= max_stone_lon + 200.0 or abs(goal_lat - track_lat) < 40.0:
                continue

            rail_sgn = 1 if goal_lat > track_lat else -1
            # Optional intermediate stack bay (collinear P_Modul_34 pairs + trafos + return fan).
            stack_bay: tuple[
                Point3, Point3, Point3, float, float, tuple[tuple[float, int, int], ...],
            ] | None = None
            line_k = sorted(
                (kp[0] * dx + kp[2] * dz, kb, kp)
                for kb, kp in kiste_bodies
                if kp[0] * dx + kp[2] * dz > max_stone_lon
                and abs(kp[0] * px + kp[2] * pz - track_lat) <= 2.5
            )
            paired_m34: list[tuple[float, int, int, float]] = []
            for klon, kb, _ in line_k:
                match_s = min(
                    (
                        (abs(sp[0] * dx + sp[2] * dz - klon), sb, sp[1])
                        for sb, sp in schiebe_bodies
                        if abs(sp[0] * px + sp[2] * pz - track_lat) <= 2.5
                    ),
                    default=None,
                )
                if match_s is not None and match_s[0] <= 2.5:
                    paired_m34.append((klon, kb, match_s[1], match_s[2]))
            last_bay_lon = max_stone_lon
            if paired_m34:
                f_klon, _, _, first_sy = paired_m34[0]
                l_klon = paired_m34[-1][0]
                st_tr = min(
                    (
                        (abs(tp[0] * dx + tp[2] * dz - (f_klon - 16.0)), tp)
                        for tp in stone_trafos
                        if f_klon - 30.0 <= tp[0] * dx + tp[2] * dz <= f_klon - 5.0
                        and 4.0 <= abs(tp[0] * px + tp[2] * pz - track_lat) <= 18.0
                    ),
                    default=None,
                )
                pa_tr = min(
                    (
                        (abs(tp[0] * dx + tp[2] * dz - (l_klon + 16.0)), tp)
                        for tp in paper_trafos
                        if l_klon + 5.0 <= tp[0] * dx + tp[2] * dz <= l_klon + 30.0
                        and 4.0 <= abs(tp[0] * px + tp[2] * pz - track_lat) <= 18.0
                    ),
                    default=None,
                )
                if st_tr is not None and pa_tr is not None:
                    p_side = 1 if (pa_tr[1][0] * px + pa_tr[1][2] * pz) > track_lat else -1
                    ret_fan = min(
                        (
                            (abs(fx * dx + fz * dz - f_klon), (fx, fy, fz))
                            for fx, fy, fz, fhi in fan_pts
                            if abs(fx * dx + fz * dz - f_klon) <= 25.0
                            and 4.0 <= (fx * px + fz * pz - track_lat) * p_side <= 16.0
                            and fhi >= first_sy - 1.0
                        ),
                        default=None,
                    )
                    if ret_fan is not None:
                        mid_klon = int(round(0.5 * (f_klon + l_klon)))
                        far_lat = track_lat + p_side * 15.0
                        for off in range(10, 26):
                            ql = int(round(track_lat + p_side * off))
                            ci = int(round((mid_klon * dx + ql * px) / CELL))
                            cj = int(round((mid_klon * dz + ql * pz) / CELL))
                            if layers.get((ci, cj)):
                                far_lat = float(ql)
                        outer_lat = far_lat - p_side * 4.5
                        # Anchor track_lat to the stationary stack on the beam centerline so it
                        # does not wobble with rolling stone sub-centimeter oscillation across frames.
                        track_lat = line_k[0][2][0] * px + line_k[0][2][2] * pz
                        stack_bay = (
                            st_tr[1],
                            pa_tr[1],
                            ret_fan[1],
                            outer_lat,
                            first_sy,
                            tuple((kl, kb, sb) for kl, kb, sb, _ in paired_m34),
                        )
                        last_bay_lon = l_klon

            # Optional pendulum sack bay (P_Modul_26_Sack* beside a wide side deck).
            sack_bay: tuple[
                Point3, Point3, int, float, tuple[tuple[float, int], ...],
            ] | None = None
            line_sk = sorted(
                (sp[0] * dx + sp[2] * dz, sb)
                for sb, sp in sack_bodies
                if sp[0] * dx + sp[2] * dz > last_bay_lon + 20.0
                and abs(sp[0] * px + sp[2] * pz - track_lat) <= 12.0
            )
            if line_sk:
                f_slon = line_sk[0][0]
                l_slon = line_sk[-1][0]
                sk_st = min(
                    (
                        (abs(tp[0] * dx + tp[2] * dz - (f_slon - 15.0)), tp)
                        for tp in stone_trafos
                        if f_slon - 28.0 <= tp[0] * dx + tp[2] * dz <= f_slon - 5.0
                        and 8.0 <= abs(tp[0] * px + tp[2] * pz - track_lat) <= 22.0
                    ),
                    default=None,
                )
                sk_pa = min(
                    (
                        (abs(tp[0] * dx + tp[2] * dz - (l_slon + 15.0)), tp)
                        for tp in paper_trafos
                        if l_slon + 5.0 <= tp[0] * dx + tp[2] * dz <= l_slon + 28.0
                        and 8.0 <= abs(tp[0] * px + tp[2] * pz - track_lat) <= 22.0
                    ),
                    default=None,
                )
                if sk_st is not None and sk_pa is not None:
                    d_sgn_s = 1 if (sk_st[1][0] * px + sk_st[1][2] * pz) > track_lat else -1
                    d_sgn_p = 1 if (sk_pa[1][0] * px + sk_pa[1][2] * pz) > track_lat else -1
                    if d_sgn_s == d_sgn_p:
                        mid_slon = int(round(0.5 * (f_slon + l_slon)))
                        outer_d = track_lat + d_sgn_s * 16.0
                        for off in range(6, 24):
                            ql = int(round(track_lat + d_sgn_s * off))
                            ci = int(round((mid_slon * dx + ql * px) / CELL))
                            cj = int(round((mid_slon * dz + ql * pz) / CELL))
                            if layers.get((ci, cj)):
                                outer_d = float(ql)
                        deck_lane = outer_d - d_sgn_s * 4.0
                        sack_bay = (
                            sk_st[1],
                            sk_pa[1],
                            d_sgn_s,
                            deck_lane,
                            tuple(line_sk),
                        )
                        last_bay_lon = l_slon

            # Terminal deflection deck opposite the goal trough side + lower exit lift fan.
            term_st = min(
                (
                    (abs(tp[0] * dx + tp[2] * dz - goal_lon), tp)
                    for tp in stone_trafos
                    if tp[0] * dx + tp[2] * dz > last_bay_lon + 100.0
                    and (tp[0] * px + tp[2] * pz - track_lat) * rail_sgn <= -6.0
                    and abs(tp[0] * px + tp[2] * pz - track_lat) <= 22.0
                    and abs(tp[0] * dx + tp[2] * dz - goal_lon) <= 35.0
                ),
                default=None,
            )
            term_pa = min(
                (
                    (abs(tp[0] * dx + tp[2] * dz - goal_lon), tp)
                    for tp in paper_trafos
                    if tp[0] * dx + tp[2] * dz > last_bay_lon + 100.0
                    and (tp[0] * px + tp[2] * pz - track_lat) * rail_sgn <= -6.0
                    and abs(tp[0] * px + tp[2] * pz - track_lat) <= 22.0
                    and abs(tp[0] * dx + tp[2] * dz - goal_lon) <= 35.0
                ),
                default=None,
            )
            if term_st is None or term_pa is None:
                continue
            ts_lon = term_st[1][0] * dx + term_st[1][2] * dz
            tp_lon = term_pa[1][0] * dx + term_pa[1][2] * dz
            r_lo = int(math.floor(min(ts_lon, tp_lon) - 6.0))
            r_hi = int(math.ceil(max(ts_lon, tp_lon) + 12.0))
            min_rail_lon: float | None = None
            for ilon in range(r_lo, r_hi + 1):
                for off in range(4, 13):
                    ql = int(round(track_lat + rail_sgn * off))
                    ci = int(round((ilon * dx + ql * px) / CELL))
                    cj = int(round((ilon * dz + ql * pz) / CELL))
                    for h in layers.get((ci, cj)) or ():
                        if (ci, cj, h) in rails and term_pa[1][1] - 12.0 <= h <= term_pa[1][1] + 0.5:
                            min_rail_lon = float(ilon)
                            break
                    if min_rail_lon is not None:
                        break
                if min_rail_lon is not None:
                    break
            if min_rail_lon is None:
                continue
            exit_fan = min(
                (
                    (abs(fx * px + fz * pz - track_lat), (fx, fy, fz))
                    for fx, fy, fz, fhi in fan_pts
                    if fy <= term_pa[1][1] - 6.0
                    and fhi >= goal[1] + 4.0
                    and 0.0 < (fx * px + fz * pz - track_lat) * rail_sgn < 25.0
                    and abs(fx * dx + fz * dz - goal_lon) <= 12.0
                ),
                default=None,
            )
            if exit_fan is None:
                continue
            found.append(EscortConvoy(
                part=f'Convoy_{round(start.at[0])}_{round(start.at[2])}',
                entry_at=start.at,
                axis=(dx, dz),
                track_lat=track_lat,
                stones=tuple(item[3] for item in line),
                stack_bay=stack_bay,
                sack_bay=sack_bay,
                term_stone=term_st[1],
                term_paper=term_pa[1],
                rail_sgn=rail_sgn,
                defl_lon=min_rail_lon + 5.0,
                exit_fan=exit_fan[1],
                exit_at=goal,
                material='Paper',
            ))
            break
        return found

    def _run_convoy(self, obj: EscortConvoy, entry: Sim) -> tuple[list[str], Sim] | None:
        """Overtake a downhill Stone convoy, clear bays, deflect all stones into the trough, and glide."""
        dx, dz = obj.axis
        px, pz = -dz, dx
        adx, adz = int(round(dx)), int(round(dz))
        apx, apz = int(round(px)), int(round(pz))
        key_map = self._probe_key_axes(entry)
        fwd_k = key_map.get((adx, adz))
        back_k = key_map.get((-adx, -adz))
        pos_lat_k = key_map.get((apx, apz))
        neg_lat_k = key_map.get((-apx, -apz))
        if fwd_k is None or back_k is None or pos_lat_k is None or neg_lat_k is None:
            return None
        base_deaths = entry.state.deaths
        base_ck = entry.state.checkpoints
        stones = obj.stones
        n_stones = len(stones)
        track_lat = obj.track_lat
        rail_sgn = obj.rail_sgn
        trough_y = obj.exit_fan[1]
        y_floor = trough_y - 9.0
        layers_get = self.ground.layers.get

        def _lon(p: Point3) -> float:
            return p[0] * dx + p[2] * dz

        def _lat(p: Point3) -> float:
            return p[0] * px + p[2] * pz

        def _xy(lon_v: float, lat_v: float) -> str:
            return f'{lon_v * dx + lat_v * px:.2f},{lon_v * dz + lat_v * pz:.2f}'

        def _exec(sim_b: Sim, log_c: list[str], cmd: str) -> State:
            log_c.append(cmd)
            return sim_b.run(cmd)

        def _sprint(
            sim_b: Sim, log_c: list[str], pockets: list[tuple[float, float, float]],
            stop_lon: float, *, look: float = 35.0, max_steps: int = 320,
        ) -> State:
            st_l = sim_b.state
            ref_lon = _lon(st_l.at)
            for step_idx in range(max_steps):
                if st_l.deaths > base_deaths or _lon(st_l.at) > stop_lon:
                    break
                blon = _lon(st_l.at)
                if step_idx > 0 and step_idx % 20 == 0:
                    if blon - ref_lon < 8.0:
                        break
                    ref_lon = blon
                tlat = track_lat
                bodies_l = st_l.bodies or {}
                for lon_lo, lon_hi, plat in pockets:
                    if lon_lo <= blon <= lon_hi:
                        if any(
                            blon - 5.0 <= _lon(bodies_l[b][1]) <= lon_hi + look
                            for b in stones if b in bodies_l
                        ):
                            tlat = plat
                        break
                vlat = st_l.velocity[0] * px + st_l.velocity[2] * pz
                err = tlat - (_lat(st_l.at) + vlat * 18.0)
                k = fwd_k | (pos_lat_k if err > 0.25 else (neg_lat_k if err < -0.25 else 0))
                st_l = _exec(sim_b, log_c, f'step 8 {k}')
            return st_l

        def _best_sprint(
            base_s: Sim, base_c: list[str], scan_lo: float, scan_hi: float, stop_lon: float,
            *, holds: tuple[int, ...] = (0,), looks: tuple[float, ...] = (35.0, 80.0, 260.0),
        ) -> tuple[Sim, list[str]] | None:
            best: tuple[tuple[int, bool, int, float], Sim, list[str]] | None = None
            for hold_f in holds:
                for look in looks:
                    for qoff in (0.0, -0.5):
                        for en, ex in ((1.0, 9.0), (2.0, 8.0), (4.0, 6.0)):
                            pf = base_s.fork()
                            pc = list(base_c)
                            if hold_f:
                                _exec(pf, pc, f'step {hold_f} 0')
                            pk = self._convoy_pockets(
                                layers_get, dx, dz, px, pz, track_lat, scan_lo, scan_hi,
                                enter_pad=en, exit_pad=ex, qoff=qoff,
                            )
                            ps = _sprint(pf, pc, pk, stop_lon, look=look)
                            bd = ps.bodies or {}
                            alive = sum(b in bd and bd[b][1][1] > y_floor for b in stones)
                            ah = sum(
                                _lon(bd[b][1]) < _lon(ps.at)
                                for b in stones if b in bd and bd[b][1][1] > y_floor
                            )
                            mdx = max((abs(_lat(bd[b][1]) - track_lat) for b in stones if b in bd), default=99.0)
                            if ps.deaths == base_deaths and _lon(ps.at) > stop_lon - 2.0 and alive == n_stones:
                                key = (ah, mdx < 0.8, -ps.frame, -mdx)
                                if best is None or key > best[0]:
                                    if best is not None:
                                        best[1].close()
                                    best = (key, pf, pc)
                                    if ah == n_stones and mdx < 0.25:
                                        return pf, pc
                                    continue
                            pf.close()
                if best is not None and best[0][0] == n_stones and best[0][1]:
                    break
            return (best[1], best[2]) if best is not None else None

        cur = entry.fork()
        cmds: list[str] = []
        keep_cur = False
        try:
            st = cur.state
            bodies0 = st.bodies or {}
            if not all(b in bodies0 for b in stones):
                return None
            min_s_lon = min(_lon(bodies0[b][1]) for b in stones)

            # Stage 1: overtake convoy before first obstacle bay (or terminal deck).
            if obj.stack_bay is not None:
                sb_st, sb_pa, sb_fan, sb_outer, sb_beam_y, sb_items = obj.stack_bay
                stop1 = _lon(sb_st) - 11.8
                scan1_hi = sb_items[0][0] - 38.0
            elif obj.sack_bay is not None:
                stop1 = _lon(obj.sack_bay[0]) - 5.0
                scan1_hi = obj.sack_bay[4][0][0] - 25.0
            else:
                stop1 = obj.defl_lon - 6.0
                scan1_hi = obj.defl_lon - 14.0
            got1 = _best_sprint(cur, cmds, min_s_lon - 12.0, scan1_hi, stop1, holds=(0, 10, 20, 30))
            if got1 is None:
                return None
            cur.close()
            cur, cmds = got1
            st = cur.state

            # Stage 2: zig-zag drop intermediate P_Modul_34 stack bay and return via lift fan.
            if obj.stack_bay is not None:
                sb_st, sb_pa, sb_fan, sb_outer, sb_beam_y, sb_items = obj.stack_bay
                st = _exec(cur, cmds, f'steer 140 0 {sb_st[0]:.2f},{sb_st[2]:.2f},,precision')
                for _ in range(12):
                    if st.ball == 'Stone' or st.deaths > base_deaths:
                        break
                    st = _exec(cur, cmds, 'step 25 0')
                if st.deaths > base_deaths or st.ball != 'Stone':
                    return None
                orig_ys = {
                    sid: (st.bodies or {})[sid][1][1]
                    for _, _, sid in sb_items if sid in (st.bodies or {})
                }
                side_first = 1 if _lat(sb_st) > track_lat else -1
                pa_lon = _lon(sb_pa)
                fan_lon = _lon(sb_fan)
                fan_lat = _lat(sb_fan)
                stage2_ok: tuple[Sim, list[str]] | None = None
                for t_pre, t_push, st_ext, sf_bias in (
                    (120, 150, 10.9, 0.0),
                    (120, 165, 11.6, 0.3),
                    (130, 175, 11.8, -0.3),
                    (115, 160, 12.2, 0.6),
                ):
                    s2f = cur.fork()
                    s2c = list(cmds)
                    s2s = s2f.state
                    dead_s2 = False
                    for idx_m, (klon0, kid, _) in enumerate(sb_items):
                        klon = _lon(s2s.bodies[kid][1]) if (s2s.bodies and kid in s2s.bodies) else klon0
                        sgn_m = side_first if idx_m % 2 == 0 else -side_first
                        base_sf = 9.2 if idx_m == 0 else (9.9 if idx_m == 1 else 10.2)
                        sf_lat = track_lat + sgn_m * (base_sf + sf_bias)
                        st_lat = track_lat - sgn_m * st_ext
                        s2s = _exec(s2f, s2c, f'steer {t_pre} 0 {_xy(klon, sf_lat)},,precision')
                        s2s = _exec(
                            s2f, s2c,
                            f'steer {t_push} 0 {_xy(klon, track_lat)};{_xy(klon, st_lat)},,rush',
                        )
                        if s2s.deaths > base_deaths:
                            dead_s2 = True
                            break
                    if dead_s2:
                        s2f.close()
                        continue
                    s2s = _exec(s2f, s2c, f'steer 100 0 {sb_pa[0]:.2f},{sb_pa[2]:.2f},,rush')
                    for _ in range(20):
                        if s2s.ball == 'Paper' or s2s.deaths > base_deaths:
                            break
                        s2s = _exec(s2f, s2c, 'step 10 0')
                    bd_now = s2s.bodies or {}
                    if (
                        s2s.deaths > base_deaths
                        or s2s.ball != 'Paper'
                        or any(
                            sid in bd_now and bd_now[sid][1][1] > orig_ys[sid] - 2.0
                            for sid in orig_ys
                        )
                    ):
                        s2f.close()
                        continue
                    s2s = _exec(
                        s2f, s2c,
                        f'steer 240 0 {_xy(pa_lon - 3.6, sb_outer)};'
                        f'{_xy(fan_lon, sb_outer)};{_xy(fan_lon, fan_lat)},,rush',
                    )
                    if math.hypot(s2s.at[0] - sb_fan[0], s2s.at[2] - sb_fan[2]) > 3.5:
                        s2s = _exec(s2f, s2c, f'steer 90 0 {_xy(fan_lon, fan_lat)},,rush')
                    for _ in range(14):
                        if s2s.at[1] >= sb_beam_y + 1.35 or s2s.deaths > base_deaths:
                            break
                        s2s = _exec(s2f, s2c, 'step 8 0')
                    for rise_extra in (0, 12, 24, 36):
                        for t_fly in (42, 54):
                            rf = s2f.fork()
                            rc = list(s2c)
                            if rise_extra:
                                _exec(rf, rc, f'steer {rise_extra} 0 {_xy(fan_lon, fan_lat)},,precision')
                            rs = _exec(
                                rf, rc,
                                f'steer {t_fly} 0 {_xy(sb_items[0][0] + 3.7, track_lat)},,rush',
                            )
                            if (
                                rs.deaths == base_deaths
                                and rs.at[1] >= sb_beam_y + 1.5
                                and abs(_lat(rs.at) - track_lat) <= 2.4
                            ):
                                stage2_ok = (rf, rc)
                                break
                            rf.close()
                        if stage2_ok is not None:
                            break
                    s2f.close()
                    if stage2_ok is not None:
                        break
                if stage2_ok is None:
                    return None
                cur.close()
                cur, cmds = stage2_ok
                st = cur.state
                prev_bay_end = sb_items[-1][0]
            else:
                prev_bay_end = min_s_lon

            # Stage 3: second overtake (shard-safe) + hook swinging P_Modul_26 sacks + merge & sprint.
            if obj.sack_bay is not None:
                sk_st, sk_pa, d_sgn, deck_lane, sk_items = obj.sack_bay
                f_slon = sk_items[0][0]
                l_slon = sk_items[-1][0]
                stop2 = _lon(sk_st) - 5.0
                scan2_lo = prev_bay_end + 35.0
                scan2_hi = f_slon - 25.0

                def _check_coast(hf: Sim, tr_lat_off: float, tr_mode: str) -> bool:
                    """Verify all stones coast cleanly past the sack-bay mouth (no trafo shard hits)."""
                    wf = hf.fork()
                    try:
                        tx_s = _xy(_lon(sk_st), _lat(sk_st) + tr_lat_off)
                        ws = wf.run(f'steer 100 0 {tx_s},,{tr_mode}')
                        seen_ok: set[int] = set()
                        for w_step in range(48):
                            ws = wf.run('step 35 0')
                            if ws.deaths > base_deaths:
                                return False
                            wbd = ws.bodies or {}
                            if w_step == 5 and any(
                                'piece' in nm
                                and abs(_lat(bp) - track_lat) < 1.8
                                and bp[1] > sk_st[1] - 4.0
                                and f_slon - 60.0 <= _lon(bp) <= f_slon + 5.0
                                for nm, bp in wbd.values()
                            ):
                                return False
                            for b in stones:
                                if b in wbd:
                                    bp = wbd[b][1]
                                    bl = _lon(bp)
                                    if (
                                        f_slon - 30.0 <= bl <= f_slon - 4.0
                                        and bp[1] > sk_st[1] - 10.0
                                        and abs(_lat(bp) - track_lat) < 0.8
                                    ):
                                        seen_ok.add(b)
                                    elif b not in seen_ok and (bp[1] <= sk_st[1] - 12.0 or bl > f_slon):
                                        return False
                                elif b not in seen_ok:
                                    return False
                            if len(seen_ok) == n_stones:
                                return True
                        return False
                    finally:
                        wf.close()

                def _hook_order(
                    base_s: Sim, base_c: list[str], order: list[tuple[float, int]],
                    *, fast: bool = False,
                ) -> tuple[Sim | None, list[str], int]:
                    hs = base_s.fork()
                    hc = list(base_c)
                    hooked_ids: list[int] = []
                    hooked_lons: list[float] = []
                    sgns = (1.0,) if fast else (1.0, -1.0)
                    zoffs = (6.0,) if fast else (6.0, 4.8)
                    try:
                        for idx_s, (slon, sid) in enumerate(order):
                            winner: tuple[Sim, list[str], float] | None = None
                            for sgn in sgns:
                                if any(abs((slon + sgn * 4.2) - hl) < 2.2 for hl in hooked_lons):
                                    continue
                                for zoff in zoffs:
                                    lon_st = slon - sgn * zoff
                                    pre_f = hs.fork()
                                    pre_c = list(hc)
                                    if (
                                        abs(_lon(hs.state.at) - lon_st) > 10.0
                                        or abs(_lat(hs.state.at) - deck_lane) > 2.2
                                    ):
                                        _exec(pre_f, pre_c, f'steer 90 0 {_xy(lon_st, deck_lane)},,precision')
                                    for pdx, zend in ((1.0, 5.5), (1.2, 5.8)):
                                        for loff in (8.36, 7.56, 6.76):
                                            lx = track_lat + d_sgn * loff
                                            fw = pre_f.fork()
                                            fc = list(pre_c)
                                            sw = _exec(fw, fc, f'steer 70 0 {_xy(lon_st, lx)},,precision')
                                            if sw.deaths > base_deaths or sid not in (sw.bodies or {}):
                                                fw.close()
                                                continue
                                            sp_prev = (_lat(sw.bodies[sid][1]) - track_lat) * d_sgn
                                            wait_f0 = sw.frame
                                            tried_tx: set[float] = set()
                                            while sw.frame - wait_f0 < 230 and sw.deaths == base_deaths:
                                                pf_w = sw.frame
                                                if (
                                                    abs(_lat(sw.at) - lx) > 0.45
                                                    or abs(_lon(sw.at) - lon_st) > 0.45
                                                ):
                                                    sw = _exec(fw, fc, f'steer 4 0 {_xy(lon_st, lx)},,precision')
                                                if sw.frame == pf_w:
                                                    sw = _exec(fw, fc, 'step 4 0')
                                                if sid not in (sw.bodies or {}):
                                                    break
                                                sp_cur = (_lat(sw.bodies[sid][1]) - track_lat) * d_sgn
                                                for toff in (1.66, 3.66, 0.16, 5.16, -1.5, -3.0):
                                                    if toff in tried_tx:
                                                        continue
                                                    if not (
                                                        sp_prev < toff <= sp_cur
                                                        or (
                                                            sw.frame - wait_f0 <= 4
                                                            and toff <= sp_cur <= toff + 0.9
                                                            and sp_cur >= sp_prev
                                                        )
                                                    ):
                                                        continue
                                                    tried_tx.add(toff)
                                                    fb = fw.fork()
                                                    fbc = list(fc)
                                                    push_lat = lx - d_sgn * pdx
                                                    push_lon = slon + sgn * zend
                                                    _exec(fb, fbc, f'steer 65 0 {_xy(push_lon, push_lat)},,rush')
                                                    if idx_s < len(order) - 1:
                                                        ret_lat = deck_lane - d_sgn * 0.5
                                                        _exec(fb, fbc, f'steer 30 0 {_xy(push_lon, ret_lat)},,precision')
                                                    vf = fb.fork()
                                                    vs1 = vf.run('step 35 0')
                                                    vs2 = vf.run('step 55 0')
                                                    vbd1, vbd2 = vs1.bodies or {}, vs2.bodies or {}
                                                    vf.close()
                                                    if (
                                                        vs2.deaths == base_deaths
                                                        and sid in vbd1 and sid in vbd2
                                                        and all(
                                                            ob in vbd2
                                                            and (_lat(vbd2[ob][1]) - track_lat) * d_sgn > 1.96
                                                            for ob in hooked_ids
                                                        )
                                                    ):
                                                        s1 = (_lat(vbd1[sid][1]) - track_lat) * d_sgn
                                                        s2 = (_lat(vbd2[sid][1]) - track_lat) * d_sgn
                                                        lon2 = _lon(vbd2[sid][1])
                                                        if (
                                                            abs(s1 - s2) < 1.0
                                                            and s2 > 1.96
                                                            and abs(lon2 - slon) > 2.2
                                                        ):
                                                            winner = (fb, fbc, lon2)
                                                            break
                                                    fb.close()
                                                if winner is not None:
                                                    break
                                                sp_prev = sp_cur
                                            fw.close()
                                            if winner is not None:
                                                break
                                        if winner is not None:
                                            break
                                    pre_f.close()
                                    if winner is not None:
                                        break
                                if winner is not None:
                                    break
                            if winner is None:
                                hs.close()
                                return None, [], idx_s
                            hs.close()
                            hs, hc, hlon = winner
                            hooked_ids.append(sid)
                            hooked_lons.append(hlon)
                        return hs, hc, len(order)
                    except Exception:
                        hs.close()
                        raise

                def _try_hook_all(base_s: Sim, base_c: list[str], *, fast: bool) -> tuple[Sim, list[str]] | None:
                    orders: list[list[tuple[float, int]]] = [list(sk_items)]
                    if len(sk_items) >= 2:
                        alt_ord = list(sk_items)
                        alt_ord[-2], alt_ord[-1] = alt_ord[-1], alt_ord[-2]
                        orders.append(alt_ord)
                    for ord_i, ord_try in enumerate(orders):
                        hs_out, hc_out, miss_i = _hook_order(base_s, base_c, ord_try, fast=fast)
                        if hs_out is not None:
                            return hs_out, hc_out
                        if ord_i == 0 and miss_i < len(sk_items) - 2:
                            break
                    return None

                hooked_res: tuple[Sim, list[str]] | None = None
                fallback_stone: tuple[Sim, list[str]] | None = None
                shard_tries = 0
                for hold_f in (0, 8, 4, 12, 16):
                    for en, ex, qo, lk in (
                        (4.0, 6.0, -0.5, 35.0),
                        (2.0, 8.0, 0.0, 35.0),
                        (1.0, 9.0, 0.0, 35.0),
                        (3.0, 7.0, 0.0, 35.0),
                        (2.0, 8.0, 0.0, 260.0),
                    ):
                        pf = cur.fork()
                        pc = list(cmds)
                        if hold_f:
                            _exec(pf, pc, f'step {hold_f} 0')
                        pk = self._convoy_pockets(
                            layers_get, dx, dz, px, pz, track_lat, scan2_lo, scan2_hi,
                            enter_pad=en, exit_pad=ex, qoff=qo,
                        )
                        ps = _sprint(pf, pc, pk, stop2, look=lk)
                        bd = ps.bodies or {}
                        alive = sum(b in bd and bd[b][1][1] > y_floor for b in stones)
                        ah = sum(
                            _lon(bd[b][1]) < _lon(ps.at)
                            for b in stones if b in bd and bd[b][1][1] > y_floor
                        )
                        if (
                            ps.deaths == base_deaths
                            and _lon(ps.at) > stop2 - 2.0
                            and alive == n_stones
                            and ah == n_stones
                        ):
                            for tr_off, tr_mode in (
                                (0.0, 'precision'),
                                (-0.6, 'precision'),
                                (0.6, 'precision'),
                                (-1.2, 'precision'),
                                (1.2, 'precision'),
                                (0.0, 'rush'),
                            ):
                                if not _check_coast(pf, tr_off, tr_mode):
                                    continue
                                sf_t = pf.fork()
                                sc_t = list(pc)
                                ss_t = _exec(
                                    sf_t, sc_t,
                                    f'steer 100 0 {_xy(_lon(sk_st), _lat(sk_st) + tr_off)},,{tr_mode}',
                                )
                                for _ in range(25):
                                    if ss_t.ball == 'Stone' or ss_t.deaths > base_deaths:
                                        break
                                    ss_t = _exec(sf_t, sc_t, 'step 10 0')
                                if ss_t.deaths > base_deaths or ss_t.ball != 'Stone':
                                    sf_t.close()
                                    continue
                                shard_tries += 1
                                hooked_res = _try_hook_all(sf_t, sc_t, fast=True)
                                if hooked_res is not None:
                                    hbd = hooked_res[0].state.bodies or {}
                                    if all(b in hbd and hbd[b][1][1] > y_floor for b in stones):
                                        sf_t.close()
                                        break
                                    hooked_res[0].close()
                                    hooked_res = None
                                if fallback_stone is None:
                                    fallback_stone = (sf_t, sc_t)
                                else:
                                    sf_t.close()
                                if shard_tries >= 4:
                                    break
                        pf.close()
                        if hooked_res is not None or shard_tries >= 4:
                            break
                    if hooked_res is not None or shard_tries >= 4:
                        break
                if hooked_res is None and fallback_stone is not None:
                    hooked_res = _try_hook_all(fallback_stone[0], fallback_stone[1], fast=False)
                if fallback_stone is not None:
                    fallback_stone[0].close()
                if hooked_res is None:
                    return None
                cur.close()
                cur, cmds = hooked_res
                st = _exec(cur, cmds, f'steer 160 0 {sk_pa[0]:.2f},{sk_pa[2]:.2f},,rush')
                for _ in range(30):
                    if st.ball == 'Paper' or st.deaths > base_deaths:
                        break
                    st = _exec(cur, cmds, 'step 6 0')
                if st.deaths > base_deaths or st.ball != 'Paper':
                    return None

                # Merge into gap between stones and sprint to terminal deflection deck.
                merge_lon = _lon(sk_pa) + 5.2
                scan3_lo = l_slon + 25.0
                scan3_hi = obj.defl_lon - 14.0
                stop3 = obj.defl_lon - 6.0
                best_m: tuple[tuple[int, int], Sim, list[str]] | None = None
                for hm in range(0, 96, 6):
                    mf = cur.fork()
                    mc = list(cmds)
                    if hm:
                        _exec(mf, mc, f'step {hm} 0')
                    ms = _exec(mf, mc, f'steer 85 0 {_xy(merge_lon, track_lat)},,rush')
                    if (
                        ms.deaths == base_deaths
                        and ms.at[1] > sk_pa[1] - 2.0
                        and abs(_lat(ms.at) - track_lat) < 2.2
                    ):
                        for en3, ex3, qo3 in (
                            (4.0, 6.0, 0.0),
                            (2.0, 7.0, 0.0),
                            (3.0, 6.0, 0.0),
                            (1.0, 9.0, 0.0),
                            (4.0, 6.0, -0.5),
                            (2.0, 8.0, 0.0),
                        ):
                            sf = mf.fork()
                            sc = list(mc)
                            pk3 = self._convoy_pockets(
                                layers_get, dx, dz, px, pz, track_lat, scan3_lo, scan3_hi,
                                enter_pad=en3, exit_pad=ex3, qoff=qo3,
                            )
                            ss = _sprint(sf, sc, pk3, stop3, look=35.0)
                            bd3 = ss.bodies or {}
                            alive3 = sum(b in bd3 and bd3[b][1][1] > y_floor for b in stones)
                            ah3 = sum(
                                _lon(bd3[b][1]) < _lon(ss.at)
                                for b in stones if b in bd3 and bd3[b][1][1] > y_floor
                            )
                            if (
                                ss.deaths == base_deaths
                                and _lon(ss.at) > stop3 - 2.0
                                and alive3 == n_stones
                            ):
                                key = (ah3, -ss.frame)
                                if best_m is None or key > best_m[0]:
                                    if best_m is not None:
                                        best_m[1].close()
                                    best_m = (key, sf, sc)
                                    continue
                            sf.close()
                    mf.close()
                    if best_m is not None and best_m[0][0] == n_stones:
                        break
                if best_m is None:
                    return None
                cur.close()
                cur, cmds = best_m[1], best_m[2]
                st = cur.state
            elif obj.stack_bay is not None:
                got_end = _best_sprint(
                    cur, cmds, prev_bay_end + 35.0, obj.defl_lon - 14.0, obj.defl_lon - 6.0,
                )
                if got_end is None:
                    return None
                cur.close()
                cur, cmds = got_end
                st = cur.state

            # Stage 4: turn Stone at terminal deck and deflect every stone onto the spiral rail.
            st = _exec(
                cur, cmds, f'steer 150 0 {obj.term_stone[0]:.2f},{obj.term_stone[2]:.2f},,rush',
            )
            for _ in range(30):
                if st.ball == 'Stone' or st.deaths > base_deaths:
                    break
                st = _exec(cur, cmds, 'step 6 0')
            if st.deaths > base_deaths or st.ball != 'Stone':
                return None
            park_lat = track_lat - rail_sgn * 2.34
            park_xy = _xy(obj.defl_lon, park_lat)
            st = _exec(cur, cmds, f'steer 140 0 {park_xy},,precision')
            if st.deaths > base_deaths:
                return None
            rail_k = pos_lat_k if rail_sgn > 0 else neg_lat_k
            deflected: set[int] = set()
            last_def_f = st.frame
            for _ in range(1800):
                if st.deaths > base_deaths or st.frame - last_def_f > 2200:
                    break
                bd_d = st.bodies or {}
                coming = [
                    (_lon(bd_d[b][1]), b)
                    for b in stones
                    if b in bd_d and b not in deflected
                    and (_lat(bd_d[b][1]) - track_lat) * rail_sgn < 2.16
                    and _lon(bd_d[b][1]) < obj.defl_lon + 5.0
                    and bd_d[b][1][1] > trough_y - 3.0
                ]
                if not coming:
                    break
                near_lon, near_b = max(coming)
                if near_lon >= obj.defl_lon - 7.5:
                    picked_d: tuple[Sim, list[str]] | None = None
                    for delay, kick in (
                        (4, 18), (8, 18), (0, 18), (12, 18), (6, 16), (6, 20),
                        (14, 16), (10, 20), (2, 14), (8, 14), (16, 18), (16, 22), (4, 22),
                    ):
                        df = cur.fork()
                        dc = list(cmds)
                        if delay:
                            _exec(df, dc, f'step {delay} 0')
                        _exec(df, dc, f'step {kick} {rail_k}')
                        ds = _exec(df, dc, f'steer 32 0 {park_xy},,precision')
                        vf = df.fork()
                        vs = vf.run('step 280 0')
                        bp = (vs.bodies or {}).get(near_b, (None, None))[1]
                        vf.close()
                        if (
                            ds.deaths == base_deaths
                            and bp is not None
                            and (_lat(bp) - track_lat) * rail_sgn > 2.66
                            and bp[1] > trough_y - 6.0
                        ):
                            picked_d = (df, dc)
                            break
                        df.close()
                    if picked_d is not None:
                        cur.close()
                        cur, cmds = picked_d
                        st = cur.state
                    else:
                        _exec(cur, cmds, f'step 18 {rail_k}')
                        st = _exec(cur, cmds, f'steer 32 0 {park_xy},,precision')
                    deflected.add(near_b)
                    last_def_f = st.frame
                elif near_lon < obj.defl_lon - 39.0:
                    _exec(cur, cmds, 'step 40 0')
                    st = _exec(cur, cmds, f'steer 18 0 {park_xy},,precision')
                elif near_lon < obj.defl_lon - 11.0:
                    pf_s = st.frame
                    if abs(_lat(st.at) - park_lat) > 0.35 or abs(_lon(st.at) - obj.defl_lon) > 0.35:
                        st = _exec(cur, cmds, f'steer 6 0 {park_xy},,precision')
                    if st.frame == pf_s:
                        st = _exec(cur, cmds, 'step 6 0')
                else:
                    st = _exec(cur, cmds, 'step 2 0')
            if st.deaths > base_deaths:
                return None
            wait_xy = _xy(obj.defl_lon + 6.0, track_lat - rail_sgn * 6.84)
            for _ in range(16):
                if st.deaths > base_deaths:
                    return None
                bd_t = st.bodies or {}
                packed = sum(
                    1 for b in stones
                    if b in bd_t
                    and (_lat(bd_t[b][1]) - track_lat) * rail_sgn > 34.0
                    and bd_t[b][1][1] > y_floor
                )
                if packed >= n_stones:
                    break
                _exec(cur, cmds, 'step 60 0')
                st = _exec(cur, cmds, f'steer 18 0 {wait_xy},,precision')
            bd_t = st.bodies or {}
            in_trough = sum(
                1 for b in stones
                if b in bd_t
                and (_lat(bd_t[b][1]) - track_lat) * rail_sgn > 9.0
                and bd_t[b][1][1] > y_floor
            )
            if in_trough < n_stones or st.deaths > base_deaths:
                return None

            # Stage 5: turn Paper, drop into the lower lift fan, and glide across the stone bridge.
            st = _exec(
                cur, cmds, f'steer 160 0 {obj.term_paper[0]:.2f},{obj.term_paper[2]:.2f},,precision',
            )
            for _ in range(30):
                if st.ball == 'Paper' or st.deaths > base_deaths:
                    break
                st = _exec(cur, cmds, 'step 10 0')
            if st.deaths > base_deaths or st.ball != 'Paper':
                return None
            ef_xy = f'{obj.exit_fan[0]:.2f},{obj.exit_fan[2]:.2f}'
            drop_xy = _xy(_lon(obj.term_stone), track_lat - rail_sgn * 0.84)
            _exec(cur, cmds, f'steer 220 0 {drop_xy};{ef_xy},,precision')
            _exec(cur, cmds, f'steer 40 0 {ef_xy},,precision')
            st = _exec(cur, cmds, 'step 110 0')
            if st.deaths > base_deaths:
                return None
            goal_lon = _lon(obj.exit_at)
            ef_lon = _lon(obj.exit_fan)
            align_k = fwd_k if goal_lon > ef_lon + 0.5 else (back_k if goal_lon < ef_lon - 0.5 else 0)
            for diag in (12, 10, 14, 8, 16, 6, 18, 0):
                gf = cur.fork()
                gc = list(cmds)
                gs = gf.state
                if diag and align_k:
                    gs = _exec(gf, gc, f'step {diag} {rail_k | align_k}')
                for _ in range(11):
                    if gs.deaths > base_deaths or gs.checkpoints > base_ck or gs.finished:
                        break
                    gs = _exec(gf, gc, f'step 40 {rail_k}')
                if gs.deaths == base_deaths and (
                    gs.checkpoints > base_ck or gs.finished or obj.reached(gs)
                ):
                    cur.close()
                    cur = gf
                    keep_cur = True
                    return gc, cur
                gf.close()
            return None
        finally:
            if not keep_cur:
                cur.close()

    def _pending_mechanisms(
        self, sector: int, there: State, start: State,
    ) -> tuple[deque[Objective], list[LowerStack], list[ReachFloor]]:
        """Collect on-route switches, pushers, stacks, and crate approaches for sector."""
        loose = self.loose(there)
        ways = self.ways(there)
        mechanisms: list[Objective] = []
        for body, part in loose.items():
            if part.name in self.bridge_switches:
                probe_sw = PressSwitch(self.bridge_switches[part.name], body)
                mat = self._pick_heavy_ball(ways, start, probe_sw.approach) or 'Stone'
                mechanisms.append(replace(probe_sw, ball=mat))
        mechanisms.extend(
            self._fit_pusher(
                SlidePusher(self.pushers[part.name], body, there.bodies[body][1]), ways,
            )
            for body, part in loose.items() if part.name in self.pushers
        )
        mechanisms.extend(self._drop_bridges(there, start, loose, ways))
        mechanisms.extend(self._flaps(there, start, loose, ways))
        goal_pt = self.ground.marks[self.goals[sector - 1]]
        seesaw_targets: list[tuple[Point3, str | None]] = [(goal_pt, None)] + [
            (m.approach, m.material) for m in mechanisms if hasattr(m, 'approach')
        ]
        mechanisms.extend(
            self._seesaws(sector, there, start, loose, ways, targets=seesaw_targets)
        )
        mechanisms.extend(self._fan_blockers(there, start, loose, ways))
        # Always keep P_Modul_03 RaiseLift enabled even when stack/arm aids are disabled.
        mechanisms.extend(self._lifts(there, loose, ways))
        mechanisms.extend(self._surf_balls(there, loose, ways))
        mechanisms.extend(self._helices(sector, start, ways))
        mechanisms.extend(self._rafts(sector, there, start, ways))
        mechanisms.extend(self._escort_chutes(sector, there, start, ways))
        convoys = self._escort_convoys(sector, there, start, ways)
        mechanisms.extend(convoys)
        convoy_stones = {
            sid
            for cv in convoys
            if cv.stack_bay is not None
            for _, _, sid in cv.stack_bay[5]
        }
        stacks = [s for s in self._stacks(there, loose) if s.stone not in convoy_stones]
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
        # A lower tier's stone can complete a road to a higher tier's crate; within a
        # contiguous sloped corridor tier (consecutive gap <= 2.5 u), visit nearest first.
        by_y = sorted(stacks, key=lambda goal: goal.crate[1])
        ordered_stacks: list[LowerStack] = []
        tier: list[LowerStack] = []
        for goal in by_y:
            if tier and goal.crate[1] - tier[-1].crate[1] > 2.5:
                tier.sort(key=lambda g: math.dist(g.crate, start.at))
                ordered_stacks.extend(tier)
                tier = []
            tier.append(goal)
        if tier:
            tier.sort(key=lambda g: math.dist(g.crate, start.at))
            ordered_stacks.extend(tier)
        early = self._stacks_before_mechanisms(ways, start, mechanisms, ordered_stacks)
        to_order: list[Objective] = list(mechanisms)
        if early:
            # A stack met before a mechanism: lower it with the mechanisms while respecting
            # blocker dependencies discovered by _order_mechanisms.
            self._aids_help = True
            if self._aids:
                to_order.extend(early)
                ordered_stacks = [stack for stack in ordered_stacks if stack not in early]
        pending: deque[Objective] = deque(self._order_mechanisms(there, start, to_order))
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

        ft = ways.forward_tree(start.at, start.ball)

        def cost(goal: PressSwitch | SlidePusher | DropBridge | LowerStack) -> float:
            if ft is not None:
                c = ft.cost(goal.approach, goal_ball=goal.material)
                if math.isfinite(c):
                    return c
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
        prev_aids_help = getattr(self, '_aids_help', False)
        prev_at_hand_help = getattr(self, '_pushers_at_hand_help', False)
        self._aids_help = False
        self._pushers_at_hand_help = False
        pending, stacks, crates = self._pending_mechanisms(sector, there, sim.state)
        mode = getattr(self, '_terrain_search', True)
        aids_on = bool(getattr(self, '_aids', False))
        at_hand_on = bool(getattr(self, '_pushers_at_hand', False))
        tried_mechs = getattr(self, '_tried_mechs', None)
        mech_key = (mode, aids_on, at_hand_on)
        already_tried_mech = tried_mechs is not None and mech_key in tried_mechs
        tried_rolling = False
        if (
            not already_tried_mech
            and pending and tries >= 2
            and not any(isinstance(m, (RideRaft, EscortChute, EscortConvoy)) for m in pending)
            and self._direct_route_possible(sector, there, sim.state)
        ):
            tried_rolling = True
            fast = self._try_direct(sector, there, sim, min(tries, RETRY_TRIES))
            if fast is not None:
                self._aids_help = prev_aids_help or self._aids_help
                self._pushers_at_hand_help = prev_at_hand_help or self._pushers_at_hand_help
                return fast
        if already_tried_mech:
            run = None
        else:
            run = self._try_mechanisms(
                sector, there, sim, tries, at_checkpoint, prepared=(pending, stacks, crates),
            )
            if tried_mechs is not None:
                tried_mechs.add(mech_key)
        local_aids_help = getattr(self, '_aids_help', False)
        local_at_hand_help = getattr(self, '_pushers_at_hand_help', False)
        self._aids_help = prev_aids_help or local_aids_help
        self._pushers_at_hand_help = prev_at_hand_help or local_at_hand_help
        if run is not None:
            return run
        inline_no_aids = getattr(self, '_inline_no_aids_modes', None)
        inline_at_hand = getattr(self, '_inline_at_hand_modes', None)
        if aids_on and not already_tried_mech:
            if local_aids_help:
                # Aids modified the mechanism plan and failed; try the original mechanism plan
                # before burning full multi-seed mechanism-free search budgets.
                self._aids = False
                try:
                    self.log('  retry mechanisms without stack and arm aids')
                    run = self._try_mechanisms(sector, there, sim, tries, at_checkpoint)
                finally:
                    self._aids = True
                    self._aids_help = prev_aids_help or local_aids_help
                    local_at_hand_help = local_at_hand_help or getattr(self, '_pushers_at_hand_help', False)
                    self._pushers_at_hand_help = prev_at_hand_help or local_at_hand_help
                if run is not None:
                    return run
            if inline_no_aids is not None:
                inline_no_aids.add(mode)
        if not at_hand_on and not already_tried_mech:
            if local_at_hand_help:
                if not tried_rolling and tries >= 2:
                    # Try a short direct search before pushing heavy frames with a lighter ball.
                    tried_rolling = True
                    fast = self._try_direct(sector, there, sim, min(tries, RETRY_TRIES))
                    if fast is not None:
                        return fast
                # Stone is unavailable before the sector goal; retry pushing frames with the
                # ball at hand before burning full multi-seed mechanism-free search budgets.
                self._pushers_at_hand = True
                try:
                    self.log('  retry mechanisms pushing frames with the ball at hand')
                    run = self._try_mechanisms(sector, there, sim, tries, at_checkpoint)
                    if run is None and aids_on and local_aids_help:
                        self._aids = False
                        try:
                            self.log('  retry mechanisms without aids pushing with the ball at hand')
                            run = self._try_mechanisms(sector, there, sim, tries, at_checkpoint)
                        finally:
                            self._aids = True
                finally:
                    self._pushers_at_hand = False
                    self._aids_help = prev_aids_help or local_aids_help
                    self._pushers_at_hand_help = prev_at_hand_help or local_at_hand_help
                if run is not None:
                    return run
            if inline_at_hand is not None:
                inline_at_hand.add(mode)
        if not already_tried_mech:
            run = self._try_momentum(sector, there, sim, min(tries, MOMENTUM_TRIES))
            if run is not None:
                return run
        goal_cap = getattr(self, '_goal_cap', None)
        goal_tries = min(tries, goal_cap) if goal_cap is not None else tries
        is_probe = goal_cap is not None and goal_tries < tries
        if is_probe:
            self._probe_clipped = True
        use_lazy_seeds = seeds > 1 and (is_probe or goal_tries > LAZY_SEED_AT)
        seekers = [self._seeker(sector, there, sim, 0)] if use_lazy_seeds else [
            self._seeker(sector, there, sim, n) for n in range(seeds)
        ]
        selected = None
        try:
            self.log(f'== sector {sector} as {sim.state.ball}: {seekers[0].root.left:.0f} to go')
            ways = seekers[0].base.ways
            world_retry = ways.terrain_search and goal_tries > WORLD_RETRY_AT and bool(ways.blockers)
            helices = [m for m in pending if isinstance(m, ClimbHelix)]
            tried_hx: set[int] = set()
            first_budget = min(goal_tries, RETRY_TRIES) if at_checkpoint else (
                min(goal_tries, LAZY_SEED_AT) if use_lazy_seeds and not is_probe else (
                    WORLD_RETRY_AT if world_retry else goal_tries
                )
            )
            winner, goal = self._seek_in_turn(seekers, first_budget)
            if winner is None and helices:
                hx_run = self._finish_via_helix(
                    sector, there, sim, seekers, helices, tries, tried=tried_hx,
                )
                if hx_run is not None:
                    return hx_run
            if winner is None and at_checkpoint and not already_tried_mech:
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
            if winner is None and use_lazy_seeds and not is_probe:
                # Let seed 0 try up to LAZY_SEED_AT before spawning extra seeds.
                if first_budget < min(goal_tries, LAZY_SEED_AT):
                    winner, goal = self._seek_in_turn(seekers, min(goal_tries, LAZY_SEED_AT))
                if winner is None and goal_tries > LAZY_SEED_AT:
                    for n in range(1, seeds):
                        seekers.append(self._seeker(sector, there, sim, n))
            if winner is None and world_retry:
                tried = set()
                for budget in (WORLD_RETRY_AT, 2 * WORLD_RETRY_AT):
                    if budget >= goal_tries:
                        break
                    winner, goal = self._seek_in_turn(seekers, budget)
                    if winner is not None:
                        break
                    retry = self._retry_world(sector, there, seekers, tried)
                    if retry is not None:
                        return retry
            if winner is None and helices:
                for hx_cap in (4000, 8000, 12000, 16000):
                    if hx_cap >= goal_tries:
                        break
                    winner, goal = self._seek_in_turn(seekers, hx_cap)
                    if winner is not None:
                        break
                    hx_run = self._finish_via_helix(
                        sector, there, sim, seekers, helices, tries, tried=tried_hx,
                    )
                    if hx_run is not None:
                        return hx_run
            if winner is None:
                winner, goal = self._seek_in_turn(seekers, goal_tries)
            if winner is None:
                if helices:
                    hx_run = self._finish_via_helix(
                        sector, there, sim, seekers, helices, tries, tried=tried_hx,
                    )
                    if hx_run is not None:
                        return hx_run
                winner = min(seekers, key=lambda k: min(n.left for n in k.nodes.values()))
            if len(seekers) > 1:
                self.log(f'  of {len(seekers)} searches, seed {winner.seed}: {winner.tries} tries')
            selected = winner
            return _Attempt(winner, goal)
        finally:
            for seeker in seekers:
                if seeker is not selected:
                    seeker.close()

    def _helix_runway_offset(
        self, ex: float, ey: float, ez: float,
        tdx: float, tdz: float, tpx: float, tpz: float,
    ) -> float:
        """Median lateral offset of the straight runway floor feeding a helix entry."""
        ground = getattr(self, 'ground', None)
        layers = getattr(ground, 'layers', None)
        if not layers:
            return 0.0
        mids: list[float] = []
        for s in range(32, 368, 32):
            bx, bz = ex - s * tdx, ez - s * tdz
            hit = [
                off for off in range(-14, 15)
                if any(
                    h >= ey - 2.0
                    for h in layers.get(
                        (math.floor((bx + off * tpx) / CELL), math.floor((bz + off * tpz) / CELL)),
                        (),
                    )
                )
            ]
            if not hit:
                continue
            runs: list[tuple[int, int]] = []
            lo = hi = hit[0]
            for off in hit[1:]:
                if off <= hi + 1:
                    hi = off
                else:
                    runs.append((lo, hi))
                    lo = hi = off
            runs.append((lo, hi))
            best = min(runs, key=lambda r: 0.0 if r[0] <= 0 <= r[1] else min(abs(r[0]), abs(r[1])))
            if best[1] - best[0] <= 16:
                mids.append(0.5 * (best[0] + best[1]))
        if not mids:
            return 0.0
        mids.sort()
        return mids[len(mids) // 2]

    def _finish_via_helix(
        self, sector: int, there: State, sim: Sim, seekers: list[Seeker],
        helices: list[ClimbHelix], tries: int, *, tried: set[int] | None = None,
    ) -> _Attempt | None:
        """Hand off any goal-search state at a ClimbHelix entry (or high aligned runway) to _run_helix."""
        spent = sum(k.tries for k in seekers)
        trafos = getattr(self, 'trafos', None) or {}
        for hx in helices:
            ex, ey, ez = hx.entry_at
            rx, rz = hx.ring_at
            tvx, tvz = rx - ex, rz - ez
            if abs(tvx) >= abs(tvz):
                tdx, tdz = (1.0 if tvx >= 0.0 else -1.0), 0.0
            else:
                tdx, tdz = 0.0, (1.0 if tvz >= 0.0 else -1.0)
            tpx, tpz = -tdz, tdx
            prefix = f'P_Trafo_{hx.material}'
            near_trafos = [
                at for name, at in trafos.items()
                if name.startswith(prefix)
                and abs(at[1] - ey) <= 6.0
                and math.hypot(at[0] - ex, at[2] - ez) <= 24.0
            ]
            entry_trafo = min(
                near_trafos, key=lambda p: math.hypot(p[0] - ex, p[2] - ez),
            ) if near_trafos else None
            allow_any_ball = entry_trafo is not None
            mid_off = self._helix_runway_offset(ex, ey, ez, tdx, tdz, tpx, tpz)
            mid_x, mid_z = ex + mid_off * tpx, ez + mid_off * tpz

            def _across(at: Point3) -> float:
                return (at[0] - mid_x) * tpx + (at[2] - mid_z) * tpz

            def _along(at: Point3) -> float:
                return (at[0] - ex) * tdx + (at[2] - ez) * tdz

            near_cands = [
                node for k in seekers for node in k.nodes.values()
                if (tried is None or id(node) not in tried)
                and (allow_any_ball or node.state.ball == hx.material)
                and abs(node.state.at[1] - ey) <= 8.0
                and math.hypot(node.state.at[0] - ex, node.state.at[2] - ez) <= 28.0
            ]
            near_cands.sort(key=lambda n: (
                n.sim is None,
                n.state.ball != hx.material,
                math.hypot(n.state.at[0] - ex, n.state.at[2] - ez),
                n.state.frame,
            ))
            runway_pool = [
                node for k in seekers for node in k.nodes.values()
                if (tried is None or id(node) not in tried)
                and (allow_any_ball or node.state.ball == hx.material)
                and node.state.at[1] >= ey + 15.0
                and abs(_across(node.state.at)) <= 14.0
                and 24.0 < -_along(node.state.at) <= 480.0
            ]
            by_high = sorted(runway_pool, key=lambda n: (
                n.sim is None, -n.state.at[1], abs(_across(n.state.at)),
            ))
            by_near = sorted(runway_pool, key=lambda n: (
                n.sim is None, -_along(n.state.at), abs(_across(n.state.at)),
            ))
            runway_cands: list[Node] = []
            seen_rw: set[int] = set()
            for n in by_high[:4] + by_near[:4]:
                if id(n) not in seen_rw:
                    seen_rw.add(id(n))
                    runway_cands.append(n)
            cands = [(n, False) for n in near_cands[:6]] + [(n, True) for n in runway_cands]
            for node, is_runway in cands:
                if tried is not None:
                    tried.add(id(node))
                node_cmds = commands(node)
                node_lbls = labels(node)
                hsim = node.sim.fork() if node.sim is not None else sim.fork()
                keep_h = False
                try:
                    if node.sim is None:
                        for c in node_cmds:
                            st = hsim.run(c)
                            if st.deaths > sim.state.deaths:
                                break
                        if hsim.state.deaths > sim.state.deaths or (
                            not allow_any_ball and hsim.state.ball != hx.material
                        ):
                            continue
                    extra_pre: list[str] = []
                    if is_runway:
                        dist_along = -_along(hsim.state.at)
                        off_now = _across(hsim.state.at)
                        if abs(off_now) > 2.5:
                            ahead = min(40.0, 0.35 * dist_along)
                            ax = mid_x - (dist_along - ahead) * tdx
                            az = mid_z - (dist_along - ahead) * tdz
                            rush = f'steer 990 0 {ax:.2f},{az:.2f},,rush;{mid_x:.2f},{mid_z:.2f},,rush'
                        else:
                            rush = f'steer 990 0 {mid_x:.2f},{mid_z:.2f},,rush'
                        ps = hsim.run(rush)
                        extra_pre.append(rush)
                        if (
                            ps.deaths == sim.state.deaths
                            and ps.speed > 0.2
                            and ps.at[1] >= ey - 8.0
                            and abs(_across(ps.at)) <= 12.0
                            and 28.0 < -_along(ps.at) <= 180.0
                        ):
                            rush2 = f'steer 600 0 {mid_x:.2f},{mid_z:.2f},,rush'
                            ps = hsim.run(rush2)
                            extra_pre.append(rush2)
                        if (
                            ps.deaths > sim.state.deaths
                            or (not allow_any_ball and ps.ball != hx.material)
                            or abs(ps.at[1] - ey) > 10.0
                            or math.hypot(ps.at[0] - ex, ps.at[2] - ez) > 32.0
                        ):
                            continue
                        for _ in range(8):
                            in_trafo = (
                                entry_trafo is not None
                                and ps.ball != hx.material
                                and math.hypot(ps.at[0] - entry_trafo[0], ps.at[2] - entry_trafo[2]) <= 4.0
                            )
                            if (ps.speed <= 0.25 and not in_trafo) or ps.deaths > sim.state.deaths:
                                break
                            ps = hsim.run('step 30 0')
                            extra_pre.append('step 30 0')
                    ps = hsim.state
                    if ps.deaths > sim.state.deaths:
                        continue
                    if ps.ball != hx.material and entry_trafo is not None:
                        tx, _, tz = entry_trafo
                        if math.hypot(ps.at[0] - tx, ps.at[2] - tz) > 2.5:
                            tcmd = f'steer 240 0 {tx:.2f},{tz:.2f},,precision'
                            ps = hsim.run(tcmd)
                            extra_pre.append(tcmd)
                        for _ in range(8):
                            if ps.ball == hx.material or ps.deaths > sim.state.deaths:
                                break
                            ps = hsim.run('step 30 0')
                            extra_pre.append('step 30 0')
                    if ps.deaths > sim.state.deaths or ps.ball != hx.material:
                        continue
                    if math.hypot(ps.at[0] - ex, ps.at[2] - ez) > 5.0:
                        pre = f'steer 240 0 {ex:.2f},{ez:.2f},,precision'
                        ps = hsim.run(pre)
                        if ps.deaths > sim.state.deaths or ps.ball != hx.material:
                            continue
                        extra_pre.append(pre)
                    res = self._run_helix(hx, hsim)
                    if res is None:
                        continue
                    hcmds, res_sim = res
                    hsim.close()
                    hsim = res_sim
                    all_cmds = list(node_cmds) + extra_pre + hcmds
                    all_lbls = list(node_lbls) + [f'helix {hx.part}']
                    self.log(f'  {hx.part} climbed from frame {node.state.frame} to {hsim.state.frame}; {len(hcmds)} steps')
                    fin_sk = self._seeker(sector, there, hsim, 0)
                    att = _Attempt(
                        fin_sk, approach=all_cmds, approach_labels=all_lbls,
                        entry=hsim, prior_tries=spent,
                    )
                    keep_h = True
                    root_node = getattr(fin_sk, 'root', None)
                    root_st = getattr(root_node, 'state', None)
                    if root_st is not None and (
                        root_st.checkpoints > sim.state.checkpoints or root_st.finished
                    ):
                        att.goal = root_node
                    else:
                        att.goal = fin_sk.seek(max(1, min(tries, RETRY_TRIES)))
                    if att.goal is not None:
                        return att
                    att.close()
                finally:
                    if not keep_h:
                        hsim.close()
        return None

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
        def prune_off_route_flaps(mechs: list) -> list:
            if not any(isinstance(m, FlipFlaps) for m in mechs):
                return mechs
            prev_ts = getattr(self, '_terrain_search', True)
            if prev_ts:
                ref_guide, ref_steps = guide, steps
            else:
                self._terrain_search = True
                try:
                    ref_guide = self.guide(sector, there)
                    ref_guide.start_from(start.at, start.ball)
                    ref_steps = ref_guide.steps(start.at, start.ball, math.inf)
                finally:
                    self._terrain_search = prev_ts
            if not ref_steps or ref_guide.remaining(start.at, start.ball) >= NOWHERE:
                return mechs
            ref_ways = ref_guide.ways
            for _, _, _, ki in ref_steps:
                rk = ref_ways.kinds[ki]
                rname = rk[2][0] if rk[0] == 'grade' else rk[0]
                if rname in ('unknown', 'climb') or (rk[0] == 'flight' and rk[1] > EASY):
                    return mechs
            ref_path = [ref_guide.place(s_[1]) for s_ in ref_steps]
            for other in mechs:
                if isinstance(other, FlipFlaps) or not hasattr(other, 'approach'):
                    continue
                og = Guide(ref_ways, other.approach, goal_ball=other.material)
                og.start_from(start.at, start.ball)
                if og.remaining(start.at, start.ball) < NOWHERE:
                    ref_path.extend(
                        ref_ways.place(s_[1])
                        for s_ in og.steps(start.at, start.ball, math.inf)
                    )
            return [
                m for m in mechs
                if not isinstance(m, FlipFlaps)
                or any(math.dist(p, m.flap_at) < 8.0 for p in ref_path)
            ]

        for prev_node, next_node, _, kind_idx in steps:
            kind = guide.ways.kinds[kind_idx]
            name = kind[2][0] if kind[0] == 'grade' else kind[0]
            if name in ('push', 'ride', 'blocked launch', 'blocked lift', 'unknown'):
                return prune_off_route_flaps(mechanisms), stacks
            if name == 'flight' and kind[1] > EASY:
                return prune_off_route_flaps(mechanisms), stacks
            if not guide.ways.terrain_search and (
                name == 'climb'
                or prev_node in guide.ways.in_way or next_node in guide.ways.in_way
                or prev_node in guide.ways.on_top or next_node in guide.ways.on_top
            ):
                return prune_off_route_flaps(mechanisms), stacks
        path = [guide.place(step[1]) for step in steps]
        keep_mech = [
            m for m in mechanisms
            if any(
                math.dist(
                    p,
                    m.switch.pedal if isinstance(m, PressSwitch)
                    else m.hinge if isinstance(m, DropBridge)
                    else m.flap_at if isinstance(m, FlipFlaps)
                    else m.low_at if isinstance(m, TipSeesaw)
                    else m.centre if isinstance(m, RaiseLift)
                    else m.fan_at if isinstance(m, (ClearFan, SurfBall))
                    else m.entry_at if isinstance(m, (ClimbHelix, RideRaft, EscortChute, EscortConvoy)) else m.start,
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
        if after.velocity[1] < -0.15:
            return True
        ground_map = getattr(self, 'ground', None)
        if ground_map is not None and hasattr(ground_map, 'layers'):
            node = nearest(ground_map, after.at, 2)
            if node is None:
                return True
            floor_y = ground_map.layers[(node[0], node[1])][node[2]]
            if abs((after.at[1] - BALL_UP) - floor_y) > 3.5:
                return True
            # Airborne checkpoint crossings (e.g. descending from a lift fan onto the pad)
            # settle cleanly onto the deck beneath; compare against that deck height too.
            ref_y = before.at[1]
            bi, bj = math.floor(before.at[0] / CELL), math.floor(before.at[2] / CELL)
            below = [
                h for h in (ground_map.layers.get((bi, bj)) or ())
                if h <= before.at[1] - BALL_UP + 1.0
            ]
            if below:
                before_floor = max(below)
                if before.at[1] - BALL_UP > before_floor + 1.5 and before.at[1] - before_floor <= 14.0:
                    ref_y = min(ref_y, before_floor + BALL_UP)
            if after.at[1] < ref_y - 4.0:
                return True
        elif after.at[1] < before.at[1] - 4.0:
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
        stuck_clears: dict[int, set[tuple[int, int, int]]] = {}
        skipped_traps: set[int] = set()
        try:
            if at_checkpoint:
                # Levelinit can reuse a mechanism's body ID in the incoming sector.
                # Start these objectives after that sector's bodies have appeared.
                # If coasting drops a fast exit off the platform, retry after braking at checkpoint.
                has_convoy = any(isinstance(m, EscortConvoy) for m in pending)
                settled_modes: tuple[str, ...] = (
                    ('coast', 'brake', 'pull') if has_convoy
                    else (('brake', 'coast', 'pull') if (stacks or crates) else ('coast', 'brake', 'pull'))
                )
                ready = False
                for mode_name in settled_modes:
                    if entry is not sim:
                        entry.close()
                    entry = sim.fork()
                    approach.clear()
                    before.clear()
                    failed = False
                    if mode_name == 'brake' and sector >= 2:
                        x, _, z = self.ground.marks[self.goals[sector - 2]]
                        command = f'steer {STOP} 0 {x:g},{z:g}'
                        entry.run(command)
                        approach.append(command)
                        before.append('settle at checkpoint')
                    elif mode_name == 'pull' and sector >= 2:
                        x, _, z = self.ground.marks[self.goals[sector - 2]]
                        dx, dz = x - sim.state.at[0], z - sim.state.at[2]
                        dist_cp = math.hypot(dx, dz)
                        if dist_cp < 1.0:
                            continue
                        tx = x + 2.5 * dx / dist_cp
                        tz = z + 2.5 * dz / dist_cp
                        pull_cmd = f'steer 120 0 {tx:g},{tz:g},-1'
                        st_p = entry.run(pull_cmd)
                        approach.append(pull_cmd)
                        before.append('pull onto checkpoint')
                        if st_p.deaths != sim.state.deaths or st_p.checkpoints != sim.state.checkpoints:
                            failed = True
                        else:
                            brk_cmd = f'steer {STOP} 0 {x:g},{z:g}'
                            entry.run(brk_cmd)
                            approach.append(brk_cmd)
                            before.append('settle at checkpoint')
                    while not failed and entry.state.frame < there.frame:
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
            reopened_switches: set[int] = set()
            seen_seesaws: set[int] = {
                m.body for m in pending if isinstance(m, TipSeesaw)
            }
            seen_flaps: set[int] = {
                m.body for m in pending if isinstance(m, FlipFlaps)
            }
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
                        stopped_short = True
                        break
                    return None
                search = self._mechanism_search(objective, there, entry.state)
                bridge_return = isinstance(objective, ReachFloor) and objective.avoid is not None
                unreachable_return = False
                part = search.part.split(':', 1)[0]
                limit = (
                    min(search.limit, max(RETRY_TRIES, search.limit // 2))
                    if id(objective) in deferred
                    else (
                        min(search.limit, 5000)
                        if isinstance(objective, RaiseLift)
                        and any(id(other) not in deferred for other in pending)
                        else search.limit
                    )
                )
                budget = min(budget, limit)
                if (
                    isinstance(objective, (RideRaft, EscortChute, EscortConvoy))
                    and (
                        math.dist(entry.state.at, objective.entry_at) <= 8.0
                        or (
                            isinstance(objective, EscortConvoy)
                            and abs(
                                entry.state.at[0] * (-objective.axis[1])
                                + entry.state.at[2] * objective.axis[0]
                                - objective.track_lat
                            ) <= 4.5
                            and math.hypot(
                                entry.state.at[0] - objective.entry_at[0],
                                entry.state.at[2] - objective.entry_at[2],
                            ) <= 60.0
                        )
                    )
                    and (objective.material is None or entry.state.ball == objective.material)
                ):
                    before_app = len(approach)
                    before_lbl = len(before)
                    res = (
                        self._run_raft(objective, entry)
                        if isinstance(objective, RideRaft)
                        else (
                            self._run_escort(objective, entry)
                            if isinstance(objective, EscortChute)
                            else self._run_convoy(objective, entry)
                        )
                    )
                    if res is not None:
                        rcmds, continue_from = res
                        approach.extend(rcmds)
                        tag = (
                            'raft' if isinstance(objective, RideRaft)
                            else 'escort' if isinstance(objective, EscortChute)
                            else 'convoy'
                        )
                        before.append(f'{tag} {part}')
                        self.log(f'  {part} cleared at frame {continue_from.state.frame}; {len(rcmds)} steps')
                        cleared.append((objective, entry, before_app, before_lbl))
                        entry = continue_from
                        cleared_any = True
                        progress += 1
                        if (
                            continue_from.state.checkpoints > sim.state.checkpoints
                            or continue_from.state.finished
                        ):
                            break
                        continue
                goal = None
                best_fail_at: Point3 | None = None
                best_fail_left = math.inf
                skipped_unreachable = 0
                stagnant_mats: set[str | None] = set()
                stuck = True  # every search of it got nowhere from where the ball was
                for index, action in enumerate(search.actions):
                    if action.material in stagnant_mats:
                        continue
                    weighted = isinstance(action, (PressSwitch, SlidePusher)) and action.weight is not None
                    cap = min(budget, WEIGHT_TRIES) if weighted else budget
                    if isinstance(action, LowerStack):
                        cap //= len(search.actions) - index
                    elif (
                        isinstance(action, (DropBridge, FlipFlaps, TipSeesaw, PressSwitch, ClearFan, RaiseLift))
                        and not weighted
                        and index < len(search.actions) - 1
                    ):
                        base_lim = (
                            SWITCH_TRIES if isinstance(action, PressSwitch)
                            else LIFT_TRIES if isinstance(action, RaiseLift)
                            else BRIDGE_TRIES
                        )
                        cap = (
                            min(budget, base_lim)
                            if budget > base_lim + 600
                            else max(1, budget * 3 // 4)
                        )
                    probe_cap = cap
                    if (
                        id(objective) not in deferred
                        and any(id(other) not in deferred for other in pending)
                        and isinstance(action, (DropBridge, LowerStack, ClearFan))
                    ):
                        probe_cap = min(cap, RETRY_TRIES)
                    guide = Guide(
                        search.ways, action.approach, goal_ball=action.material,
                        flight_doubt=search.flight_doubt,
                    )
                    bodies_changed = cleared_any and bool(entry.state.bodies) and (
                        entry.state.bodies != there.bodies or entry.state.turns != there.turns
                    )
                    if (
                        not bodies_changed
                        and not isinstance(action, ReachFloor)
                        and self._mechanism_unreachable(guide, entry.state)
                    ):
                        skipped_unreachable += 1
                        continue
                    if (
                        not bodies_changed
                        and isinstance(action, RaiseLift)
                        and not getattr(search.ways, 'terrain_search', True)
                    ):
                        full_key = frozenset(p.name for p in self.loose(there).values())
                        full_ways = self._ways.get(full_key)
                        if full_ways is not None:
                            full_guide = Guide(
                                full_ways, action.approach, goal_ball=action.material,
                                flight_doubt=search.flight_doubt,
                            )
                            full_guide.start_from(entry.state.at, entry.state.ball)
                            if full_guide.remaining(entry.state.at, entry.state.ball) >= NOWHERE:
                                skipped_unreachable += 1
                                continue
                    seeker = self._seeker(
                        sector, there, entry, seeds.get(id(objective), 0), guide=guide, objective=action,
                    )
                    goal = None
                    try:
                        live_fn = getattr(seeker, 'live_guide', None)
                        live_guide = (
                            live_fn() if (bodies_changed and callable(live_fn))
                            else getattr(getattr(seeker, 'root', None), 'guide', None) or guide
                        )
                        if (
                            bodies_changed
                            and not isinstance(action, ReachFloor)
                            and self._mechanism_unreachable(live_guide, entry.state)
                        ):
                            skipped_unreachable += 1
                            continue
                        if bridge_return and self._unreachable_return(seeker, guide, entry.state):
                            unreachable_return = True
                            break
                        self.log(f'  seek {search.kind} {part}')
                        goal = seeker.seek(probe_cap)
                        if (
                            goal is None
                            and probe_cap < cap
                            and isinstance(action, DropBridge)
                            and not getattr(seeker, '_stagnant', False)
                            and getattr(seeker, 'nodes', None)
                        ):
                            near_n = min(seeker.nodes.values(), key=lambda nd: nd.left)
                            blocked_by_other = any(
                                (
                                    isinstance(other, SlidePusher)
                                    and math.dist(near_n.state.at, other.start) < 16.0
                                )
                                for other in pending
                                if id(other) not in deferred
                            ) or any(
                                guide.ways.kinds[k][0] in ('push', 'blocked launch', 'blocked lift')
                                for _, _, _, k in guide.steps(
                                    near_n.state.at, near_n.state.ball, 35.0,
                                )
                            )
                            if not blocked_by_other:
                                goal = seeker.seek(cap)
                        spent += seeker.tries
                        budget -= seeker.tries
                        if goal is None:
                            stuck = stuck and getattr(self, '_aids', False) and self._got_nowhere(seeker)
                            cur_best_left = math.inf
                            snodes = getattr(seeker, 'nodes', {})
                            for snode in snodes.values():
                                st_n = getattr(snode, 'state', None)
                                if st_n is not None and snode.left < best_fail_left:
                                    best_fail_left = snode.left
                                    best_fail_at = st_n.at
                                if snode.left < cur_best_left:
                                    cur_best_left = snode.left
                            if (
                                getattr(seeker, '_stagnant', False)
                                and len(snodes) <= 80
                                and cur_best_left > 200.0
                            ):
                                stagnant_mats.add(action.material)
                            self._report_failure(seeker)
                            wedged_fn = getattr(seeker, 'stack_wedged', None)
                            if budget <= 0 or (callable(wedged_fn) and wedged_fn()):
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
                        before_app = len(approach)
                        before_lbl = len(before)
                        approach.extend(commands(goal))
                        before.extend(labels(goal))
                        continue_from = goal.sim.fork()
                        if isinstance(objective, (SurfBall, ClimbHelix, RideRaft, EscortChute, EscortConvoy)):
                            res = (
                                self._run_surf(objective, continue_from)
                                if isinstance(objective, SurfBall)
                                else (
                                    self._run_helix(objective, continue_from)
                                    if isinstance(objective, ClimbHelix)
                                    else (
                                        self._run_raft(objective, continue_from)
                                        if isinstance(objective, RideRaft)
                                        else (
                                            self._run_escort(objective, continue_from)
                                            if isinstance(objective, EscortChute)
                                            else self._run_convoy(objective, continue_from)
                                        )
                                    )
                                )
                            )
                            if res is None:
                                continue_from.close()
                                del approach[before_app:]
                                del before[before_lbl:]
                                goal = None
                                self.log(f'  {part} {search.kind} controller failed')
                                continue
                            extra_cmds, res_sim = res
                            continue_from.close()
                            continue_from = res_sim
                            approach.extend(extra_cmds)
                            before.append(f'{search.kind} {part}')
                            self.log(
                                f'  {part} {search.kind} cleared at frame {res_sim.state.frame};'
                                f' {len(extra_cmds)} cmds'
                            )
                        break
                    finally:
                        if goal is None or seeker.objective is not None:
                            seeker.close()
                if goal is None and skipped_unreachable > 0 and skipped_unreachable == len(search.actions):
                    self.log(f'  skip unreachable {search.kind} {part}')
                    if (
                        isinstance(objective, SlidePusher)
                        and not getattr(self, '_pushers_at_hand', False)
                        and entry.state.ball
                        and entry.state.ball != 'Stone'
                    ):
                        if not self._target_unreachable(
                            search.ways, objective.approach, entry.state,
                            goal_ball=entry.state.ball, flight_doubt=search.flight_doubt,
                        ):
                            self._pushers_at_hand_help = True
                    if (
                        id(objective) not in deferred
                        and any(id(other) not in deferred for other in pending)
                    ):
                        deferred[id(objective)] = progress
                        pending.append(objective)
                        continue
                    if cleared_any:
                        stopped_short = True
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
                    # If search stalled right beside a pruned upright P_Modul_19 flap, flip it first.
                    if (
                        best_fail_at is not None
                        and not isinstance(objective, FlipFlaps)
                        and hasattr(self, 'loose')
                        and tries * 3 // 4 - spent >= RETRY_TRIES
                    ):
                        dyn_flaps = [
                            fl for fl in self._flaps(
                                there, entry.state, self.loose(there), self.ways(there),
                            )
                            if fl.body not in seen_flaps
                            and not fl.reached(entry.state)
                            and math.dist(best_fail_at, fl.flap_at) <= 14.0
                        ]
                        if dyn_flaps:
                            pick_fl = min(
                                dyn_flaps, key=lambda fl: math.dist(best_fail_at, fl.flap_at),
                            )
                            seen_flaps.add(pick_fl.body)
                            pending.appendleft(objective)
                            pending.appendleft(pick_fl)
                            self.log(
                                f'  add blocking flap {pick_fl.part.split(":", 1)[0]} before {part}'
                            )
                            continue
                    if stuck and cleared and tries - spent >= RETRY_TRIES:
                        last_obj = cleared[-1][0]
                        can_retry = (
                            tries * 3 // 4 - spent >= RETRY_TRIES
                            and seeds.get(id(last_obj), 0) < CLEAR_AGAIN
                        )
                        if can_retry:
                            # Where the last clearing left the ball nothing gets on: clear it again.
                            last, before_it, approached, labelled = cleared.pop()
                            sig = (
                                round(entry.state.at[0] / 3.0),
                                round(entry.state.at[1] / 3.0),
                                round(entry.state.at[2] / 3.0),
                            )
                            seen_stuck = stuck_clears.setdefault(id(last), set())
                            if sig in seen_stuck:
                                seeds[id(last)] = CLEAR_AGAIN
                                cleared.append((last, before_it, approached, labelled))
                                can_retry = False
                            else:
                                seen_stuck.add(sig)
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
                            not can_retry
                            and not isinstance(objective, ReachFloor)
                            and id(last_obj) not in skipped_traps
                        ):
                            last, before_it, approached, labelled = cleared.pop()
                            skipped_traps.add(id(last))
                            self.log(
                                f'  skip trapping {self._mechanism_name(last)};'
                                f' roll back and try {part}'
                            )
                            if entry is not sim:
                                entry.close()
                            entry = before_it
                            cleared_any = bool(cleared)
                            del approach[approached:], before[labelled:]
                            pending.appendleft(objective)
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
                cleared.append((objective, entry, before_app, before_lbl))
                entry = continue_from
                cleared_any = True
                progress += 1
                # After a LowerStack exits downhill or clears a parallel lane (including
                # knocking down a downstream stack), drop redundant off-route stacks.
                if isinstance(objective, LowerStack) and any(
                    isinstance(m, LowerStack) and not m.deployed(entry.state)
                    for m in pending
                ):
                    if (
                        entry.state.at[1] < objective.crate[1] - 3.5
                        or any(
                            isinstance(m, LowerStack) and m.deployed(entry.state)
                            for m in pending
                        )
                    ):
                        self._prune_bypassed_stacks(
                            sector, there, entry, pending, cleared_stack=objective,
                        )
                # After flipping a P_Modul_19 twin flap, re-sort leading non-deferred drawbridges
                # by live Guide distance from the ball's updated world state.
                if isinstance(objective, FlipFlaps):
                    db_run: list[DropBridge] = []
                    while (
                        pending
                        and isinstance(pending[0], DropBridge)
                        and id(pending[0]) not in deferred
                    ):
                        db_run.append(pending.popleft())
                    if len(db_run) > 1:
                        probe_sk = self._seeker(sector, there, entry, 0)
                        try:
                            live_fn = getattr(probe_sk, 'live_guide', None)
                            lw = live_fn().ways if live_fn is not None else self.ways(there)
                        finally:
                            probe_sk.close()

                        def _db_cost(db: DropBridge) -> float:
                            gd = Guide(lw, db.approach, goal_ball=db.material)
                            gd.start_from(entry.state.at, entry.state.ball)
                            return gd.remaining(entry.state.at, entry.state.ball)

                        db_run.sort(key=_db_cost)
                    for db in reversed(db_run):
                        pending.appendleft(db)
                # Re-order a leading run of same-tier non-deferred LowerStacks from the ball's
                # live position so clearing a preceding mechanism visits the nearest stack first.
                stack_run: list[LowerStack] = []
                tier_y = (
                    pending[0].crate[1]
                    if pending and isinstance(pending[0], LowerStack) and id(pending[0]) not in deferred
                    else None
                )
                while (
                    tier_y is not None
                    and pending
                    and isinstance(pending[0], LowerStack)
                    and id(pending[0]) not in deferred
                    and abs(pending[0].crate[1] - tier_y) <= 2.5
                ):
                    stack_run.append(pending.popleft())
                if len(stack_run) > 1:
                    stack_run.sort(key=lambda s: math.dist(s.crate, entry.state.at))
                for s in reversed(stack_run):
                    pending.appendleft(s)
                if not isinstance(objective, (ReachFloor, TipSeesaw)) and hasattr(self, 'loose'):
                    loose_now = self.loose(there)
                    if any(part_kind(p.name) == 'P_Modul_30_Wippe' for p in loose_now.values()):
                        dyn_ways = self.ways(there)
                        if isinstance(objective, FlipFlaps):
                            probe_sk = self._seeker(sector, there, entry, 0)
                            try:
                                live_fn = getattr(probe_sk, 'live_guide', None)
                                if live_fn is not None:
                                    dyn_ways = live_fn().ways
                            finally:
                                probe_sk.close()
                        dyn_targets: list[tuple[Point3, str | None]] = [
                            (self.ground.marks[self.goals[sector - 1]], None),
                        ]
                        if pending and hasattr(pending[0], 'approach'):
                            dyn_targets.append((pending[0].approach, pending[0].material))
                        for ts in self._seesaws(
                            sector, there, entry.state, loose_now, dyn_ways, targets=dyn_targets,
                        ):
                            if ts.body not in seen_seesaws and not ts.reached(entry.state):
                                seen_seesaws.add(ts.body)
                                pending.appendleft(ts)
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
                elif isinstance(objective, FlipFlaps) and not any(
                    isinstance(prev_o, FlipFlaps) and prev_o.body == objective.body
                    for prev_o, *_ in cleared[:-1]
                ):
                    ret_flap = self._return_flap(objective, there, entry, sector)
                    if ret_flap is not None:
                        pending.appendleft(ret_flap)
                if not pending:
                    for prev_o, *_ in reversed(cleared):
                        if (
                            isinstance(prev_o, PressSwitch)
                            and prev_o.weight is None
                            and prev_o.body not in reopened_switches
                            and not prev_o.reached(entry.state)
                        ):
                            reopened_switches.add(prev_o.body)
                            pending.append(prev_o)
                            break
                if not pending:
                    for prev_o, *_ in reversed(cleared):
                        if (
                            isinstance(prev_o, FlipFlaps)
                            and sum(
                                1 for o, *_ in cleared
                                if isinstance(o, FlipFlaps) and o.body == prev_o.body
                            ) == 1
                        ):
                            ret_f = self._return_flap(prev_o, there, entry, sector)
                            if ret_f is not None:
                                pending.append(ret_f)
                                break
            if cleared_any and entry is not sim and stopped_short:
                for prev_o, *_ in reversed(cleared):
                    if (
                        isinstance(prev_o, PressSwitch)
                        and prev_o.weight is None
                        and prev_o.body not in reopened_switches
                        and not prev_o.reached(entry.state)
                    ):
                        reopened_switches.add(prev_o.body)
                        sw_search = self._mechanism_search(prev_o, there, entry.state)
                        sw_goal = None
                        for sw_act in sw_search.actions:
                            sw_g = Guide(sw_search.ways, sw_act.approach, goal_ball=sw_act.material)
                            if self._mechanism_unreachable(sw_g, entry.state):
                                continue
                            sw_sk = self._seeker(sector, there, entry, 0, guide=sw_g, objective=sw_act)
                            try:
                                sw_goal = sw_sk.seek(min(RETRY_TRIES, SWITCH_TRIES))
                                spent += sw_sk.tries
                                if sw_goal is not None and sw_goal.sim is not None:
                                    approach.extend(commands(sw_goal))
                                    before.extend(labels(sw_goal))
                                    nxt = sw_goal.sim.fork()
                                    if entry is not sim:
                                        entry.close()
                                    entry = nxt
                                    self.log(f'  reopened {sw_search.part} at frame {entry.state.frame}; {sw_sk.tries} tries')
                                    break
                            finally:
                                sw_sk.close()
                        break
            if not cleared_any or entry is sim:
                return None
            seeker = self._seeker(sector, there, entry, 0)
            seeker.plateau_tries = 5000
            attempt = _Attempt(seeker, approach=approach, approach_labels=before,
                               entry=entry, prior_tries=spent)
            entry = sim
            try:
                # Preserve real goal-search budget after clearing mechanisms rather than
                # starving continuation and discarding the cleared world state.
                final_budget = max(tries - spent, tries * 3 // 4)
                probe_cap = final_budget
                if stopped_short and (
                    (getattr(self, '_aids', False) and getattr(self, '_aids_help', False))
                    or (
                        not getattr(self, '_pushers_at_hand', False)
                        and getattr(self, '_pushers_at_hand_help', False)
                    )
                ):
                    probe_cap = min(final_budget, RETRY_TRIES)
                root_node = getattr(seeker, 'root', None)
                root_st = getattr(root_node, 'state', None)
                if root_st is not None and (
                    root_st.checkpoints > sim.state.checkpoints or root_st.finished
                ):
                    attempt.goal = root_node
                else:
                    attempt.goal = seeker.seek(max(1, probe_cap))
                root = getattr(seeker, 'root', None)
                if (
                    attempt.goal is None
                    and probe_cap < final_budget
                    and root is not None
                    and root.left < NOWHERE
                ):
                    best_left = min(
                        (node.left for node in getattr(seeker, 'nodes', {}).values()),
                        default=root.left,
                    )
                    if best_left < root.left * 0.55:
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

    def _prune_bypassed_stacks(
        self,
        sector: int,
        there: State,
        entry: Sim,
        pending: deque[Objective],
        *,
        cleared_stack: LowerStack | None = None,
    ) -> None:
        """Drop parallel LowerStacks left behind after a one-way downhill exit or
        multi-lane cascade when the live route onward avoids them."""
        state = entry.state
        probe_sk = self._seeker(sector, there, entry, 0)
        try:
            live_fn = getattr(probe_sk, 'live_guide', None)
            if live_fn is None:
                return
            lw = live_fn().ways
        finally:
            probe_sk.close()
        next_obj = next((m for m in pending if not isinstance(m, LowerStack)), None)
        target = (
            next_obj.approach
            if next_obj is not None
            else self.ground.marks[self.goals[sector - 1]]
        )
        t_ball = next_obj.material if next_obj is not None else None
        lg = Guide(lw, target, goal_ball=t_ball)
        lg.start_from(state.at, state.ball)
        if lg.remaining(state.at, state.ball) >= NOWHERE:
            return
        steps = lg.steps(state.at, state.ball, math.inf)
        has_unknown_or_hard = any(
            (
                (rk := lw.kinds[k][2] if lw.kinds[k][0] == 'grade' else lw.kinds[k])[0] == 'unknown'
                or (rk[0] == 'flight' and rk[1] > EASY)
            )
            for _, _, _, k in steps
        )
        pts = [lg.place(v) for _, v, _, _ in steps]
        deployed_tiers = []
        if not has_unknown_or_hard:
            deployed_tiers = [
                other.crate[1]
                for other in pending
                if isinstance(other, LowerStack) and other.deployed(state)
            ]
            if cleared_stack is not None:
                deployed_tiers.append(cleared_stack.crate[1])
        kept: list[Objective] = []
        for item in pending:
            if (
                isinstance(item, LowerStack)
                and not item.deployed(state)
                and not any(
                    math.dist(p, item.crate) < 8.0 or math.dist(p, item.start) < 8.0
                    for p in pts
                )
            ):
                if item.crate[1] > state.at[1] + 3.5:
                    continue
                if any(abs(ty - item.crate[1]) <= 2.5 for ty in deployed_tiers):
                    continue
            kept.append(item)
        if len(kept) != len(pending):
            pending.clear()
            pending.extend(kept)

    def _return_flap(
        self, flap: FlipFlaps, there: State, entry: Sim, sector: int,
    ) -> FlipFlaps | None:
        """If flipping a P_Modul_19 raised its twin flap blocking an immediate return loop
        toward the sector goal, return a follow-up FlipFlaps objective to tip the twin flap."""
        state = entry.state
        cur_axes = (state.turns or {}).get(flap.body)
        body_info = (state.bodies or {}).get(flap.body)
        if cur_axes is None or len(cur_axes) < 9 or body_info is None:
            return None
        cx, cy, cz = body_info[1]
        fx, fy, fz = flap.flap_at
        rx, rz = 2.0 * cx - fx, 2.0 * cz - fz
        if math.hypot(rx - fx, rz - fz) < 2.0:
            return None
        rdx, rdz = -flap.towards[0], -flap.towards[1]
        ways = self.ways(there)
        app_raw = (rx - 7.5 * rdx, fy, rz - 7.5 * rdz)
        app_node = nearest(ways.ground, app_raw, 4)
        if app_node is None:
            return None
        ap = ways.place(app_node)
        if math.hypot(ap[0] - app_raw[0], ap[2] - app_raw[2]) > 4.5:
            return None
        # Only queue the return flip when the live route to the goal fails to advance cleanly
        # onward (turns back across the just-cleared flap or hits an unknown break at the twin).
        probe_sk = self._seeker(sector, there, entry, 0)
        try:
            live_fn = getattr(probe_sk, 'live_guide', None)
            if live_fn is None:
                return None
            lg = live_fn()
            lg.start_from(state.at, state.ball)
            live_steps = lg.steps(state.at, state.ball, math.inf)
            turns_back = any(
                math.hypot(lg.place(v)[0] - fx, lg.place(v)[2] - fz) < 4.5
                for _, v, _, _ in live_steps[:30]
            )
            twin_unknown = any(
                lg.ways.kinds[k][0] == 'unknown'
                and math.hypot(lg.place(u)[0] - rx, lg.place(u)[2] - rz) < 10.0
                for u, _, _, k in live_steps
            )
            if not (turns_back or twin_unknown):
                return None
            # Reject when the live route already drops through the opened trapdoor below twin.
            if any(
                math.hypot(lg.place(u)[0] - rx, lg.place(u)[2] - rz) < 5.0
                and lg.place(v)[1] < fy - 3.0
                for u, v, _, _ in live_steps
            ):
                return None
        finally:
            probe_sk.close()
        cand = FlipFlaps(
            flap.part, flap.body, (rx, cy, rz), (rdx, rdz),
            tuple(cur_axes[:9]), material=flap.material, through=True,
        )
        g_app = Guide(ways, cand.approach, goal_ball=cand.material)
        g_app.start_from(state.at, state.ball)
        app_cost = g_app.remaining(state.at, state.ball)
        if app_cost > 220.0 or any(
            ways.kinds[k][0] == 'unknown'
            for _, _, _, k in g_app.steps(state.at, state.ball, math.inf)
        ):
            return None
        far_pt = (rx + 7.5 * rdx, fy, rz + 7.5 * rdz)
        goal = self.ground.marks[self.goals[sector - 1]]
        g_goal = Guide(ways, goal)
        g_goal.start_from(state.at, state.ball)
        g_goal.start_from(far_pt, cand.material)
        if g_goal.remaining(far_pt, cand.material) >= g_goal.remaining(state.at, state.ball) - 10.0:
            return None
        return cand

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
        if root_state is not None and tried >= 500 and len(seeker.nodes) <= 80:
            origin = root_state.at
            if all(
                getattr(node, 'state', None) is not None
                and math.dist(node.state.at, origin) < 15.0
                for node in seeker.nodes.values()
            ):
                if lost >= 0.65 * tried:
                    return True
                obj = getattr(seeker, 'objective', None)
                far_from_obj = (
                    obj is None
                    or not hasattr(obj, 'approach')
                    or math.dist(origin, obj.approach) >= 12.0
                )
                if (
                    far_from_obj
                    and tried >= 1200
                    and len(seeker.nodes) <= 50
                    and all(
                        math.dist(node.state.at, origin) < 12.0
                        for node in seeker.nodes.values()
                    )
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
        full_ways = ways
        if (
            isinstance(objective, (LowerStack, PressSwitch))
            and not getattr(ways, 'terrain_search', True)
            and hasattr(self, 'loose')
        ):
            lkey = frozenset(p.name for p in self.loose(there).values())
            full_ways = getattr(self, '_ways', {}).get(lkey, ways)
        if isinstance(objective, LowerStack):
            actions = self._stack_actions(objective, full_ways, start)
            return _MechanismSearch(objective.part, 'stack', full_ways, actions, STACK_TRIES)
        if isinstance(objective, DropBridge):
            fitted = self._fit_drop_bridge(objective, ways)
            actions = [fitted]
            alt = 'Wood' if fitted.material == 'Stone' else 'Stone'
            if not self._target_unreachable(ways, fitted.approach, start, goal_ball=alt):
                actions.append(replace(fitted, material=alt))
            limit = BRIDGE_TRIES + BRIDGE_TRIES // 2 if len(actions) > 1 else BRIDGE_TRIES
            return _MechanismSearch(fitted.part, 'drawbridge', ways, actions, limit)
        if isinstance(objective, FlipFlaps):
            fx, fy, fz = objective.flap_at
            fdx, fdz = objective.towards
            far_pt = (fx + 7.5 * fdx, fy, fz + 7.5 * fdz)
            far_node = nearest(ways.ground, far_pt, 3)
            has_far = (
                far_node is not None
                and math.hypot(
                    ways.place(far_node)[0] - far_pt[0], ways.place(far_node)[2] - far_pt[2],
                ) <= 3.5
                and abs(ways.place(far_node)[1] - fy) <= 3.0
            )
            primary = replace(objective, through=True) if has_far else objective
            actions = [primary]
            alt = 'Wood' if objective.material == 'Stone' else 'Stone'
            if not self._target_unreachable(ways, objective.approach, start, goal_ball=alt):
                actions.append(replace(objective, material=alt))
            elif has_far:
                actions.append(objective)
            limit = BRIDGE_TRIES + BRIDGE_TRIES // 2 if len(actions) > 1 else BRIDGE_TRIES
            return _MechanismSearch(objective.part, 'flaps', ways, actions, limit)
        if isinstance(objective, SurfBall):
            fx, fy, fz = objective.fan_at
            layers = ways.ground.layers
            # Prefer a flat non-fan staging spot right beside the fan so Paper matches on roll-in.
            stage = objective.fan_at
            for dist_s in (5.0, 6.0, 4.0):
                picked = None
                for sx_o, sz_o in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                    px, pz = fx + dist_s * sx_o, fz + dist_s * sz_o
                    ci, cj = math.floor(px / CELL), math.floor(pz / CELL)
                    hs = layers.get((ci, cj), ())
                    cand = next((h for h in hs if abs(h - fy) <= 2.0 and (ci, cj, h) not in ways.ground.rails), None)
                    if cand is not None:
                        picked = (px, cand, pz)
                        break
                if picked is not None:
                    stage = picked
                    break
            return _MechanismSearch(
                objective.part, 'surf', ways,
                [ReachFloor(objective.part, stage, objective.material, radius=5.0)],
                SWITCH_TRIES,
            )
        if isinstance(objective, ClimbHelix):
            return _MechanismSearch(
                objective.part, 'helix', ways,
                [ReachFloor(objective.part, objective.entry_at, objective.material, radius=5.5)],
                RETRY_TRIES,
            )
        if isinstance(objective, RideRaft):
            return _MechanismSearch(
                objective.part, 'raft', ways,
                [ReachFloor(objective.part, objective.entry_at, objective.material, radius=6.0)],
                SWITCH_TRIES,
            )
        if isinstance(objective, EscortChute):
            return _MechanismSearch(
                objective.part, 'escort', ways,
                [ReachFloor(objective.part, objective.entry_at, objective.material, radius=6.0)],
                SWITCH_TRIES,
            )
        if isinstance(objective, EscortConvoy):
            return _MechanismSearch(
                objective.part, 'convoy', ways,
                [ReachFloor(objective.part, objective.entry_at, objective.material, radius=6.0)],
                SWITCH_TRIES,
            )
        if isinstance(objective, TipSeesaw):
            hx, _, hz = objective.high_at
            tdx, tdz = objective.towards
            exit_pt = (hx + 4.5 * tdx, objective.low_at[1], hz + 4.5 * tdz)
            exit_node = nearest(ways.ground, exit_pt, 3)
            has_exit = (
                exit_node is not None
                and math.hypot(
                    ways.place(exit_node)[0] - exit_pt[0], ways.place(exit_node)[2] - exit_pt[2],
                ) <= 3.5
                and abs(ways.place(exit_node)[1] - objective.low_at[1]) <= 4.0
            )
            primary = replace(objective, through=True) if has_exit else objective
            actions = [primary]
            alt = 'Stone' if objective.material == 'Wood' else 'Wood'
            if not self._target_unreachable(ways, objective.approach, start, goal_ball=alt):
                actions.append(replace(primary, material=alt))
            elif has_exit:
                actions.append(objective)
            limit = BRIDGE_TRIES + BRIDGE_TRIES // 2 if len(actions) > 1 else BRIDGE_TRIES
            return _MechanismSearch(objective.part, 'seesaw', ways, actions, limit)
        if isinstance(objective, ClearFan):
            actions = [objective]
            alt = 'Stone' if objective.material == 'Wood' else 'Wood'
            if not self._target_unreachable(ways, objective.approach, start, goal_ball=alt):
                actions.append(replace(objective, material=alt))
            return _MechanismSearch(objective.part, 'fan blocker', ways, actions, BRIDGE_TRIES)
        if isinstance(objective, RaiseLift):
            wood = replace(objective, wall_radius=8.8, push_frames=75)
            full_ways = ways
            if not ways.terrain_search and hasattr(self, '_ways') and hasattr(self, 'loose'):
                key = frozenset(p.name for p in self.loose(there).values())
                full_ways = self._ways.get(key, ways)
            exit_to = self._lift_exit(objective, ways)
            stone = replace(
                objective, material='Stone', wall_radius=7.4, push_frames=90, exit_to=exit_to,
            )
            stone_ok = exit_to is not None and not self._target_unreachable(
                ways, objective.approach, start, goal_ball='Stone',
            )
            preferred = self._pick_heavy_ball(full_ways, start, objective.approach, stone_bias=-40.0)
            if stone_ok and preferred == 'Stone':
                wood_ok = not self._target_unreachable(
                    full_ways, objective.approach, start, goal_ball='Wood',
                )
                actions = [stone, wood] if wood_ok else [stone]
            else:
                actions = [wood, stone] if stone_ok else [wood]
            limit = LIFT_TRIES + LIFT_TRIES // 2 if len(actions) > 1 else LIFT_TRIES
            return _MechanismSearch(objective.part, 'lift', ways, actions, limit)
        actions = self._mechanism_actions(objective, there, ways=full_ways)
        if isinstance(objective, PressSwitch):
            alt = 'Wood' if objective.ball == 'Stone' else 'Stone'
            if not self._target_unreachable(full_ways, objective.approach, start, goal_ball=alt):
                actions.append(replace(objective, ball=alt))
            limit = SWITCH_TRIES * 7 // 4 if len(actions) > 1 else SWITCH_TRIES
            return _MechanismSearch(objective.switch.part, 'switch', full_ways, actions, limit)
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
            if not any(math.dist(p, (x, y - BALL_UP, z)) < 7.0 for p in path):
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
    def _stack_far_blocked(stack: LowerStack, ways: Ways) -> bool:
        """True when a static wall or guard rail blocks the 5-unit crate from sliding clear."""
        spans = getattr(ways.ground, 'spans', None)
        if not spans:
            return False
        cx, _, cz = stack.crate
        ay = stack.approach[1]
        dx, dz = stack.axis
        mod = stack.part.split(':', 1)[0] + ':'
        for along in (5.0, 5.5, 6.0, 6.5, 7.0):
            cell = (math.floor((cx + along * dx) / CELL), math.floor((cz + along * dz) / CELL))
            hs = ways.ground.layers.get(cell, ())
            has_own_or_pushable = False
            for k, h in enumerate(hs):
                if abs(h - ay) > 6.0:
                    continue
                part = ways.on_top.get((*cell, k)) or ways.in_way.get((*cell, k))
                if part is not None:
                    pk = part_kind(part)
                    if part.startswith(mod) or pk.startswith(('P_Ball_', 'P_Box_')):
                        has_own_or_pushable = True
                        break
            if has_own_or_pushable:
                continue
            for lo, hi in spans.get(cell, ()):
                if lo < ay + 4.5 and hi > ay + 1.5:
                    return True
        return False

    @staticmethod
    def _stack_actions(stack: LowerStack, ways: Ways, state: State) -> list[LowerStack]:
        dx, dz = stack.axis
        raw_sides = [stack, replace(stack, axis=(-dx, -dz))]
        fitted_sides: list[tuple[bool, LowerStack]] = []
        for side in raw_sides:
            retreats = Solver._stack_retreats(side, ways)
            fitted = side
            if retreats is not None:
                tight = abs(retreats[0][0])
                fitted = replace(
                    side,
                    retreats=retreats,
                    back=tight if tight < 6.5 else None,
                )
            fitted_sides.append((Solver._stack_far_blocked(side, ways), fitted))

        def sort_key(entry: tuple[bool, LowerStack]) -> tuple[bool, float]:
            blocked, action = entry
            guide = Guide(ways, action.approach, goal_ball=action.material)
            guide.start_from(state.at, state.ball)
            return (blocked, guide.remaining(state.at, state.ball))

        actions = []
        for _, fitted in sorted(fitted_sides, key=sort_key):
            if Solver._stack_runout(fitted, ways):
                actions.append(replace(fitted, both=True))
            else:
                actions.append(fitted)
        return actions

    @staticmethod
    def _stack_retreats(
        stack: LowerStack, ways: Ways,
    ) -> tuple[tuple[float, float, float, float], ...] | None:
        """Compute supported, non-foreign-trafo retreat coordinates behind a stack crate.

        Returns None when all default (-11.35 / -14.85, side in (+3.4, -3.4, 0)) lines are safe.
        """
        cx, _, cz = stack.crate
        ay = stack.approach[1]
        dx, dz = stack.axis
        layers = ways.ground.layers
        switches = ways.switch

        def safe(along: float, across: float) -> bool:
            px = cx + along * dx - across * dz
            pz = cz + along * dz + across * dx
            cell = (math.floor(px / CELL), math.floor(pz / CELL))
            hs = layers.get(cell)
            if not hs:
                return False
            for k, h in enumerate(hs):
                if abs(h - ay) <= 2.0 and (*cell, k) not in ways.dead:
                    sw = switches.get((*cell, k))
                    if sw is None or sw == 'Stone':
                        return True
            return False

        def line_safe(a0: float, x0: float, a1: float, x1: float) -> bool:
            dist = math.hypot(a1 - a0, x1 - x0)
            steps = max(1, int(math.ceil(dist / 1.0)))
            return all(
                safe(a0 + (a1 - a0) * i / steps, x0 + (x1 - x0) * i / steps)
                for i in range(steps + 1)
            )

        defaults = (3.4, -3.4, 0.0)
        if all(
            safe(-11.35, side) and line_safe(-11.35, side, -14.85, side)
            for side in defaults
        ):
            return None

        max_back = 0.0
        for d in (5.0, 5.5, 6.0, 6.5, 7.0, 7.5, 8.0, 9.0, 10.0, 11.0, 12.0, 13.0, 14.0, 15.0):
            if safe(-d, 0.0):
                max_back = d
            elif d >= 6.0 and max_back > 0.0:
                break

        found: list[tuple[float, float, float, float]] = []
        if max_back >= 9.0:
            stage = -min(11.35, max_back - 1.5)
            exit_a = -min(14.85, max_back - 0.5)
            for side in defaults:
                if safe(stage, side) and line_safe(stage, side, exit_a, side):
                    found.append((stage, side, exit_a, side))
            if not found:
                found.append((stage, 0.0, exit_a, 0.0))

        # Tight ledge or foreign trafo close behind: retreat laterally along the T-junction road.
        if 5.0 <= max_back < 11.5:
            if max_back < 6.0:
                ledges: tuple[float, ...] = (-max(5.2, max_back),)
            else:
                base_ledge = -min(7.0, max(5.5, max_back - 1.0))
                ledges = (base_ledge, -6.5) if max_back >= 7.0 and base_ledge != -6.5 else (base_ledge,)
            for ledge in ledges:
                for sign in (1.0, -1.0):
                    picked = None
                    for margin in (4.0, 3.0, 2.0, 0.0):
                        for lat in (7.5, 6.0, 5.5, 5.0, 4.5):
                            if line_safe(ledge, 0.0, ledge, sign * (lat + margin)):
                                picked = sign * lat
                                break
                        if picked is not None:
                            break
                    if picked is not None:
                        found.append((ledge, 0.0, ledge, picked))

        return tuple(found) if found else None

    @staticmethod
    def _fit_drop_bridge(bridge: DropBridge, ways: Ways) -> DropBridge:
        """Clamp DropBridge staging/retreat inside narrow T-junction ledges behind its hinge."""
        if bridge.paddle is not None:
            return bridge
        hx, hy, hz = bridge.hinge
        dx, dz = bridge.towards

        def safe(px: float, pz: float) -> bool:
            cell = (math.floor(px / CELL), math.floor(pz / CELL))
            hs = ways.ground.layers.get(cell)
            if not hs:
                return False
            return any(
                (*cell, k) not in ways.dead and abs(ny - hy) <= 2.5
                for k, ny in enumerate(hs)
            )

        max_back = 0.0
        seen_floor = False
        for step_i in range(2, 18):  # 1.0 .. 8.5 in 0.5 steps
            d = step_i * 0.5
            if safe(hx - d * dx, hz - d * dz):
                seen_floor = True
                max_back = d
            elif seen_floor:
                break
        if not seen_floor or max_back >= 7.0:
            return bridge
        stage = max(2.2, min(4.2, max_back - 2.0))
        bx, bz = hx - stage * dx, hz - stage * dz
        # Prefer the lateral retreat side that is level or higher (avoiding downhill ends of
        # sloped drawbridge rows such as stacked bridge arrays).
        retreat: tuple[float, float] | None = None
        best_score = (-math.inf, 0.0)
        for sign in (1.0, -1.0):
            for lat in (5.5, 4.0):
                rx, rz = bx - sign * lat * dz, bz + sign * lat * dx
                if all(
                    safe(bx + (rx - bx) * t / 4.0, bz + (rz - bz) * t / 4.0)
                    for t in range(1, 5)
                ):
                    rcell = (math.floor(rx / CELL), math.floor(rz / CELL))
                    rhs = ways.ground.layers.get(rcell, ())
                    ry = min(rhs, key=lambda v: abs(v - hy)) if rhs else hy
                    has_more = 1.0 if safe(rx - sign * 2.5 * dz, rz + sign * 2.5 * dx) else 0.0
                    score = (has_more, ry)
                    if score > best_score:
                        best_score = score
                        retreat = (rx, rz)
                    break
        return replace(bridge, back=stage, retreat=retreat)

    @staticmethod
    def _lift_exit(lift: RaiseLift, ways: Ways) -> tuple[float, float] | None:
        """Find a static upper exit road target beyond a P_Modul_03 lift rim."""
        cx, cy, cz = lift.centre
        gx, _, gz = lift.gate
        gl = math.hypot(gx - cx, gz - cz) or 1.0
        gux, guz = (gx - cx) / gl, (gz - cz) / gl
        mod = lift.part.split(':', 1)[0] + ':'
        layers = ways.ground.layers
        on_top = ways.on_top
        dead = ways.dead
        ordered_walls = sorted(
            lift.walls,
            key=lambda w: ((w[0] - cx) * gux + (w[1] - cz) * guz) / (math.hypot(w[0] - cx, w[1] - cz) or 1.0),
        )
        for wx, wz in ordered_walls:
            wl = math.hypot(wx - cx, wz - cz)
            if wl < 1e-6:
                continue
            ux, uz = (wx - cx) / wl, (wz - cz) / wl
            hits = 0
            best_r = 0.0
            for r in (11.0, 13.0, 15.0, 17.0, 19.0, 21.0, 23.0):
                ci = math.floor((cx + r * ux) / CELL)
                cj = math.floor((cz + r * uz) / CELL)
                found_here = False
                for di in (-1, 0, 1):
                    for dj in (-1, 0, 1):
                        for k, h in enumerate(layers.get((ci + di, cj + dj), ())):
                            node = (ci + di, cj + dj, k)
                            if node in dead or (on_top.get(node) or '').startswith(mod):
                                continue
                            if cy + 2.0 <= h <= cy + 25.0:
                                found_here = True
                                break
                        if found_here:
                            break
                    if found_here:
                        break
                if found_here:
                    hits += 1
                    best_r = r
            if hits >= 2:
                return (cx + best_r * ux, cz + best_r * uz)
        return None

    @staticmethod
    def _stack_runout(stack: LowerStack, ways: Ways) -> bool:
        """Check that the road beyond the crate leads out of the mechanism."""
        cx, _, cz = stack.crate
        ay = stack.approach[1]
        dx, dz = stack.axis
        far = nearest(ways.ground, stack.far_floor, 2)
        if far is None or math.dist(ways.place(far), stack.far_floor) > 1.5:
            far = None
            for along in (7.0, 9.0):
                probe = (cx + along * dx, ay, cz + along * dz)
                cand = nearest(ways.ground, probe, 2)
                if cand is None:
                    continue
                px, py, pz = ways.place(cand)
                if math.hypot(px - probe[0], pz - probe[2]) <= 2.0 and -3.5 <= py - ay <= 3.5:
                    far = cand
                    break
            if far is None:
                return False
        pending, seen = [far], {far}
        while pending:
            node = pending.pop()
            _, height, _ = ways.place(node)
            for step, _ in neighbours(ways.ground, node):
                if step in seen:
                    continue
                blocked = False
                for mapping in (ways.in_way, ways.on_top):
                    part = mapping.get(step)
                    if part is not None:
                        pk = part_kind(part)
                        if not (pk.startswith('P_Ball_') or pk.startswith('P_Box_')):
                            blocked = True
                            break
                if blocked:
                    continue
                x, y, z = ways.place(step)
                if (
                    (x - cx) * dx + (z - cz) * dz < 3.0
                    or abs(y - height) > MOST_RISE
                    or y < ay - 3.5
                ):
                    continue
                if math.hypot(x - cx, z - cz) >= 15.0:
                    return True
                seen.add(step)
                pending.append(step)
        return False

    @staticmethod
    def _target_unreachable(
        ways: Ways,
        goal: Point3,
        state: State,
        *,
        goal_ball: str | None = None,
        flight_doubt: float = DOUBT,
    ) -> bool:
        """Fast check for `_mechanism_unreachable` reusing `ways.forward_tree` when 0-break reachable."""
        if not state.ball:
            return False
        ft = ways.forward_tree(state.at, state.ball, flight_doubt=flight_doubt)
        if ft is not None and ft.cost(goal, goal_ball=goal_ball) < NOWHERE:
            return False
        return Solver._mechanism_unreachable(
            Guide(ways, goal, goal_ball=goal_ball, flight_doubt=flight_doubt), state,
        )

    @staticmethod
    def _mechanism_unreachable(guide: Guide, state: State) -> bool:
        """Whether reaching the mechanism requires crossing an unsupported empty void."""
        if not state.ball:
            return False
        guide.start_from(state.at, state.ball)
        if guide.remaining(state.at, state.ball) >= NOWHERE:
            return True
        for prev_node, next_node, _, kind_idx in guide.steps(state.at, state.ball, math.inf):
            kind = guide.ways.kinds[kind_idx]
            if kind[0] != 'unknown':
                continue
            a, b = guide.place(prev_node), guide.place(next_node)
            by = kind[1] if len(kind) > 1 else ''
            if by == '' and (math.dist(a, b) > 12.0 or b[1] - a[1] > 4.0):
                return True
            if b[1] - a[1] > 6.0 and not by.startswith(('P_Modul_03', 'P_Modul_08')):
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
        objective: PressSwitch | SlidePusher, there: State, *, ways: Ways | None = None,
    ) -> list[PressSwitch | SlidePusher]:
        """Try aligned loose stones before bringing the player to the mechanism."""
        if isinstance(objective, PressSwitch):
            x, y, z = objective.switch.pedal
            dx, dz = objective.switch.towards
        else:
            x, y, z = objective.start
            dx, dz = objective.pusher.axis
        layers = ways.ground.layers if ways is not None else None
        weights = []
        for body, (name, at) in (there.bodies or {}).items():
            if not name.startswith('P_Ball_Stone'):
                continue
            rx, rz = x - at[0], z - at[2]
            along = rx * dx + rz * dz
            if (
                5.0 < along
                and (along < 60.0 or (along < 90.0 and at[1] > y + 4.0))
                and abs(rx * dz - rz * dx) < 4.0
                and y - 2 <= at[1] < y + 20
            ):
                push_past = 0.0
                run_back = 8.0
                if isinstance(objective, PressSwitch) and layers is not None and at[1] > y + 4.0:
                    start_h = at[1] - BALL_UP
                    prev_h = start_h
                    max_h = start_h
                    crest_s = 0
                    for s in range(1, min(int(along), 45)):
                        ci = math.floor((at[0] + s * dx) / CELL)
                        cj = math.floor((at[2] + s * dz) / CELL)
                        hs = layers.get((ci, cj))
                        if not hs:
                            continue
                        cand = min(hs, key=lambda h: abs(h - prev_h))
                        if abs(cand - prev_h) > MOST_RISE:
                            continue
                        prev_h = cand
                        if cand > max_h + 0.02:
                            max_h = cand
                            crest_s = s
                        elif cand < max_h - 1.5:
                            break
                    if max_h > start_h + 0.5 and crest_s > 4:
                        push_past = float(crest_s) + 1.0
                        pb_h = start_h
                        clear_b = 8
                        for b in range(1, 29):
                            ci = math.floor((at[0] - b * dx) / CELL)
                            cj = math.floor((at[2] - b * dz) / CELL)
                            hs = layers.get((ci, cj))
                            if not hs:
                                break
                            cand = min(hs, key=lambda h: abs(h - pb_h))
                            if abs(cand - pb_h) > 1.5 or abs(cand - start_h) > 3.0:
                                break
                            pb_h = cand
                            clear_b = b
                        run_back = float(max(8, min(28, clear_b - 2)))
                if isinstance(objective, PressSwitch) and (
                    (objective.ball == 'Stone' and along >= 60.0) or push_past > 4.0
                ):
                    extra = {'push_past': push_past, 'run_back': run_back} if push_past > 4.0 else {}
                    weights.append((
                        along,
                        replace(objective, weight=(body, at), weight_ball='Stone', **extra),
                    ))
                    weights.append((along + 0.01, replace(objective, weight=(body, at), **extra)))
                else:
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
