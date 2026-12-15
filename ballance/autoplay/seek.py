"""Finding a sector's way by trying, in the game itself.

The search keeps a tree of states the game has been in, each a waiting copy
of it (sim).  A state's place in the tree is its cell: where the ball is,
which ball, and what it has moved (the bodies off where they began).  A cell
keeps the state that came to it in the fewest frames.

Each turn takes the most promising states: few frames so far, little left to
the goal as the Guide guesses it, and not gone on from too often already.
From each, copies of the game try options side by side: the guide's way
ahead, near and far; then the same run flat out, to a side, or with a run
up from further back, and a stop;
then plain keys and pushes at the bodies near; then waiting; then at random.
A state is given the plainer options first and the others only as it is come
back to, so open ground costs a few tries and a hard place gets many; and
the states of one place share its turns, so a place that has kept the ball
gives each new state there the next options, not the plain ones again.

A try that loses the ball, or gets nowhere new, is blamed on the guide's
steps there, so the guess moves off what does not work; and every try along
the guide's way is counted in its book, by the kind of step it met, so what
is learnt at one place holds at the others like it.  The options along the
way are taken in the order they have got on before such a step.  A try that reaches
the checkpoint (or the level's end) ends the search: the commands from the
root to it are the way, and play again to the very same frames.

Only so many copies wait at once; a state whose copy was let go is made
again from its nearest waiting ancestor by its commands.

A way found is a way to beat (race): the search goes on with frames as
what counts, flat out along the guide's way, keeping the quickest way that
arrives.  It can be made shorter still (shorten): stretches of it are run in one
go along the guide's way, plainly and flat out, and kept where the whole
still arrives, sooner.  How sure it is, is counted by playing it a little
off (sure).
"""

from __future__ import annotations

import heapq
import math
import random
import select
from bisect import bisect_left
from collections import deque
from collections.abc import Callable, Collection
from dataclasses import dataclass, field, replace

import numpy as np

from .guide import BALL_UP, EASY, LONG_AIR_FRAMES, Flight, Guide, Lift, part_kind
from .modules import BridgeSwitch, Pusher
from .pool import JobFailed, PoolSim
from .sim import Sim
from ..runtime.control import (
    DOWN, LEFT, RIGHT, UP, State, non_ball_bodies_key, read_state as _state,
)
from .steer import SteerPoint, format_points, simplify

Point3 = tuple[float, float, float]
CELL = (2.0, 2.5)  # a cell of states: across, and up
FRAMES_A_CELL = 4.0  # frames the ball takes over a unit of the guide's cost
GREED = 2.5  # how much what is left counts beside the frames so far
AGAIN = 120.0  # frames a state costs more each time it is gone on from
LOST = 40.0  # and for each try from it that lost the ball, were they all to
BETTER = 10  # frames fewer that take a cell from the state holding it
LIVE = 320  # copies of the game waiting at once
ANCHOR_EVERY = 5  # keep sparse ancestor snapshots every N tree steps during eviction
TURN = 4  # states gone on from in a turn
WAIT_PATH_NEAR = 10.0  # distance from guide path to emit timed wait crossings
WAIT_FRAMES = 500  # frame cap for a wait-then-cross steer command
SLOWEST = 0.1  # units a frame: the least the ball is taken to make on a way
SPARE = 120  # frames more than that a try may take
LIFT_WAIT = 100  # extra frames to gain height in a fan
LIFT_CLEARANCE = (1.7, 2.5, 3.4)  # heights above the landing ball centre to try
TAIL = 45.0  # cells of the way past where a try ends that it is given, to see the road by
MOVED = 1.0  # a body this far off where it began has been moved
TURNED = 0.35  # one where it began, an axis of it this far off, has been turned (20 degrees)
STIR = (0.1, 0.02)  # a part changing this much in position or angle is still moving
WANDERS = 6  # places a body found moved by itself may be at, and not move by itself
GUIDES = 128  # guides kept for parts lying elsewhere than they began (the least used go)
GONE = 15.0  # one this far under it has fallen off
EARLY_STOP_DROP = 28.0  # opt-in steer miny margin below lowest waypoint (incl. lookahead)
EARLY_STOP_STALL = 65  # opt-in steer stall frame cap (within 0.35u radius, outside waits/trafos)
DRIVE_FIRST_MAX_TRIGGERS = 10  # max receding-horizon bursts per sector on new record-low left
DRIVE_FIRST_ADVANCE = 50.0  # new record-low remaining drop required to re-trigger drive_first
DRIVE_FIRST_SPECS = (
    (220, {}), (220, {'careful': True}), (220, {'rush': True}), (220, {'pace': 0.72}),
    (130, {}), (130, {'careful': True}), (130, {'rush': True}), (130, {'pace': 0.72}),
    (72, {}), (72, {'careful': True}), (72, {'rush': True}),
    (40, {'careful': True}), (40, {'rush': True}),
    (64, {'lift_clearance': LIFT_CLEARANCE[1]}),
    (28, {'careful': True, 'aside': 1.2}), (28, {'careful': True, 'aside': -1.2}),
)
RESTLESS = 0.3  # a body moving this far with the ball still moves by itself
ARM_RUN_UP = 8.0  # how far behind a rotating arm's paddle a run at it begins
LIFT_RISEN = 8.0  # a lift's floor this far over where it began has risen
IDLE_FRAMES = 600  # include mechanisms that wake after the sector starts
IDLE_STEP = 30  # sample interval for idle motion and oscillation bounds
OSC_SPAN = 1.5  # minimum excursion to treat a restless body as periodic
OSC_TRAVEL = 1.3  # total travel / span ratio separating oscillators from one-way drops
PHASE_NEAR = 22.0  # bucket nearby oscillating bodies within this distance of the ball
PHASE_BODIES = 2  # most nearest oscillating bodies tracked in a state's phase key
FAST_ALIGNED = 0.30  # aligned forward speed to keep a separate momentum slot in dynamic zones
SPEED_BETTER = 0.08  # aligned speed margin that replaces a slower holder in the fast slot
FAST_FRAME_MARGIN = 180  # frame window within which faster momentum can win the fast slot
DYNAMIC_AHEAD = 24.0  # lookahead distance to detect jumps, slopes, or mechanisms ahead
SUPPORT = (-1.0, 5.0)  # the ball's middle is this far above ground it is on
SETTLE = 30  # frames at a time a ball in the air or changing is waited for
IN_TRAFO = (2.2, -1.0, 7.0)  # a ball this near a trafo, this far over it, is being changed
SETTLES = 12
SPOT = (8.0, 5.0)  # a spot of states: across, and up
SPOT_TURNS = 3  # turns had in a spot that count as one more for each state there
RUN_BACK = (20.0, 40.0, 65.0, 100.0)  # how far back the way it came the ball is taken for a run
RUN_ON = 16.0  # and how far past where it stood it runs
PUSH_NEAR = 22.0  # bodies this near are pushed at
PUSH_FROM = 6.0  # from this far off
PUSH_FRAMES = 90
PUSH_ARM_SPAN = 16.0  # a long, narrow body can be turned by pushing off centre
PUSH_ARM_REACH = 34.0  # the approach can start at the far end of its clear floor
PUSH_ARM_THROUGH = 360
PUSH_ARM_SETTLE = 140  # allow a part hit by the turning arm to move as well
DEATH_BLAME, STALL_BLAME = 8.0, 4.0
ON_LINE = 1.0  # ground this near a straight line's height is under it
BESIDE_LINE = 1.5  # and this near, a cell to each side
FAR_LINE = 40  # points of a way a straight line may pass
SPEEDS = 0.2  # units a frame: the bands of speed states are told apart by, racing
RACE_PACE = 5.0  # frames a unit of the guide's cost counts for, racing: twice what it needs
RACE_FASTEST = 0.6  # units a frame: more than the ball makes over any stretch
RACE_AGAIN = 20.0  # frames a state costs more each time it is gone on from, racing
SEED_NEAR = 3.0  # a state this near one of the way found is given what that one did
RACE_BETTER = 3  # frames fewer that take a cell from its state, racing
RACE_SPEED_BETTER = 0.06  # aligned speed gain that wins a Pareto racing cell tie
RACE_FRAME_DOMINATE = 12  # frame lead that dominates regardless of aligned speed
EXIT_FRAME_MARGIN = 45  # frame window to retain fast-exit checkpoint arrivals for sector beam
EXIT_BB_DIST = 30.0  # distance near checkpoint where B&B permits exit-velocity slack
EXIT_BB_MARGIN = 25  # frame slack near checkpoint when goal_pool > 1
RACE = (  # the options of a state's first turn, racing: label, cells, how
    ('rush 16', 16, {'rush': True}), ('rush 32', 32, {'rush': True}),
    ('rush 64', 64, {'rush': True}),
    ('cut 16', 16, {'rush': True, 'tight': True}),
    ('cut 32', 32, {'rush': True, 'tight': True}),
    ('cut 64', 64, {'rush': True, 'tight': True}),
    ('pace 32', 32, {'pace': 1.35}),
    ('pace 48 fast', 48, {'pace': 1.55}),
    ('go 32', 32, {}),
)
SKIPS = (2, 3, 5, 8, 12)  # steps of a way replaced by one, when it is made shorter
OFF_WAY = 6.0  # a state this far off the guide's way is not one it leads to
AT_ONCE = 48  # ways tried side by side
SAME_PLACE = 3.0  # a stretch run in one go ends where the way was, this near
ALONG = (  # the options along the guide's way: family, cells, how
    ('go', 8, {}), ('go', 16, {}), ('go', 32, {}),
    ('rush', 8, {'rush': True}), ('rush', 16, {'rush': True}),
    ('aside', 8, {'aside': 1.5}), ('aside', 8, {'aside': -1.5}),
    ('stop', 6, {'stop': True}),
    ('runup', 16, {'back': 10.0}),
    ('careful', 8, {'careful': True}), ('careful', 16, {'careful': True}),
)
NARROW_LOOKAHEAD = 24.0  # cells ahead scanned for narrow rails or ledges
CAREFUL_TOLERANCE = 0.12  # tighter centerline simplification on narrow beams/rails
CAREFUL_ALONG = (
    ('careful', 32, {'careful': True}),
    ('careful', 16, {'careful': True}),
    ('careful', 8, {'careful': True}),
)
KEYS = (UP, DOWN, LEFT, RIGHT, UP | LEFT, UP | RIGHT, DOWN | LEFT, DOWN | RIGHT)


@dataclass(eq=False)
class Node:
    parent: Node | None
    label: str  # the option that led here
    commands: tuple[str, ...]  # from the parent's state to this
    state: State
    key: tuple
    left: float  # the guide's cost to the goal, when last asked
    sim: Sim | None
    version: int = -1  # the guide's, when asked
    rounds: int = 0  # times gone on from
    spent: bool = False  # nothing more to try from it
    came: dict = field(default_factory=dict)  # what its tries came to: outcome, how many
    guide: Guide | None = None  # the one for the world as it is here
    held: bool = True  # still its cell's state
    done: bool = False  # at the goal
    aligned: float = 0.0  # forward speed along the guide's way at arrival
    depth: int = 0  # steps from root, used for sparse anchor preservation


@dataclass(frozen=True)
class Step:
    """A step of a way: the option taken, and the commands it came to."""

    label: str
    commands: tuple[str, ...]


@dataclass
class Try:
    parent: Node
    label: str
    commands: list[str]
    sim: Sim
    settles: int = 0
    way: float = 0.0  # cells of the guide's way it follows; 0: none
    family: str = ''  # of an option along the way: go, rush, aside, stop
    ahead: tuple = ()  # the kind of step it had to get past
    last: State | None = None  # the state its last answer before this one left
    pending: list[str] = field(default_factory=list)  # commands queued after the current one
    order: int = 0  # monotonic launch order for deterministic tie-breaking


def _behind_weight(weight: Point3, axis: tuple[float, float]) -> Point3:
    x, y, z = weight
    dx, dz = axis
    return x - 8.0 * dx, y - BALL_UP, z - 8.0 * dz


def _roll_weight(
    state: State, body: int, axis: tuple[float, float], label: str,
    *, retreat: bool = False, push_past: float = 0.0, run_back: float = 8.0,
) -> list[tuple[str, tuple[str, ...]]]:
    weight = (state.bodies or {}).get(body)
    if weight is None or math.dist(state.at, weight[1]) > max(17.0, run_back + 4.0):
        return []
    x, _, z = weight[1]
    dx, dz = axis
    x0, _, z0 = _behind_weight(weight[1], axis)
    if push_past > 4.0 and retreat:
        bx, bz = x - run_back * dx, z - run_back * dz
        rx, rz = x - 10.0 * dx, z - 10.0 * dz
        pf = max(240, min(520, int(180 + 10.0 * (run_back + push_past))))
        return [
            (label, (
                f'steer 240 0 {bx:g},{bz:g}',
                f'steer {pf} 0 {x + through * dx:g},{z + through * dz:g},,rush',
                f'steer 220 0 {rx:g},{rz:g}',
                'step 300 0',
            ))
            for through in (push_past, push_past + 4.0, push_past + 8.0)
        ]
    back = (f'steer 140 0 {x0:g},{z0:g}',) if retreat else ()
    throughs = (-1.0, 1.5, 3.0) if retreat else (1.5, 3.0)
    return [
        (label, (
            f'steer 230 0 {x0:g},{z0:g}',
            f'steer 120 0 {x + through * dx:g},{z + through * dz:g},,rush',
            *back,
            'step 240 0',
        ))
        for through in throughs
    ]


@dataclass(frozen=True, slots=True)
class PressSwitch:
    switch: BridgeSwitch
    body: int
    weight: tuple[int, Point3] | None = None
    ball: str = 'Stone'
    weight_ball: str | None = None
    push_past: float = 0.0
    run_back: float = 8.0

    @property
    def approach(self) -> Point3:
        x, y, z = self.switch.pedal
        dx, dz = self.switch.towards
        if self.weight is not None:
            return _behind_weight(self.weight[1], self.switch.towards)
        return x - 4.0 * dx, y, z - 4.0 * dz

    @property
    def material(self) -> str | None:
        return self.ball if self.weight is None else self.weight_ball

    def reached(self, state: State) -> bool:
        seen = (state.bodies or {}).get(self.body)
        if not (
            seen is not None and math.dist(self.switch.pedal, seen[1]) < 6.0
            and self.switch.opened((state.turns or {}).get(self.body))
        ):
            return False
        if self.weight is None:
            return True
        weight_body, weight_start = self.weight
        weight_now = (state.bodies or {}).get(weight_body)
        if weight_now is not None and math.dist(weight_now[1], weight_start) <= 3.0:
            return False
        px, py, pz = self.switch.pedal
        if math.dist(state.at, (px, py + BALL_UP, pz)) <= 8.0:
            return False
        if weight_start[1] > py + 4.0 and state.at[1] < weight_start[1] - 4.0:
            dx, dz = self.switch.towards
            rx, rz = state.at[0] - weight_start[0], state.at[2] - weight_start[2]
            if rx * dx + rz * dz > 0.0 and abs(rx * dz - rz * dx) < 8.0:
                return False
        return True

    def actions(self, state: State) -> list[tuple[str, tuple[str, ...]]]:
        dx, dz = self.switch.towards
        if self.weight is not None:
            if self.weight_ball is not None and state.ball != self.weight_ball:
                return []
            return _roll_weight(
                state, self.weight[0], self.switch.towards, 'roll weight onto switch',
                retreat=True, push_past=self.push_past, run_back=self.run_back,
            )
        x, y, z = self.switch.pedal
        if state.ball != self.ball or math.dist(state.at, (x, y + BALL_UP, z)) > 11.0:
            return []
        wait_frames = 60 if self.ball == 'Wood' else 22
        actions = [
            ('press switch', (
                f'steer 180 0 {x + dx - across * dz:g},{z + dz + across * dx:g},,rush',
                f'step {wait_frames} 0',
            ))
            for across in (0.0, -1.5, 1.5)
        ]
        if self.ball == 'Wood':
            actions.extend(
                ('press switch', (
                    f'steer 180 0 {x + 2.5 * dx - across * dz:g},{z + 2.5 * dz + across * dx:g},,push:90',
                    'step 45 0',
                ))
                for across in (0.0, -1.5, 1.5)
            )
        return actions


@dataclass(frozen=True, slots=True)
class SlidePusher:
    pusher: Pusher
    body: int
    start: Point3
    weight: tuple[int, Point3] | None = None
    run_back: float = 14.0
    ball: str | None = 'Stone'  # the ball that pushes the frame; None: the one the player has

    @property
    def approach(self) -> Point3:
        if self.weight is not None:
            return _behind_weight(self.weight[1], self.pusher.axis)
        p = self._on_axis(-(self.run_back + 0.5), grid=1.0)
        return p.x, self.start[1] - 1.1, p.z

    @property
    def material(self) -> str | None:
        return self.ball if self.weight is None else None

    def reached(self, state: State) -> bool:
        seen = (state.bodies or {}).get(self.body)
        return (
            seen is not None and math.dist(self.start, seen[1]) < 18.0
            and self.pusher.cleared(self.start, seen[1])
        )

    def _on_axis(self, travel: float, grid: float = 0.5) -> SteerPoint:
        x, _, z = self.start
        dx, dz = self.pusher.axis
        origin = x * dx + z * dz
        travel = round((origin + travel) / grid) * grid - origin
        return SteerPoint(x + travel * dx, z + travel * dz)

    def actions(self, state: State) -> list[tuple[str, tuple[str, ...]]]:
        if self.weight is not None:
            return _roll_weight(
                state, self.weight[0], self.pusher.axis, 'roll weight into pusher', retreat=True,
            )
        if (
            (self.material is not None and state.ball != self.material)
            or math.dist(state.at, self.approach) > 18.0
        ):
            return []
        end = self._on_axis(1.5)
        backs = [self.run_back]
        if self.run_back > 10.5:
            backs.append(9.5)
        elif self.run_back > 8.5:
            backs.append(8.0)
        return [
            ('slide pusher', (
                f'steer 420 0 {start.x:.9f},{start.z:.9f};{end.x:.9f},{end.z:.9f},,push:175',
            ))
            for back in backs
            for start in (self._on_axis(-back),)
        ]


@dataclass(frozen=True, slots=True)
class ReachFloor:
    part: str
    approach: Point3
    material: str | None = None
    avoid: str | None = None
    run_up: bool = False
    radius: float = 3.5

    def reached(self, state: State) -> bool:
        x, y, z = self.approach
        if (
            (self.material is not None and state.ball != self.material)
            or math.dist(state.at, (x, y + BALL_UP, z)) >= self.radius
        ):
            return False
        return not self.run_up or getattr(state, 'speed', 0.0) < 0.16

    def actions(self, state: State) -> list[tuple[str, tuple[str, ...]]]:
        if not self.run_up or (self.material is not None and state.ball != self.material):
            return []
        x, y, z = self.approach
        if math.dist(state.at, (x, y + BALL_UP, z)) > 12.0:
            return []
        return [('stage for run-up', (f'steer 180 0 {x:g},{z:g}',))]


@dataclass(frozen=True, slots=True)
class LowerStack:
    part: str
    crate: Point3
    stone: int
    start: Point3
    axis: tuple[float, float]
    through: bool = False
    both: bool = False
    retreats: tuple[tuple[float, float, float, float], ...] | None = None
    back: float | None = None  # optional tighter approach distance before a guard rail or cliff

    @property
    def approach(self) -> Point3:
        x, y, z = self.crate
        dx, dz = self.axis
        stage = 7.0 if self.back is None else self.back
        return x - stage * dx, y - 2.5, z - stage * dz

    @property
    def material(self) -> str:
        return 'Stone'

    @property
    def far_floor(self) -> Point3:
        x, _, z = self.crate
        dx, dz = self.axis
        return x + 7.0 * dx, self.approach[1], z + 7.0 * dz

    def _behind(self, at: Point3) -> float:
        dx, dz = self.axis
        return (self.crate[0] - at[0]) * dx + (self.crate[2] - at[2]) * dz

    def deployed(self, state: State) -> bool:
        """The stone has dropped into the gap and stayed aligned with it."""
        seen = (state.bodies or {}).get(self.stone)
        if seen is None:
            return False
        x, y, z = seen[1]
        return (
            3.7 <= self.start[1] - y <= 6.0
            and math.hypot(x - self.start[0], z - self.start[2]) < 2.0
        )

    def reached(self, state: State) -> bool:
        behind = self._behind(state.at)
        back_ok = behind >= 8.0 or (
            self.retreats is not None
            and behind >= 4.8
            and math.hypot(state.at[0] - self.crate[0], state.at[2] - self.crate[2]) >= 7.0
        )
        exited_through = behind <= -4.5
        exited = (
            (exited_through or back_ok)
            if self.both
            else (exited_through if self.through else back_ok)
        )
        dy_ball = state.at[1] - self.approach[1] - BALL_UP
        height_ok = abs(dy_ball) < BALL_UP or (
            exited_through
            and self.both
            and -12.0 < dy_ball < BALL_UP
            and abs(state.velocity[1]) <= 0.15
        )
        return self.deployed(state) and exited and height_ok

    def actions(self, state: State) -> list[tuple[str, tuple[str, ...]]]:
        if state.ball != self.material or math.dist(state.at, self.approach) > 12.0:
            return []
        x, _, z = self.crate
        dx, dz = self.axis

        def target(along: float, across: float = 0.0) -> str:
            return f'{x + along * dx - across * dz:.3f},{z + along * dz + across * dx:.3f}'

        through_actions = [
            ('dislodge crate and roll through', (
                f'steer {frames} 0 {target(8.0, side)},,rush',
                f'steer 140 0 {target(7.0)}',
                'step 90 0',
            ))
            for frames in (120, 170, 225) for side in (0.0, 1.25, -1.25)
        ]
        if self.retreats is None or any(r[0] <= -10.5 for r in self.retreats):
            through_actions[1:1] = [
                ('dislodge crate and roll through', (
                    f'steer 150 0 {target(-11.0, side)},,precision',
                    f'steer 185 0 {target(8.0, side)},,rush',
                    'step 120 0',
                ))
                for side in (0.0, 1.0, -1.0)
            ]
        if self.retreats is None:
            back_actions = [
                ('dislodge crate and back away', (
                    f'steer 150 0 {target(-11.35, side)}',
                    f'steer {frames} 0 {target(7.0)},,push:390',
                    f'steer 270 0 {target(-14.85, side)}',
                    'step 120 0',
                ))
                for frames in (190, 165, 215) for side in (3.4, -3.4, 0.0)
            ]
        else:
            frame_set = (175, 130, 235) if len(self.retreats) <= 3 else (140, 205)
            back_actions = []
            for frames in frame_set:
                for sa, sx, ea, ex in self.retreats:
                    if abs(ex - sx) > 2.5:
                        back_actions.append(('dislodge crate and back away', (
                            f'steer 150 0 {target(sa, sx)}',
                            f'steer {frames} 0 {target(7.0)},,push:390',
                            f'steer 160 0 {target(sa, sx)}',
                            f'steer 220 0 {target(ea, ex)}',
                            'step 120 0',
                        )))
                    else:
                        back_actions.append(('dislodge crate and back away', (
                            f'steer 150 0 {target(sa, sx)}',
                            f'steer {frames} 0 {target(7.0)},,push:390',
                            f'steer 270 0 {target(ea, ex)}',
                            'step 120 0',
                        )))
            # When a tight ledge limits run-up or a loose ball/box sits behind the crate,
            # a single push stalls partway; add concise two-hit rush-and-retreat attempts.
            has_far_blocker = any(
                bname.startswith(('P_Ball_', 'P_Box_'))
                and 1.5 <= (bp[0] - x) * dx + (bp[2] - z) * dz <= 9.0
                and abs(-(bp[0] - x) * dz + (bp[2] - z) * dx) <= 3.5
                and abs(bp[1] - self.crate[1]) <= 4.0
                for bname, bp in (state.bodies or {}).values()
            )
            sa0, sx0, ea0, ex0 = self.retreats[0]
            if abs(ex0 - sx0) > 2.5:
                for pf, tx in ((160, 4.0), (135, 5.5), (185, 5.5)):
                    back_actions.append(('dislodge crate (double push)', (
                        f'steer 150 0 {target(sa0, sx0)}',
                        f'steer {pf} 0 {target(tx)},,rush',
                        f'steer 150 0 {target(sa0, sx0)}',
                        f'steer {pf} 0 {target(tx)},,rush',
                        f'steer 160 0 {target(sa0, sx0)}',
                        f'steer 220 0 {target(ea0, ex0)}',
                        'step 120 0',
                    )))
            elif has_far_blocker:
                center = next((r for r in self.retreats if abs(r[1]) < 0.5), self.retreats[0])
                csa, csx, cea, cex = center
                run_a = min(csa, max(cea, -14.0))
                short_a = max(run_a, -9.5)
                for ra, f1, tx1, f2, tx2, settle in (
                    (short_a, 120, 1.0, 120, 2.0, 180),
                    (short_a, 135, 0.5, 135, 2.0, 180),
                    (run_a, 120, 1.0, 120, 2.0, 180),
                    (run_a, 155, 8.5, 105, 4.5, 120),
                    (run_a, 155, 8.5, 145, 6.0, 120),
                    (run_a, 155, 8.5, 185, 8.5, 120),
                ):
                    back_actions.append(('dislodge crate (double push)', (
                        f'steer 150 0 {target(ra, csx)}',
                        f'steer {f1} 0 {target(tx1)},,rush',
                        f'steer 160 0 {target(ra, csx)}',
                        f'steer {f2} 0 {target(tx2)},,rush',
                        f'steer 240 0 {target(ra if ra > cea else cea, cex)}',
                        f'step {settle} 0',
                    )))
                if self.both:
                    back_actions.append(('dislodge crate (double push through)', (
                        f'steer 150 0 {target(run_a, csx)}',
                        f'steer 155 0 {target(8.5)},,rush',
                        f'steer 160 0 {target(run_a, csx)}',
                        f'steer 185 0 {target(9.0)},,rush',
                        'step 120 0',
                    )))
        if self.both:
            return through_actions + back_actions
        return through_actions if self.through else back_actions


@dataclass(frozen=True, slots=True)
class DropBridge:
    part: str
    body: int
    hinge: Point3
    towards: tuple[float, float]
    material: str = 'Stone'
    # A rotating arm's far paddle (P_Modul_17): pushed against the fall, it
    # turns the arm, whose near end knocks the plank down.  None: push the plank.
    paddle: Point3 | None = None
    back: float | None = None  # optional tighter staging distance on narrow T-junction ledges
    retreat: tuple[float, float] | None = None  # optional safe lateral retreat point (x, z)

    @property
    def approach(self) -> Point3:
        dx, dz = self.towards
        if self.paddle is not None:
            x, y, z = self.paddle
            return x + ARM_RUN_UP * dx, y, z + ARM_RUN_UP * dz
        x, y, z = self.hinge
        stage = 5.5 if self.back is None else self.back
        return x - stage * dx, y, z - stage * dz

    def opened(self, axes: tuple | None) -> bool:
        """The drawbridge lies horizontally along its fall axis."""
        dx, dz = self.towards
        return axes is not None and abs(axes[1]) < 0.25 and abs(axes[0] * dx + axes[2] * dz) >= 0.9

    def reached(self, state: State) -> bool:
        if not self.opened((state.turns or {}).get(self.body)):
            return False
        at = getattr(state, 'at', None)
        return at is None or at[1] >= self.hinge[1] - 1.5

    def actions(self, state: State) -> list[tuple[str, tuple[str, ...]]]:
        if state.ball not in ('Stone', 'Wood'):
            return []
        if self.paddle is not None:
            return self._turn_arm(state)
        x, y, z = self.hinge
        dx, dz = self.towards
        if math.dist(state.at, (x, y + BALL_UP, z)) > 14.0:
            return []
        stage = 5.5 if self.back is None else self.back
        sx, sz = x - stage * dx, z - stage * dz
        ex, ez = x + 1.2 * dx, z + 1.2 * dz
        bx, bz = x - min(4.5, stage) * dx, z - min(4.5, stage) * dz
        if self.retreat is not None:
            rx, rz = self.retreat
            return [
                ('drop bridge', (
                    f'steer 160 0 {sx - across * dz:g},{sz + across * dx:g}',
                    f'steer 80 0 {ex - across * dz:g},{ez + across * dx:g},,rush',
                    f'steer 120 0 {bx:g},{bz:g}',
                    f'steer 160 0 {rx:g},{rz:g}',
                    'step 55 0',
                ))
                for across in (0.0, -1.2, 1.2)
            ]
        return [
            ('drop bridge', (
                f'steer 160 0 {sx - across * dz:g},{sz + across * dx:g}',
                f'steer 90 0 {ex - across * dz:g},{ez + across * dx:g},,rush',
                f'steer 100 0 {bx - across * dz:g},{bz + across * dx:g}',
                'step 55 0',
            ))
            for across in (0.0, -1.2, 1.2)
        ]

    def _turn_arm(self, state: State) -> list[tuple[str, tuple[str, ...]]]:
        """Run along the arm's road from behind its paddle and through it."""
        ax, ay, az = self.approach
        if math.dist(state.at, (ax, ay + BALL_UP, az)) > 14.0:
            return []
        px, _, pz = self.paddle
        dx, dz = self.towards
        ex, ez = px - 4.0 * dx, pz - 4.0 * dz
        return [
            ('turn arm', (
                f'steer 160 0 {ax - across * dz:g},{az + across * dx:g}',
                f'steer 120 0 {ex - across * dz:g},{ez + across * dx:g},,rush',
                'step 40 0',
            ))
            for across in (0.0, -1.2, 1.2)
        ]


@dataclass(frozen=True, slots=True)
class RaiseLift:
    """P_Modul_03, the lift: its floor and walls are too heavy for its spring
    until the ball pushes the walls off, rolling out toward each and back;
    then it rides the floor up.  Wood rides straight up; Stone sinks the
    loaded spring equilibrium, so pressing against the higher exit lip lets
    the exit road share its weight while the spring lifts it over."""
    part: str
    floor: int
    centre: Point3  # the floor where it began
    walls: tuple[tuple[float, float], ...]  # rolled out to, one for each wall
    gate: Point3  # the road before the gate, where the ball comes in
    material: str = 'Wood'
    wall_radius: float | None = None  # optional safe push radius around centre
    push_frames: int = 90
    exit_to: tuple[float, float] | None = None  # optional upper exit road target

    @property
    def approach(self) -> Point3:
        return self.gate

    def reached(self, state: State) -> bool:
        floor = (state.bodies or {}).get(self.floor)
        if floor is None or floor[1][1] <= self.centre[1] + LIFT_RISEN:
            return False
        at = getattr(state, 'at', None)
        if at is None:
            return True
        if self.material == 'Stone' and self.exit_to is not None:
            return at[1] > self.centre[1] + 3.0
        return at[1] > self.centre[1] + LIFT_RISEN - 1.0

    def actions(self, state: State) -> list[tuple[str, tuple[str, ...]]]:
        x, y, z = self.gate
        if state.ball != self.material or math.dist(state.at, (x, y + BALL_UP, z)) > 10.0:
            return []
        cx, _, cz = self.centre
        into = f'steer 120 0 {cx:g},{cz:g}'

        def seq(
            radius: float | None,
            frames: int,
            *,
            push: bool = False,
            finish: str = 'step 300 0',
        ) -> tuple[str, ...]:
            pushes: list[str] = []
            for wx, wz in self.walls:
                if radius is not None:
                    dx, dz = wx - cx, wz - cz
                    length = math.hypot(dx, dz) or 1.0
                    tx, tz = cx + radius * dx / length, cz + radius * dz / length
                else:
                    tx, tz = wx, wz
                suffix = f',,push:{frames}' if push else ''
                pushes.extend((f'steer {frames} 0 {tx:g},{tz:g}{suffix}', into))
            return (into, *pushes, finish)

        if self.material == 'Stone':
            radius = 7.4 if self.wall_radius is None else self.wall_radius
            out: list[tuple[str, tuple[str, ...]]] = []
            if self.exit_to is not None:
                ex, ez = self.exit_to
                out.append((
                    'raise lift',
                    seq(radius, self.push_frames, finish=f'steer 500 0 {ex:g},{ez:g},,push:500'),
                ))
            out.append(('raise lift', seq(radius, self.push_frames)))
            return out

        if self.wall_radius is None:
            return [('raise lift', seq(None, self.push_frames))]
        return [
            ('raise lift', seq(self.wall_radius, self.push_frames)),
            ('raise lift', seq(None, 50, push=True)),
            ('raise lift', seq(None, 90)),
        ]


@dataclass(frozen=True, slots=True)
class ClearFan:
    """A heavy loose crate or stone sitting on a fan (P_Modul_18), blocking Paper lift."""

    part: str
    body: int
    fan_at: Point3  # fan base centre (x, low_y, z)
    approach: Point3
    towards: tuple[float, float]
    material: str = 'Wood'

    def reached(self, state: State) -> bool:
        seen = (state.bodies or {}).get(self.body)
        if seen is None:
            return True
        bx, by, bz = seen[1]
        fx, fy, fz = self.fan_at
        return math.hypot(bx - fx, bz - fz) >= 4.2 or by < fy - 2.5

    def actions(self, state: State) -> list[tuple[str, tuple[str, ...]]]:
        if state.ball not in ('Stone', 'Wood'):
            return []
        fx, fy, fz = self.fan_at
        if math.dist(state.at, (fx, fy + BALL_UP, fz)) > 16.0:
            return []
        ax, _, az = self.approach
        dx, dz = self.towards
        ex, ez = fx + 4.5 * dx, fz + 4.5 * dz
        return [
            ('clear fan blocker', (
                f'steer 160 0 {ax - across * dz:g},{az + across * dx:g}',
                f'steer 120 0 {ex - across * dz:g},{ez + across * dx:g},,rush',
                f'steer 120 0 {ax:g},{az:g}',
                'step 45 0',
            ))
            for across in (0.0, -1.2, 1.2)
        ]


@dataclass(frozen=True, slots=True)
class FlipFlaps:
    """P_Modul_19 two-way stopper flaps: push the upright flap over onto its gap lip."""

    part: str
    body: int
    flap_at: Point3  # base centre of the upright flap along the road gap
    towards: tuple[float, float]  # unit direction perpendicular to axle that tips the flap flat
    initial_axes: tuple[float, ...]  # initial 3x3 rotation matrix (9 floats)
    material: str = 'Stone'
    through: bool = False

    @property
    def approach(self) -> Point3:
        x, y, z = self.flap_at
        dx, dz = self.towards
        return x - 7.5 * dx, y, z - 7.5 * dz

    def reached(self, state: State) -> bool:
        cur = (state.turns or {}).get(self.body)
        if cur is None or len(cur) < 9 or len(self.initial_axes) < 9:
            return False
        # SO(3) trace(R_cur^T R_init) = 1 + 2 cos(theta); <= 2.0 means rotated >= 60 deg.
        trace = sum(a * b for a, b in zip(cur[:9], self.initial_axes[:9]))
        if trace > 2.0:
            return False
        if self.through:
            dx, dz = self.towards
            rx = state.at[0] - self.flap_at[0]
            rz = state.at[2] - self.flap_at[2]
            along = rx * dx + rz * dz
            across = -rx * dz + rz * dx
            return (
                along >= 5.5
                and abs(across) <= 3.5
                and abs(state.at[1] - (self.flap_at[1] + BALL_UP)) < 3.5
            )
        return True

    def actions(self, state: State) -> list[tuple[str, tuple[str, ...]]]:
        if state.ball not in ('Stone', 'Wood'):
            return []
        x, y, z = self.flap_at
        if math.dist(state.at, (x, y + BALL_UP, z)) > 16.0:
            return []
        dx, dz = self.towards
        sx, sz = x - 7.5 * dx, z - 7.5 * dz
        ex, ez = x + 8.5 * dx, z + 8.5 * dz
        bx, bz = x - 5.5 * dx, z - 5.5 * dz
        out: list[tuple[str, tuple[str, ...]]] = []
        for across in (0.0, -1.2, 1.2):
            ox, oz = -across * dz, across * dx
            out.append(('flip flaps through', (
                f'steer 160 0 {sx + ox:g},{sz + oz:g}',
                f'steer 140 0 {ex + ox:g},{ez + oz:g},,rush',
                f'steer 100 0 {ex + ox:g},{ez + oz:g}',
                'step 20 0',
            )))
            if not self.through:
                out.append(('flip flaps back', (
                    f'steer 160 0 {sx + ox:g},{sz + oz:g}',
                    f'steer 110 0 {x + 2.5 * dx + ox:g},{z + 2.5 * dz + oz:g},,rush',
                    f'steer 120 0 {bx + ox:g},{bz + oz:g}',
                    'step 40 0',
                )))
        return out


@dataclass(frozen=True, slots=True)
class TipSeesaw:
    """P_Modul_30 free-hinge seesaw: roll from low end to high end to latch the high end down."""

    part: str
    body: int
    low_at: Point3
    high_at: Point3
    towards: tuple[float, float]  # unit horizontal direction low_at -> high_at
    local_axis: tuple[float, float, float]  # initial low->high unit vector in body-local coords
    material: str = 'Wood'
    through: bool = False

    @property
    def approach(self) -> Point3:
        x, y, z = self.low_at
        dx, dz = self.towards
        return x - 3.5 * dx, y, z - 3.5 * dz

    def reached(self, state: State) -> bool:
        cur = (state.turns or {}).get(self.body)
        if cur is None or len(cur) < 9:
            return False
        lx, ly, lz = self.local_axis
        if (lx * cur[1] + ly * cur[4] + lz * cur[7]) > -0.10:
            return False
        if self.through:
            dx, dz = self.towards
            past = (state.at[0] - self.high_at[0]) * dx + (state.at[2] - self.high_at[2]) * dz
            return past >= 0.0
        return True

    def actions(self, state: State) -> list[tuple[str, tuple[str, ...]]]:
        if state.ball not in ('Wood', 'Stone'):
            return []
        lx, ly, lz = self.low_at
        if math.dist(state.at, (lx, ly + BALL_UP, lz)) > 16.0:
            return []
        hx, _, hz = self.high_at
        dx, dz = self.towards
        sx, sz = lx - 3.0 * dx, lz - 3.0 * dz
        tx, tz = hx - 1.5 * dx, hz - 1.5 * dz
        ex, ez = hx + 4.5 * dx, hz + 4.5 * dz
        bx, bz = lx - 4.0 * dx, lz - 4.0 * dz
        out: list[tuple[str, tuple[str, ...]]] = []
        for across in (0.0, -1.5, 1.5):
            ox, oz = -across * dz, across * dx
            out.append(('tip seesaw through', (
                f'steer 150 0 {sx + ox:g},{sz + oz:g}',
                f'steer 160 0 {tx + ox:g},{tz + oz:g}',
                'step 45 0',
                f'steer 140 0 {ex + ox:g},{ez + oz:g}',
                'step 45 0',
            )))
            if not self.through:
                out.append(('tip seesaw back', (
                    f'steer 150 0 {sx + ox:g},{sz + oz:g}',
                    f'steer 160 0 {tx + ox:g},{tz + oz:g}',
                    'step 45 0',
                    f'steer 150 0 {bx + ox:g},{bz + oz:g}',
                    'step 45 0',
                )))
        return out


@dataclass(frozen=True, slots=True)
class SurfBall:
    """Double-deck twin rail crossed by riding a loose Paper ball launched from a fan."""

    part: str
    body: int
    fan_at: Point3
    pb_start: Point3
    axis: tuple[float, float]
    drop_s: float
    land_at: Point3
    material: str = 'Paper'

    @property
    def approach(self) -> Point3:
        return self.fan_at

    def reached(self, state: State) -> bool:
        if state.ball != self.material:
            return False
        dx, dz = self.axis
        along = (state.at[0] - self.pb_start[0]) * dx + (state.at[2] - self.pb_start[2]) * dz
        return along >= self.drop_s + 6.0 and state.at[1] >= self.land_at[1] - 1.5

    def actions(self, state: State) -> list[tuple[str, tuple[str, ...]]]:
        del state
        return []


@dataclass(frozen=True, slots=True)
class ClimbHelix:
    """Vertical multi-turn spiral rail tower climbed by steady tangential-outward steering."""

    part: str
    center: tuple[float, float]
    radius: float
    pitch: float
    winding: float  # +1.0 CCW, -1.0 CW in atan2(z - cz, x - cx)
    entry_at: Point3
    ring_at: tuple[float, float]
    exit_y: float
    exit_path: tuple[tuple[float, float], ...]
    material: str = 'Wood'

    @property
    def approach(self) -> Point3:
        return self.entry_at

    def reached(self, state: State) -> bool:
        if state.finished:
            return True
        cx, cz = self.center
        gx, gz = self.exit_path[-1]
        return (
            self.exit_y - 4.0 <= state.at[1] <= self.exit_y + 18.0
            and math.hypot(state.at[0] - cx, state.at[2] - cz) >= self.radius + 8.0
            and math.hypot(state.at[0] - gx, state.at[2] - gz) <= 32.0
        )

    def actions(self, state: State) -> list[tuple[str, tuple[str, ...]]]:
        del state
        return []


@dataclass(frozen=True, slots=True)
class RideRaft:
    """Parallel twin-rail loose-ball convoy(s) crossed by riding the 4-ball saddle."""

    part: str
    axis: tuple[float, float]
    entry_at: Point3
    # Each convoy is (rear_a, rear_b, front_a, front_b) body IDs.
    rafts: tuple[tuple[int, int, int, int], ...]
    exit_lon: float
    dock_at: Point3
    # Adjacent lift fans before overhead hurdles on the final convoy: ((fx, fy, fz), hurdle_end_lon).
    hurdle_fans: tuple[tuple[Point3, float], ...] = ()
    material: str | None = None

    @property
    def approach(self) -> Point3:
        return self.entry_at

    def reached(self, state: State) -> bool:
        dx, dz = self.axis
        px, pz = -dz, dx
        along = (state.at[0] - self.dock_at[0]) * dx + (state.at[2] - self.dock_at[2]) * dz
        across = abs((state.at[0] - self.dock_at[0]) * px + (state.at[2] - self.dock_at[2]) * pz)
        return along >= -8.0 and across <= 4.0 and state.at[1] >= self.dock_at[1] - 3.5

    def actions(self, state: State) -> list[tuple[str, tuple[str, ...]]]:
        del state
        return []


@dataclass(frozen=True, slots=True)
class EscortChute:
    """Enclosed downward fan chute(s) where a loose Stone ball pushes Paper downhill,
    with optional 1-sided rail cutouts to brace and a Newton's-cradle relay Stone."""

    part: str
    entry_at: Point3
    piston: int
    axis: tuple[float, float]
    trafo_at: Point3
    # Primary corridor downward fan chutes: (fx, low_y, fz) ordered downhill along axis.
    chutes: tuple[Point3, ...]
    # 1-sided rail cutouts along the corridor: (lon, lat_rail, side) with side in (-1, +1) along perp.
    cutouts: tuple[tuple[float, float, int], ...]
    # Optional relay: (cradle_fan, relay_body, corner_fan, relay_axis, relay_chute, exit_fan).
    relay: tuple[Point3, int, Point3, tuple[float, float], Point3, Point3 | None] | None
    exit_at: Point3
    material: str | None = 'Stone'

    @property
    def approach(self) -> Point3:
        return self.entry_at

    def reached(self, state: State) -> bool:
        if state.finished:
            return True
        ex, ey, ez = self.exit_at
        return (
            state.ball == 'Paper'
            and math.hypot(state.at[0] - ex, state.at[2] - ez) <= 18.0
            and state.at[1] >= ey - 8.0
        )

    def actions(self, state: State) -> list[tuple[str, tuple[str, ...]]]:
        del state
        return []


@dataclass(frozen=True, slots=True)
class EscortConvoy:
    """Single-lane downhill loose-Stone convoy escorted past obstacle bays and deflected into a trough."""

    part: str
    entry_at: Point3
    axis: tuple[float, float]
    track_lat: float
    stones: tuple[int, ...]
    # Optional stack bay: (stone_trafo, paper_trafo, return_fan, outer_lat, beam_y,
    #                      ((kiste_lon, kiste_id, stone_id), ...)).
    stack_bay: tuple[
        Point3, Point3, Point3, float, float, tuple[tuple[float, int, int], ...],
    ] | None
    # Optional pendulum sack bay: (stone_trafo, paper_trafo, deck_sgn, deck_lane,
    #                              ((sack_lon, sack_id), ...)).
    sack_bay: tuple[
        Point3, Point3, int, float, tuple[tuple[float, int], ...],
    ] | None
    # Terminal deflection deck and lift-fan glide over the packed stone trough.
    term_stone: Point3
    term_paper: Point3
    rail_sgn: int
    defl_lon: float
    exit_fan: Point3
    exit_at: Point3
    material: str | None = 'Paper'

    @property
    def approach(self) -> Point3:
        return self.entry_at

    def reached(self, state: State) -> bool:
        if state.finished:
            return True
        ex, ey, ez = self.exit_at
        return (
            state.ball == 'Paper'
            and math.hypot(state.at[0] - ex, state.at[2] - ez) <= 18.0
            and state.at[1] >= ey - 8.0
        )

    def actions(self, state: State) -> list[tuple[str, tuple[str, ...]]]:
        del state
        return []


Objective = (
    PressSwitch | SlidePusher | DropBridge | FlipFlaps | TipSeesaw | RaiseLift | ClearFan
    | SurfBall | ClimbHelix | RideRaft | EscortChute | EscortConvoy | ReachFloor | LowerStack
)


@dataclass(slots=True)
class _ParentSlot:
    """One parent currently expanded inside the deterministic sliding pipeline."""

    node: Node
    pending_count: int
    finished: list[Try]
    restless: frozenset[int]


def _lost_try(err: BaseException) -> bool:
    """A pool job whose command the game failed: a try lost, as a game ended
    under the fork backend is, not a broken pool."""
    return isinstance(err, JobFailed) and err.error == 'command_failed'


def _parallel_pool(sim: Sim | None):
    if isinstance(sim, PoolSim) and sim.pool.workers > 1:
        return sim.pool
    return None


def _close_sims(sims: list[Sim], *, defer: bool = False) -> None:
    if not sims:
        return
    grouped: dict[int, tuple[object, list[PoolSim]]] = {}
    plain: list[Sim] = []
    for sim in sims:
        if isinstance(sim, PoolSim):
            entry = grouped.get(id(sim.pool))
            if entry is None:
                grouped[id(sim.pool)] = (sim.pool, [sim])
            else:
                entry[1].append(sim)
        else:
            plain.append(sim)
    first_error = None
    for pool, group in grouped.values():
        try:
            pool.close_many(group, defer=defer)
        except Exception as exc:
            if first_error is None:
                first_error = exc
    for sim in plain:
        try:
            sim.close()
        except Exception as exc:
            if first_error is None:
                first_error = exc
    if first_error is not None:
        raise first_error


def _flush_pool_releases(sim: Sim) -> None:
    ppool = _parallel_pool(sim)
    if ppool is not None and getattr(ppool, '_pending_releases', None):
        try:
            ppool._flush_releases()
        except Exception:
            pass


@dataclass
class Seeker:
    guide: Guide
    root_sim: Sim
    log: Callable[[str], None] = print
    seed: int = 1
    bodies: dict | None = None  # the sector's bodies where they begin, if the root has not all yet
    greed: float = GREED  # how much what is left counts beside the frames so far
    turns: dict | None = None  # those bodies' axes there
    parts: dict | None = None  # the level's parts those bodies are, by body
    switches: dict[int, BridgeSwitch] | None = None  # support after the bridge is down
    pushers: dict[int, Pusher] | None = None
    objective: Objective | None = None
    restless: set[int] | None = None  # optional cached idle-moving bodies
    oscillators: dict[int, tuple[Point3, Point3, float]] | None = None
    turn: int = TURN  # states expanded per search round
    at_once: int = AT_ONCE  # parallel batch size during shorten()
    pipeline: bool = False  # deterministic head-of-line sliding-window pool dispatch
    goal_pool: int = 1  # Pareto-diverse checkpoint arrivals retained during race()
    ways_cache: dict[tuple[int, frozenset], object] | None = None
    early_stop: bool = False  # emit opt-in miny=/stall= steer modifiers when supported by nmo
    plateau_tries: int = 0  # optional early abort when best goal distance stalls (0: off)
    tries: int = 0
    frames: int = 0
    nodes: dict[tuple, Node] = field(default_factory=dict)

    def __post_init__(self) -> None:
        self.random = random.Random(self.seed)
        first = self.root_sim.state
        self.guide.start_from(first.at, first.ball)
        self.began = dict(self.bodies or first.bodies or {})
        self.began_turns = dict(self.turns or first.turns or {})
        # the guide is for the world as the sector begins; where the ball has left a part
        # lying elsewhere (a plank pushed over a gap, a box in a pit), another is worked out
        self.base, self.guide.lies = self.guide, frozenset()
        self.guides: dict[frozenset, Guide] = {frozenset(): self.guide}
        self.parts = {
            body: part for body, part in (self.parts or {}).items()
            if 'P_Ball_' not in part.name
        }
        self.switches = self.switches or {}
        self.pushers = self.pushers or {}
        self.late = set(self.began) - set(first.bodies or {})  # not there yet at the root
        self.racing, self.best, self.seeded = False, None, []
        self.arrivals: list[Node] = []
        self.spots: dict[tuple, int] = {}  # turns had by the states of each spot
        self.trafos = [
            (name.split('_')[2], at) for name, at in self.guide.ground.marks.items()
            if name.startswith('P_Trafo_')
        ]
        self.corners: dict[int, np.ndarray | None] = {}
        self._box_params: dict[int, tuple[float, float, float, float, float, float] | None] = {}
        self._began_boxes: dict[int, tuple] = {}
        self._part_tris: dict[int, np.ndarray] = {}
        self._moved_watch_ver: int = -1
        self._moved_watch: list[tuple] = []
        self.built = 0  # guides worked out for other arrangements
        self.wandered: dict[int, set] = {}  # where bodies were found having moved by themselves
        if self.restless is None or self.oscillators is None:
            self.restless = self._restless()
        else:
            self.restless = set(self.restless)
            self.oscillators = dict(self.oscillators)
        self.root = self._node(None, 'start', (), first, self.root_sim)
        self.nodes[self.root.key] = self.root
        self.queue: list[tuple[float, int, Node]] = []
        self.pushed = 0
        self._drove_first = False
        self._drive_best_left = self.root.left
        self._drive_triggers = 0
        self._stagnant = False
        self._stag_tries = 0
        self._stag_nodes = 1
        self._stag_best_left = self.root.left
        self._stag_best_dist = math.dist(first.at, self.base.goal)
        self._stag_dist_tries = 0
        self._stag_prev_nodes = 1
        self._stag_flat_ticks = 0
        self._push(self.root)

    # what a state is

    def _restless(self) -> set[int]:
        """The bodies that move with the ball left alone, and periodic ones' bounds."""
        initial = self.began | (self.root_sim.state.bodies or {})
        initial_turns = dict(getattr(self, 'began_turns', None) or {})
        initial_turns.update(getattr(self.root_sim.state, 'turns', None) or {})
        sim, moving = self.root_sim.fork(), set()
        samples: dict[int, list[Point3]] = {body: [at] for body, (_, at) in initial.items()}
        prev_pos: dict[int, Point3] = {body: at for body, (_, at) in initial.items()}
        prev_turns: dict[int, tuple] = dict(initial_turns)
        steps = IDLE_FRAMES // IDLE_STEP
        half_steps = steps // 2
        turn_idle = TURNED * 0.5
        for step_idx in range(steps):
            state = sim.step(IDLE_STEP, 0)
            turns = getattr(state, 'turns', None) or {}
            for body, (_, at) in (state.bodies or {}).items():
                if body not in initial:
                    continue
                samples.setdefault(body, []).append(at)
                if math.dist(at, initial[body][1]) > RESTLESS:
                    moving.add(body)
                t_now = turns.get(body)
                t0 = initial_turns.get(body)
                if t_now and t0 and max(abs(a - b) for a, b in zip(t_now, t0)) > turn_idle:
                    moving.add(body)
                if step_idx >= half_steps and body not in moving:
                    p_old = prev_pos.get(body)
                    if p_old is not None and math.dist(at, p_old) > STIR[0]:
                        moving.add(body)
                    else:
                        t_old = prev_turns.get(body)
                        if t_now and t_old and max(abs(a - b) for a, b in zip(t_now, t_old)) > STIR[1]:
                            moving.add(body)
                prev_pos[body] = at
                if t_now:
                    prev_turns[body] = t_now
        sim.close()
        oscillators: dict[int, tuple[Point3, Point3, float]] = {}
        for body in moving:
            pts = samples.get(body, ())
            if len(pts) < 3:
                continue
            arr = np.array(pts, dtype=np.float64)
            extents = arr.max(axis=0) - arr.min(axis=0)
            if float(extents.max()) < OSC_SPAN:
                continue
            axis_idx = int(extents.argmax())
            p0 = arr[int(arr[:, axis_idx].argmin())]
            p1 = arr[int(arr[:, axis_idx].argmax())]
            delta = p1 - p0
            norm = float(np.linalg.norm(delta))
            if norm >= OSC_SPAN:
                u = delta / norm
                proj = (arr - p0) @ u
                span = float(proj.max() - proj.min())
                travel = float(np.abs(np.diff(proj)).sum())
                if span >= OSC_SPAN and travel >= OSC_TRAVEL * span:
                    center = tuple(float(v) for v in (p0 + p1) * 0.5)
                    axis = tuple(float(v) for v in u)
                    oscillators[body] = (center, axis, span * 0.5)
        self.oscillators = oscillators
        return moving

    def _watch_list(self) -> list[tuple]:
        """Pre-classified watch entries for Seeker.moved(), rebuilt only when restless grows."""
        restless = self.restless
        ver = len(restless)
        cached_ver = getattr(self, '_moved_watch_ver', -1)
        if cached_ver == ver and hasattr(self, '_moved_watch'):
            return self._moved_watch
        parts = getattr(self, 'parts', None) or {}
        late = getattr(self, 'late', ())
        switches = getattr(self, 'switches', None) or {}
        pushers = getattr(self, 'pushers', None) or {}
        began_turns = getattr(self, 'began_turns', None) or {}
        watch: list[tuple] = []
        for body, (name, at) in self.began.items():
            if name.startswith('Ball_'):
                continue
            in_parts = body in parts
            is_restless = body in restless
            if is_restless and not in_parts:
                continue
            part = parts.get(body)
            is_rope = part is not None and part_kind(part.name) == 'P_Modul_29_Platte'
            watch.append((
                body, at[0], at[1], at[2], at,
                in_parts, is_restless, body in late, is_rope,
                switches.get(body), pushers.get(body), began_turns.get(body),
            ))
        self._moved_watch = watch
        self._moved_watch_ver = ver
        return watch

    def moved(self, state: State) -> frozenset:
        """What the ball has moved: the bodies off where they began."""
        raw_key = non_ball_bodies_key(state)
        if raw_key is not None:
            ver = len(self.restless)
            mcache = getattr(self, '_moved_by_raw', None)
            if mcache is None or getattr(self, '_moved_raw_ver', -1) != ver:
                mcache = {}
                self._moved_by_raw = mcache
                self._moved_raw_ver = ver
            else:
                cached = mcache.get(raw_key)
                if cached is not None:
                    return cached
        found = []
        bodies = state.bodies or {}
        bodies_get = bodies.get
        turns = None
        turns_loaded = False
        gone_th = GONE
        moved_sq = MOVED * MOVED
        turned_th = TURNED
        for (
            body, ax, ay, az, at, in_parts, is_restless, is_late, is_rope,
            switch, pusher, was,
        ) in self._watch_list():
            now = bodies_get(body)
            if now is None:
                if is_late:
                    continue  # not put there yet
                found.append((body, None))
                continue
            nx, ny, nz = now[1]
            if ny < ay - gone_th:
                found.append((body, None))
                continue
            if is_restless:
                continue
            if is_rope:
                # Hanging rope-bridge slats flex 1-2 units under normal traversal;
                # only record a slat when the bridge splits and it drops away.
                if ny < ay - 4.5:
                    found.append((body, None))
                continue
            if switch is not None:
                if not turns_loaded:
                    turns = state.turns or {}
                    turns_loaded = True
                if switch.opened(turns.get(body)):
                    found.append((body, 'open'))
                continue
            if pusher is not None and pusher.cleared(at, now[1]):
                found.append((body, 'clear'))
                continue
            dx = nx - ax
            dy = ny - ay
            dz = nz - az
            if dx * dx + dy * dy + dz * dz > moved_sq:
                found.append((body, (round(nx * 0.5), round(ny * 0.5), round(nz * 0.5))))
            elif was:
                if not turns_loaded:
                    turns = state.turns or {}
                    turns_loaded = True
                axes = turns.get(body)
                if axes and (
                    abs(was[0] - axes[0]) > turned_th
                    or abs(was[1] - axes[1]) > turned_th
                    or abs(was[2] - axes[2]) > turned_th
                    or abs(was[3] - axes[3]) > turned_th
                    or abs(was[4] - axes[4]) > turned_th
                    or abs(was[5] - axes[5]) > turned_th
                    or abs(was[6] - axes[6]) > turned_th
                    or abs(was[7] - axes[7]) > turned_th
                    or abs(was[8] - axes[8]) > turned_th
                ):
                    box_p = self._box_extents(body)
                    if box_p is None:
                        found.append((body, tuple(round(v * 2.0) for v in axes)))
                        continue
                    cx, cy, cz, hx, hy, hz = box_p
                    r00, r01, r02, r10, r11, r12, r20, r21, r22 = axes
                    wx = cx * r00 + cy * r10 + cz * r20 + nx
                    wy = cx * r01 + cy * r11 + cz * r21 + ny
                    wz = cx * r02 + cy * r12 + cz * r22 + nz
                    ex = abs(r00) * hx + abs(r10) * hy + abs(r20) * hz
                    ey = abs(r01) * hx + abs(r11) * hy + abs(r21) * hz
                    ez = abs(r02) * hx + abs(r12) * hy + abs(r22) * hz
                    box = (
                        round((wx - ex) * 0.5),
                        round((wy - ey) * 0.5),
                        round((wz - ez) * 0.5),
                        round((wx + ex) * 0.5),
                        round((wy + ey) * 0.5),
                        round((wz + ez) * 0.5),
                    )
                    if box != self._began_box(body):
                        found.append((body, box))
        result = frozenset(found)
        if raw_key is not None:
            if len(mcache) >= 512:
                mcache.clear()
            mcache[raw_key] = result
        return result

    def _box_extents(self, body: int) -> tuple[float, float, float, float, float, float] | None:
        """Center and half-extents of a part's local bounding box, in its own axes."""
        cache = getattr(self, '_box_params', None)
        if cache is None:
            cache = {}
            self._box_params = cache
        if body not in cache:
            corners = self._corners(body)
            if corners is None:
                cache[body] = None
            else:
                low, high = corners[0], corners[-1]
                cache[body] = (
                    float((low[0] + high[0]) * 0.5),
                    float((low[1] + high[1]) * 0.5),
                    float((low[2] + high[2]) * 0.5),
                    float((high[0] - low[0]) * 0.5),
                    float((high[1] - low[1]) * 0.5),
                    float((high[2] - low[2]) * 0.5),
                )
        return cache[body]

    def _corners(self, body: int) -> np.ndarray | None:
        """The corners of the box a part fills, in the part's own axes."""
        if body not in self.corners:
            part, was = self.parts.get(body), self.began_turns.get(body)
            if part is None or not was:
                self.corners[body] = None
            else:
                packed = getattr(part, 'packed', None)
                if packed is not None and packed.triangle_count > 0:
                    points = np.asarray(packed.positions, dtype=np.float64).reshape(-1, 3)
                else:
                    points = np.array([p for t in part.triangles for p in t.points], dtype=np.float64)
                own = (points - np.array(self.began[body][1])) @ np.linalg.inv(
                    np.array(was).reshape(3, 3)
                )
                low, high = own.min(axis=0), own.max(axis=0)
                self.corners[body] = np.array(
                    [[x, y, z] for x in (low[0], high[0]) for y in (low[1], high[1])
                     for z in (low[2], high[2])]
                )
        return self.corners[body]

    def _began_box(self, body: int) -> tuple:
        cache = getattr(self, '_began_boxes', None)
        if cache is not None and body in cache:
            return cache[body]
        there = self._corners(body) @ np.array(self.began_turns[body]).reshape(3, 3) + np.array(
            self.began[body][1]
        )
        box = tuple(round(float(v) / 2.0) for v in (*there.min(axis=0), *there.max(axis=0)))
        if cache is not None:
            cache[body] = box
        return box

    def lies(self, moved: frozenset) -> frozenset:
        """Of what has been moved, the parts of the level: what a guide is for."""
        return frozenset(
            (body, pose) for body, pose in moved
            if body in self.parts
            and (pose is None or body not in self.restless)
            and self.parts[body].name not in self.base.ways.omitted
        )

    def _lying(self, body: int, state: State) -> np.ndarray:
        """A part's triangles where its body is now."""
        tris_cache = getattr(self, '_part_tris', None)
        if tris_cache is None:
            tris_cache = {}
            self._part_tris = tris_cache
        points = tris_cache.get(body)
        if points is None:
            part = self.parts[body]
            packed = getattr(part, 'packed', None)
            if packed is not None and packed.triangle_count > 0:
                points = np.asarray(packed.positions, dtype=np.float64)
            else:
                points = np.array([t.points for t in part.triangles], dtype=np.float64)
            tris_cache[body] = points
        at, now = np.array(self.began[body][1]), np.array(state.bodies[body][1])
        was, axes = self.began_turns.get(body), (state.turns or {}).get(body)
        if not was or not axes:
            return points + (now - at)
        turn = np.linalg.inv(np.array(was).reshape(3, 3)) @ np.array(axes).reshape(3, 3)
        return (points - at) @ turn + now

    def live_guide(self) -> Guide:
        """Fit and return the guide reflecting body poses at the root state."""
        self._fit(self.root)
        return self.root.guide

    def _fit(self, node: Node) -> bool:
        """Gives a state the guide for the world as it is there, worked out if
        none is kept for it; says whether it has another now."""
        lies = self.lies(node.key[4])
        if lies == node.guide.lies:
            return False
        guide = self.guides.pop(lies, None)
        if guide is None:
            if len(self.guides) > GUIDES:
                # the one used longest ago goes (the world as the sector begins stays)
                old = next(k for k in self.guides if k)
                del self.guides[old]
            wcache = self.ways_cache
            wkey = (id(self.base.ways), lies) if wcache is not None else None
            ways = wcache.get(wkey) if wcache is not None else None
            if ways is None:
                come = [
                    (self.parts[body].name, self._lying(body, node.state))
                    for body, pose in lies if pose not in (None, 'clear')
                    and body in (node.state.bodies or {})
                ]
                ways = self.base.ways.with_parts(
                    {self.parts[body].name for body, _ in lies}, come,
                    cleared={self.parts[body].name for body, pose in lies if pose == 'clear'},
                )
                if wcache is not None and wkey is not None:
                    if len(wcache) >= 256:
                        del wcache[next(iter(wcache))]
                    wcache[wkey] = ways
            guide = Guide(
                ways, self.base.goal, book=self.base.book, flight_doubt=self.base.flight_doubt,
                goal_ball=self.base.goal_ball, goal_balls=self.base.goal_balls,
            )
            guide.places, guide.lies, guide.tries = self.base.places, lies, self.tries
            guide.start_from(self.root.state.at, self.root.state.ball)
            self.built += 1
        self.guides[lies] = guide  # the last used, last
        node.guide, node.version = guide, -1
        return True

    def _cell(self, state: State) -> tuple:
        return (
            math.floor(state.at[0] / CELL[0]),
            math.floor(state.at[1] / CELL[1]),
            math.floor(state.at[2] / CELL[0]),
            state.ball,
            self.moved(state),
        )

    def _spot(self, state: State) -> tuple:
        """The place a state is at, more widely than its cell."""
        return (
            math.floor(state.at[0] / SPOT[0]), math.floor(state.at[1] / SPOT[1]),
            math.floor(state.at[2] / SPOT[0]), state.ball, self.moved(state),
        )

    def _phase(self, state: State) -> tuple:
        """Coarse spatial phase of the nearest oscillating restless bodies."""
        oscillators = getattr(self, 'oscillators', None)
        if not oscillators or not state.bodies:
            return ()
        near = []
        for body, (center, axis, half) in oscillators.items():
            seen = state.bodies.get(body)
            if seen is None:
                continue
            dist = math.dist(state.at, center)
            if dist >= PHASE_NEAR:
                continue
            at = seen[1]
            disp = sum((at[k] - center[k]) * axis[k] for k in range(3))
            edge = 0.35 * half
            bucket = -1 if disp < -edge else (1 if disp > edge else 0)
            near.append((dist, body, bucket))
        if not near:
            return ()
        near.sort()
        return tuple(sorted((body, bucket) for _, body, bucket in near[:PHASE_BODIES]))

    def _aligned_speed(self, state: State, guide: Guide) -> float:
        """Horizontal speed projected onto the guide's way ahead."""
        speed = state.speed
        if speed <= 1e-6 or not state.ball:
            return 0.0
        way = guide.ahead(state.at, self.becoming(state), 12.0)
        if len(way) < 2:
            return speed
        dx, dz = way[-1][0] - state.at[0], way[-1][2] - state.at[2]
        length = math.hypot(dx, dz)
        if length <= 1e-6:
            return speed
        return (state.velocity[0] * dx + state.velocity[2] * dz) / length

    def _dynamic_zone(self, state: State, guide: Guide) -> bool:
        """Whether entry speed/direction matters here (jump, climb, slope, or mechanism)."""
        if state.ball and any(
            guide.ways.kinds[kind][0] != 'roll'
            for _, _, _, kind in guide.steps(state.at, self.becoming(state), DYNAMIC_AHEAD)
        ):
            return True
        return any(
            body not in self.restless and not name.startswith('Ball_')
            and math.dist(at, state.at) < PUSH_NEAR
            for body, (name, at) in (state.bodies or {}).items()
        )

    def _key(
        self, state: State, guide: Guide | None = None, *,
        cell: tuple | None = None, aligned: float | None = None,
    ) -> tuple:
        """A state's archive key: cell, plus speed slot in racing or dynamic zones,
        and coarse phase of nearby oscillating bodies."""
        cell = self._cell(state) if cell is None else cell
        phase = self._phase(state)
        active = guide or self.guide
        if aligned is None:
            aligned = self._aligned_speed(state, active)
        if self.racing:
            band = min(3, int(max(0.0, aligned) / SPEEDS))
            return (*cell, band, phase) if phase else (*cell, band)
        fast = aligned >= FAST_ALIGNED and self._dynamic_zone(state, active)
        if fast:
            return (*cell, 'fast', phase) if phase else (*cell, 'fast')
        return (*cell, 'base', phase) if phase else cell

    def _node(self, parent, label, commands, state: State, sim: Sim) -> Node:
        cell = self._cell(state)
        guide = self.guides.get(self.lies(cell[4])) or (parent.guide if parent else self.base)
        aligned = self._aligned_speed(state, guide)
        key = self._key(state, guide, cell=cell, aligned=aligned)
        depth = (parent.depth + 1) if parent is not None else 0
        node = Node(
            parent, label, tuple(commands), state, key, 0.0, sim, aligned=aligned, depth=depth,
        )
        node.guide = guide
        self._ask(node)
        return node

    def becoming(self, state: State) -> str:
        """The ball a state will go on with: in a trafo of another kind, held
        up there while it is changed, that kind already."""
        for kind, at in self.trafos:
            if (
                kind != state.ball
                and math.hypot(at[0] - state.at[0], at[2] - state.at[2]) < IN_TRAFO[0]
                and IN_TRAFO[1] < state.at[1] - at[1] < IN_TRAFO[2]
            ):
                return kind
        return state.ball

    def _ask(self, node: Node) -> None:
        node.left = node.guide.remaining(node.state.at, self.becoming(node.state))
        node.version = node.guide.version

    def worth(self, node: Node) -> float:
        """Less is better: frames so far, what is left, and the turns it has had."""
        so_far = node.state.frame - self.root.state.frame
        if self.racing:
            return so_far + RACE_PACE * self.greed / GREED * node.left + RACE_AGAIN * node.rounds
        # a state whose tries are lost, all or most, is one the ball is as good as lost in
        lost = node.came.get('lost', 0) + node.came.get('crashed', 0)
        all_ = sum(node.came.values())
        doomed = LOST * lost * lost / all_ if all_ else 0.0
        return so_far + self.greed * FRAMES_A_CELL * node.left + AGAIN * node.rounds + doomed

    def _push(self, node: Node) -> None:
        self.pushed += 1
        heapq.heappush(self.queue, (self.worth(node), self.pushed, node))

    def supported(self, at: Point3, guide: Guide | None = None) -> bool:
        g = guide or self.guide
        layers = g.ground.layers
        dead = g.ways.dead if hasattr(g, 'ways') else ()
        i, j = math.floor(at[0]), math.floor(at[2])
        return any(
            SUPPORT[0] < at[1] - h < SUPPORT[1] and (i + di, j + dj, k) not in dead
            for di in (-1, 0, 1)
            for dj in (-1, 0, 1)
            for k, h in enumerate(layers.get((i + di, j + dj), ()))
        )

    # what to try from a state

    def _early_stop_prefix(
        self, state_y: float, seg: list[Point3], frames: int, points: list[SteerPoint],
    ) -> str:
        """Optional miny=/stall= prefix for guided steer commands to abort dead falls and wall stalls."""
        if not getattr(self, 'early_stop', False):
            return ''
        low_y = state_y
        for p in seg:
            if p[1] < low_y:
                low_y = p[1]
        parts = [f'miny={low_y - EARLY_STOP_DROP:.1f}']
        if frames > EARLY_STOP_STALL + 10 and not any(
            p.y is not None or p.wait is not None or p.push or p.hold > 0 for p in points
        ):
            parts.append(f'stall={EARLY_STOP_STALL}')
        return ' '.join(parts) + ' '

    def guided(
        self, state: State, cells: float, rush: bool = False, aside: float = 0.0,
        stop: bool = False, pace: float = 1.0, careful: bool = False, tight: bool = False,
        lift_clearance: float | None = None,
    ) -> tuple[str, float] | None:
        """The command rolling the ball cells along the guide's way: flat out
        (rush), to a side, to a stop there, at pace times the speeds it is
        steered at, or slowly and held to the line (careful: for an edge, a
        beam, a way through something).  tight allows apex-cutting lines that
        hug an inside edge over supported ground."""
        guide = self.guide
        on = (state.at[0], state.at[1] - BALL_UP, state.at[2])
        flight = None
        if hasattr(guide, '_trace'):
            steps_all, places_all, cum_all, _, step_count = guide._trace(state.at, state.ball, cells + TAIL)
            if not step_count:
                return None
            kinds = guide.ways.kinds
            cond_fn = guide.condition
            lift_idx = -1
            for idx_s in range(step_count):
                kname = kinds[steps_all[idx_s][3]][0]
                if kname == 'lift':
                    lift_idx = idx_s
                    break
            if lift_idx >= 0:
                if cum_all[lift_idx] < cells:
                    condition = cond_fn(steps_all[lift_idx])
                    if isinstance(condition, Lift):
                        way_l = places_all[: lift_idx + 1]
                        landing = places_all[lift_idx + 1]
                        points = simplify([on] + way_l)[1:]
                        clearance = (
                            LIFT_CLEARANCE[0 if careful else 2 if rush else 1]
                            if lift_clearance is None else lift_clearance
                        )
                        height = min(condition.ceiling, condition.height + clearance)
                        points.append(SteerPoint(condition.x, condition.z, height))
                        points.append(SteerPoint(
                            landing[0], landing[2], hold=-1 if rush else 0, precision=careful,
                        ))
                        distance = cum_all[lift_idx + 1]
                        frames = int(distance / SLOWEST) + SPARE + LIFT_WAIT
                        return f'steer {frames} 0 {format_points(points)}', distance
                # Lookahead ends on the approach until an option takes the lift.
                way_steps = lift_idx
            else:
                way_steps = step_count
            if way_steps == 0:
                return None
            cut = min(way_steps, bisect_left(cum_all, cells, 0, way_steps + 1))
            if cut == 0:
                return None
            gone = cum_all[cut]
            air_frames = 0.0
            for idx_s in range(cut):
                if kinds[steps_all[idx_s][3]][0] == 'flight':
                    cond = cond_fn(steps_all[idx_s])
                    if isinstance(cond, Flight):
                        if cond.air_frames > air_frames:
                            air_frames = cond.air_frames
                        if (
                            flight is None
                            and not (careful or rush or aside or stop)
                            and (cond.speed >= EASY or cond.air_frames >= LONG_AIR_FRAMES)
                        ):
                            flight = idx_s + 1, cond
            way = places_all[: way_steps + 1]
            full_len = step_count
        else:
            air_frames = 0.0
            steps = guide.steps(state.at, state.ball, cells + TAIL)
            if not steps:
                return None
            way = [guide.place(steps[0][0])]
            gone, cut = 0.0, 0
            for n, step in enumerate(steps, 1):
                condition = guide.condition(step)
                landing = guide.place(step[1])
                if isinstance(condition, Lift):
                    if gone < cells:
                        points = simplify([on] + way)[1:]
                        clearance = (
                            LIFT_CLEARANCE[0 if careful else 2 if rush else 1]
                            if lift_clearance is None else lift_clearance
                        )
                        height = min(condition.ceiling, condition.height + clearance)
                        points.append(SteerPoint(condition.x, condition.z, height))
                        points.append(SteerPoint(
                            landing[0], landing[2], hold=-1 if rush else 0, precision=careful,
                        ))
                        distance = gone + math.dist(way[-1], landing)
                        frames = int(distance / SLOWEST) + SPARE + LIFT_WAIT
                        return f'steer {frames} 0 {format_points(points)}', distance
                    # Lookahead ends on the approach until an option takes the lift.
                    break
                if gone < cells:
                    if isinstance(condition, Flight):
                        if condition.air_frames > air_frames:
                            air_frames = condition.air_frames
                        if flight is None and (
                            condition.speed >= EASY or condition.air_frames >= LONG_AIR_FRAMES
                        ):
                            flight = n, condition
                    gone += math.dist(way[-1], landing)
                    cut = n
                way.append(landing)
            if cut == 0:
                return None
            full_len = len(steps)
        if careful:
            # Keep the guide's centerline anchor (way[0]) and tight curve tolerance so C's
            # cross-track tracking (i > 0) locks onto narrow rails from the very first segment.
            points = simplify(way[: cut + 1], tolerance=CAREFUL_TOLERANCE)
        elif flight is not None and not (rush or aside or stop):
            n, crossing = flight
            points = self._flight_points(on, way, n, cut, state.velocity, crossing)
        else:
            points = simplify([on] + self.straight(on, way[1 : cut + 1], tight=tight))[1:]
        if aside:
            dx, dz = points[-1].x - state.at[0], points[-1].z - state.at[2]
            length = math.hypot(dx, dz) or 1.0
            for p in points:
                p.x, p.z = p.x - dz / length * aside, p.z + dx / length * aside
        # the road on from there, for it to see: it ends as it comes to these
        ahead = [] if stop else (
            simplify(way[cut:], tolerance=CAREFUL_TOLERANCE)[1:]
            if careful
            else simplify([way[cut]] + self.straight(way[cut], way[cut + 1 :], tight=tight))[1:]
        )
        if len(way) == full_len + 1 and (
            gone < cells or len(way) - 1 == cut or math.dist(way[-1], guide.goal) < 3.0
        ):
            # the way ends at the goal: on to where the goal itself is
            ahead.append(SteerPoint(guide.goal[0], guide.goal[2]))
            if cut == len(way) - 1:
                points, ahead = points + ahead, []
        if rush:
            for p in points + ahead:
                p.hold = -1
        if careful:
            for p in points + ahead:
                p.precision = True
        if len(ahead) > 255:
            ahead = ahead[:255]
        speed = (SLOWEST / 2 if careful else SLOWEST) * min(1.0, pace)
        frames = min(10000, max(int(gone / speed), int(math.ceil(air_frames))) + SPARE)
        points += ahead
        paced = f'pace={pace:g} ' if pace != 1.0 else ''
        guard = self._early_stop_prefix(state.at[1], way, frames, points)
        return f'steer {frames} {len(ahead)} {paced}{guard}{format_points(points)}', gone

    def _flight_points(
        self, on: Point3, way: list[Point3], step: int, cut: int,
        velocity: Point3, flight: Flight,
    ) -> list[SteerPoint]:
        """Keep the launch and landing in the command, with room to accelerate on line."""
        launch, landing = way[step - 1], way[step]
        dx, dz = landing[0] - launch[0], landing[2] - launch[2]
        length = math.hypot(dx, dz)
        dx, dz = dx / length, dz / length
        approach = simplify([on] + self.straight(on, way[1:step]))[1:]
        if not approach:
            approach.append(SteerPoint(launch[0], launch[2]))
        approach[-1].hold = -1
        if velocity[0] * dx + velocity[2] * dz < flight.speed:
            for point in reversed(approach[:-1]):
                x, z = launch[0] - point.x, launch[2] - point.z
                if x * dx + z * dz < 0.0 or abs(x * dz - z * dx) > BESIDE_LINE:
                    break
                point.hold = -1
        return approach + simplify([landing] + self.straight(landing, way[step + 1 : cut + 1]))

    def _clear_state(
        self, layers: dict,
    ) -> tuple[
        tuple[dict[Point3, dict[Point3, bool]], dict[Point3, dict[Point3, bool]]],
        dict[tuple[int, int], float],
    ]:
        """Return (two-level result_cache by tight, safe_single_cell_heights) for a terrain layers dict."""
        caches = getattr(self, '_clear_caches', None)
        if caches is None:
            caches = {}
            self._clear_caches = caches
        lid = id(layers)
        entry = caches.get(lid)
        if entry is not None and entry[0] is layers:
            return entry[1], entry[2]
        cache: tuple[dict[Point3, dict[Point3, bool]], dict[Point3, dict[Point3, bool]]] = ({}, {})
        # A single-layer cell whose 4 cardinal neighbors all lie within (BESIDE_LINE - ON_LINE)
        # of its height guarantees 0 side misses for any query height within ON_LINE of it.
        margin = BESIDE_LINE - ON_LINE
        ways = getattr(self.guide, 'ways', None)
        if ways is not None and ways.ground.layers is layers and hasattr(ways, 'safe_single_cells'):
            safe_single = ways.safe_single_cells(margin)
        else:
            safe_single = {}
            layers_get = layers.get
            for cell, hs in layers.items():
                if len(hs) != 1:
                    continue
                h0 = hs[0]
                ci, cj = cell
                s1 = layers_get((ci + 1, cj))
                if not s1 or (abs(s1[0] - h0) > margin if len(s1) == 1 else all(abs(hh - h0) > margin for hh in s1)):
                    continue
                s2 = layers_get((ci - 1, cj))
                if not s2 or (abs(s2[0] - h0) > margin if len(s2) == 1 else all(abs(hh - h0) > margin for hh in s2)):
                    continue
                s3 = layers_get((ci, cj + 1))
                if not s3 or (abs(s3[0] - h0) > margin if len(s3) == 1 else all(abs(hh - h0) > margin for hh in s3)):
                    continue
                s4 = layers_get((ci, cj - 1))
                if not s4 or (abs(s4[0] - h0) > margin if len(s4) == 1 else all(abs(hh - h0) > margin for hh in s4)):
                    continue
                safe_single[cell] = h0
        caches[lid] = (layers, cache, safe_single)
        return cache, safe_single

    def clear(self, a: Point3, b: Point3, tight: bool = False) -> bool:
        """Whether the straight from a to b (places on the ground) runs over
        ground all the way; with tight=False, a full cell clear of edges; with
        tight=True, hugging inside edges is allowed where at least two sides
        stay supported."""
        layers = self.guide.ground.layers
        caches_t, safe_single = self._clear_state(layers)
        by_src = caches_t[1 if tight else 0]
        sub = by_src.get(a)
        if sub is not None:
            cached = sub.get(b)
            if cached is not None:
                return cached
        else:
            if len(by_src) >= 32768:
                by_src.clear()
            sub = by_src[a] = {}

        ax, ay, az = a
        dx, dy, dz = b[0] - ax, b[1] - ay, b[2] - az
        steps = math.ceil(math.hypot(dx, dz) / 0.5)
        if steps <= 1:
            sub[b] = True
            return True
        layers_get = layers.get
        safe_get = safe_single.get
        floor = math.floor
        on_line = ON_LINE
        beside_line = BESIDE_LINE
        max_miss = 2 if tight else 0
        inv_steps = 1.0 / steps
        ok = True
        mid = steps >> 1
        # Test midpoint first to reject chords across gaps/corners in 1 step.
        n = mid
        first_iter = True
        while True:
            t = n * inv_steps
            h = ay + dy * t
            i = floor(ax + dx * t)
            j = floor(az + dz * t)
            cell = (i, j)
            sh0 = safe_get(cell)
            if sh0 is not None:
                if abs(sh0 - h) > on_line:
                    ok = False
                    break
            else:
                hs = layers_get(cell)
                if not hs:
                    ok = False
                    break
                if len(hs) == 1:
                    if abs(hs[0] - h) > on_line:
                        ok = False
                        break
                else:
                    for hh in hs:
                        if abs(hh - h) <= on_line:
                            break
                    else:
                        ok = False
                        break
                misses = 0
                for ncell in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)):
                    shs = layers_get(ncell)
                    if not shs:
                        misses += 1
                        if misses > max_miss:
                            ok = False
                            break
                    elif len(shs) == 1:
                        if abs(shs[0] - h) > beside_line:
                            misses += 1
                            if misses > max_miss:
                                ok = False
                                break
                    else:
                        for hh in shs:
                            if abs(hh - h) <= beside_line:
                                break
                        else:
                            misses += 1
                            if misses > max_miss:
                                ok = False
                                break
                if not ok:
                    break
            if first_iter:
                first_iter = False
                n = 1
                if n == mid:
                    n += 1
            else:
                n += 1
                if n == mid:
                    n += 1
            if n >= steps:
                break
        sub[b] = ok
        return ok

    def straight(self, at: Point3, way: list[Point3], tight: bool = False) -> list[Point3]:
        """From a place on the ground, the way's points with those left out
        that a straight line over clear ground passes: fewer bends to slow
        down for, and less far."""
        if not way:
            return []
        layers = self.guide.ground.layers
        scaches = getattr(self, '_straight_caches', None)
        if scaches is None:
            scaches = {}
            self._straight_caches = scaches
        lid = id(layers)
        sentry = scaches.get(lid)
        if sentry is not None and sentry[0] is layers:
            scache = sentry[1]
        else:
            scache = {}
            scaches[lid] = (layers, scache)
        skey = (at, tuple(way), tight)
        hit_way = scache.get(skey)
        if hit_way is not None:
            return list(hit_way)
        caches_t, _ = self._clear_state(layers)
        by_src = caches_t[1 if tight else 0]
        by_src_get = by_src.get
        clear = self.clear
        kept, last, n = [], at, 0
        way_len = len(way)
        while n < way_len:
            far = n
            hi = way_len - 1 if n + FAR_LINE >= way_len else n + FAR_LINE
            sub = by_src_get(last)
            if sub is not None:
                sub_get = sub.get
                for m in range(hi, n, -1):
                    wm = way[m]
                    hit = sub_get(wm)
                    if hit is None:
                        hit = clear(last, wm, tight=tight)
                    if hit:
                        far = m
                        break
            else:
                for m in range(hi, n, -1):
                    if clear(last, way[m], tight=tight):
                        far = m
                        break
            kept.append(way[far])
            last, n = way[far], far + 1
        if len(scache) >= 8192:
            scache.clear()
        scache[skey] = tuple(kept)
        return kept

    def run_up(self, state: State, back: float, cells: float) -> tuple[str, str, float] | None:
        """Back from the way ahead, to a stop, and then along it flat out:
        the two commands, and the cells of the way followed."""
        way = self.guide.ahead(state.at, state.ball, 4.0)
        ahead = self.guided(state, cells, rush=True)
        if len(way) < 2 or ahead is None:
            return None
        dx, dz = way[-1][0] - state.at[0], way[-1][2] - state.at[2]
        length = math.hypot(dx, dz) or 1.0
        behind = (state.at[0] - dx / length * back, state.at[1], state.at[2] - dz / length * back)
        if not self.supported(behind):
            return None
        frames = int(back / SLOWEST) + SPARE
        return f'steer {frames} 0 {behind[0]:.2f},{behind[2]:.2f}', ahead[0], ahead[1]

    def run_back(self, node: Node, back: float) -> tuple[str, str] | None:
        """Back the way the ball came, as far as back, to a stop, and from
        there along the guide's way flat out: speed for what it could not
        climb or leap from where it stood."""
        places, gone, last = [], 0.0, node
        while last.parent is not None and gone < back:
            gone += math.dist(last.state.at, last.parent.state.at)
            last = last.parent
            places.append(last.state.at)
        if gone < back / 2:
            return None
        # (back through a trafo it came out of, the ball stays what it is)
        ahead = self.guided(replace(last.state, ball=node.state.ball), gone + RUN_ON, rush=True)
        if ahead is None:
            return None
        points = [SteerPoint(p[0], p[2]) for p in places]
        frames = int(gone / SLOWEST) + SPARE
        return f'steer {frames} 0 {format_points(points)}', ahead[0]

    def _push_supported(self, x: float, y: float, z: float) -> bool:
        """Whether ground exists near (x, z) on a level or sloped approach to a movable body."""
        layers = self.guide.ground.layers
        i, j = math.floor(x), math.floor(z)
        floor_y = y - BALL_UP
        return any(
            -4.5 <= h - floor_y <= 2.5
            for di in (-1, 0, 1)
            for dj in (-1, 0, 1)
            for h in layers.get((i + di, j + dj), [])
        )

    def pushes(self, state: State) -> list[tuple[str, str]]:
        """Runs at the bodies near, from each side that has ground to run from."""
        found = []
        near = sorted(
            (math.dist(at, state.at), body, name, at)
            for body, (name, at) in (state.bodies or {}).items()
            if body not in self.restless and not name.startswith('Ball_')
            and math.dist(at, state.at) < PUSH_NEAR
        )
        for _, body, name, at in near[:3]:
            loose_blocker = name.startswith(('P_Ball_', 'P_Box_'))
            for dx, dz in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                run = (at[0] - dx * PUSH_FROM, at[1], at[2] - dz * PUSH_FROM)
                if not (self.supported(run) or (loose_blocker and self._push_supported(*run))):
                    continue
                points = [
                    SteerPoint(run[0], run[2]),
                    SteerPoint(at[0] + dx * 2.0, at[2] + dz * 2.0, push=PUSH_FRAMES),
                ]
                frames = int(math.dist(run, state.at) / SLOWEST) + SPARE + PUSH_FRAMES
                found.append(
                    (
                        f'push {name}#{body} {dx:+d}{dz:+d}',
                        f'steer {frames} 0 {format_points(points)}',
                    )
                )
                if (
                    loose_blocker and state.ball in ('Stone', 'Wood')
                    and (at[0] - state.at[0]) * dx + (at[2] - state.at[2]) * dz >= -2.0
                ):
                    ram_points = [
                        SteerPoint(run[0], run[2]),
                        SteerPoint(at[0] + dx * 6.0, at[2] + dz * 6.0, hold=-1),
                    ]
                    ram_frames = int((math.dist(run, state.at) + PUSH_FROM + 6.0) / SLOWEST) + SPARE
                    found.append(
                        (
                            f'ram {name}#{body} {dx:+d}{dz:+d}',
                            f'steer {ram_frames} 0 {format_points(ram_points)}',
                        )
                    )
        return found

    def side_pushes(self, state: State) -> list[tuple[str, tuple[str, ...]]]:
        """Push across an elongated body away from its pivot, where both sides have ground."""
        found = []
        for body, part in self.parts.items():
            seen, axes = (state.bodies or {}).get(body), (state.turns or {}).get(body)
            if seen is None or axes is None or body in self.restless:
                continue
            at = seen[1]
            if math.dist(at, state.at) > PUSH_ARM_REACH:
                continue
            corners = self._corners(body)
            if corners is None:
                continue
            spans = np.ptp(corners @ np.array(axes).reshape(3, 3), axis=0)
            along = 0 if spans[0] > spans[2] else 2
            across = 2 - along
            if spans[along] < PUSH_ARM_SPAN or spans[across] > PUSH_FROM:
                continue
            for side in (-1, 1):
                for offset in (0.23, 0.27):
                    lane = list(at)
                    lane[along] = math.floor(at[along] + side * spans[along] * offset) + 0.5
                    lane[1] = state.at[1]
                    for direction in (-1, 1):
                        start, end = list(lane), list(lane)
                        start[across] = round(at[across] - direction * (PUSH_FROM - 0.5))
                        end[across] = round(at[across] + direction * (PUSH_FROM - 0.5))
                        distance = math.dist(start, state.at)
                        if distance > PUSH_ARM_REACH or not (
                            self.supported(start) and self.supported(end)
                        ):
                            continue
                        frames = int(distance / SLOWEST) + SPARE
                        found.append((f'push across {part.name}', (
                            f'steer {frames} 0 {start[0]:g},{start[2]:g}',
                            f'steer {PUSH_ARM_THROUGH} 0 {end[0]:g},{end[2]:g},,rush',
                            f'step {PUSH_ARM_SETTLE} 0',
                        )))
        return found

    def wait_crossings(self, state: State) -> list[tuple[str, tuple[str, ...]]]:
        """Timed wait-then-cross options for periodic obstacles on the way ahead."""
        oscillators = getattr(self, 'oscillators', None)
        if not oscillators or not state.ball:
            return []
        way = self.guide.ahead(state.at, self.becoming(state), 36.0)
        if len(way) < 2:
            return []
        found = []
        for body, (center, axis, half) in oscillators.items():
            if math.dist(state.at, center) > PHASE_NEAR:
                continue
            name = self.began.get(body, ('',))[0]
            if not name or name.startswith('Ball_'):
                continue
            near_i = min(range(len(way)), key=lambda idx: math.dist(way[idx], center))
            if math.dist(way[near_i], center) > WAIT_PATH_NEAR:
                continue
            stand = way[0]
            for idx in range(near_i, -1, -1):
                if math.hypot(way[idx][0] - center[0], way[idx][2] - center[2]) >= max(
                    5.0, half + 2.0
                ):
                    stand = way[idx]
                    break
            past = way[-1]
            for idx in range(near_i, len(way)):
                if math.hypot(way[idx][0] - center[0], way[idx][2] - center[2]) >= max(
                    8.0, half + 5.0
                ):
                    past = way[idx]
                    break
            if math.hypot(past[0] - stand[0], past[2] - stand[2]) < 4.0:
                continue
            reach = max(1.0, min(2.5, 0.3 * half))
            for side, tag in ((-0.85, '-'), (0.85, '+')):
                wx = center[0] + side * half * axis[0]
                wz = center[2] + side * half * axis[2]
                pts = [
                    SteerPoint(stand[0], stand[2], wait=(name, wx, wz, reach)),
                    SteerPoint(past[0], past[2], hold=-1),
                ]
                found.append((
                    f'wait {name}#{body}{tag}',
                    (f'steer {WAIT_FRAMES} 0 {format_points(pts)}',),
                ))
        return found

    def _braced_rail(self, state: State) -> tuple[str, ...] | None:
        """Lean into a high parallel guard until a straight rail turns off to its side."""
        ground = self.guide.ground
        if not ground.rails:
            return None
        path = self.guide.ahead(state.at, state.ball, 80.0)

        def beam(point: Point3) -> bool:
            x, y, z = point
            return (math.floor(x), math.floor(z), y) in ground.rails

        start = next((i for i, p in enumerate(path) if beam(p)), None)
        if start is None or start + 1 >= len(path):
            return None
        x, _, z = path[start]
        dx, dz = path[start + 1][0] - x, path[start + 1][2] - z
        if (dx, dz) not in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            return None
        end = start
        while end + 1 < len(path) and beam(path[end + 1]):
            end += 1
            if (path[end][0], path[end][2]) != (x + dx * (end - start), z + dz * (end - start)):
                return None
        if end - start < 8 or end + 1 == len(path):
            return None

        # The guard is about one ball radius to the side and one diameter
        # above the running rail. Check the entire stretch before leaning.
        def guarded(p: Point3, nx: float, nz: float) -> bool:
            i, j = math.floor(p[0] + nx * BALL_UP), math.floor(p[2] + nz * BALL_UP)
            return any(
                abs(h - p[1] - 2 * BALL_UP) <= 1 and (i, j, h) in ground.rails
                for h in ground.layers.get((i, j), ())
            )

        # The guide may jump the last cells. Aim as far along the rail
        # as the first landing, even when it lies diagonally off the end.
        ex, _, ez = path[end + 1]
        along = (ex - x) * dx + (ez - z) * dz
        if along <= end - start:
            return None
        for nx, nz in ((-dz, dx), (dz, -dx)):
            if not any(
                (u - x) * nx + (v - z) * nz >= BALL_UP
                for u, _, v in path[end + 1:end + 7]
            ):
                continue
            if not all(guarded(p, nx, nz) for p in path[start:end + 1]):
                continue
            # A target beyond the guard maintains lateral pressure. Let the
            # ball coast onto the landing before scoring this branch.
            ax, _, az = path[max(0, start - 1)]
            points = [
                SteerPoint(ax, az, hold=-1),
                SteerPoint(x + along * dx + 5 * nx, z + along * dz + 5 * nz, hold=-1),
            ]
            return f'steer {WAIT_FRAMES} 0 {format_points(points)}', f'step {2 * SETTLE} 0'
        return None

    def _narrow_ahead(self, state: State, cells: float = NARROW_LOOKAHEAD) -> bool:
        """Whether the guide's way ahead enters a narrow rail or ledge."""
        for _, _, _, kind_idx in self.guide.steps(state.at, state.ball, cells):
            kind = self.guide.ways.kinds[kind_idx]
            base = kind[2] if kind[0] == 'grade' else kind
            if base in (('roll', 'beam'), ('roll', 'narrow')):
                return True
        return False

    def _seesaw_ahead(self, state: State, cells: float = 20.0) -> bool:
        """Whether the guide's way ahead rides a tipping seesaw (P_Modul_30_Wippe)."""
        for _, _, _, kind_idx in self.guide.steps(state.at, state.ball, cells):
            kind = self.guide.ways.kinds[kind_idx]
            base = kind[2] if kind[0] == 'grade' else kind
            if base == ('ride', 'P_Modul_30_Wippe'):
                return True
        return False

    def _blocker_ahead(self, state: State, cells: float = 16.0) -> bool:
        """Whether the guide's way ahead runs into a loose ball or crate blocker."""
        for _, _, _, kind_idx in self.guide.steps(state.at, state.ball, cells):
            kind = self.guide.ways.kinds[kind_idx]
            base = kind[2] if kind[0] == 'grade' else kind
            if (
                len(base) >= 2 and base[0] in ('push', 'ride')
                and isinstance(base[1], str) and base[1].startswith(('P_Ball_', 'P_Box_'))
            ):
                return True
        return False

    def _lookahead_scan(
        self, state: State, *, need_first_hard: bool, need_mech: bool,
    ) -> tuple[bool, bool, bool, float, tuple]:
        """Scan the guide's way ahead once to get narrow, seesaw, blocker, and first_hard."""
        need = max(
            NARROW_LOOKAHEAD,
            32.0 if need_first_hard else 0.0,
            20.0 if need_mech else 0.0,
        )
        guide = self.guide
        kinds = guide.ways.kinds
        narrow = False
        seesaw = False
        blocker = False
        first_dist = math.inf
        first_kind: tuple = ('roll', 'open')
        if hasattr(guide, '_trace'):
            steps_all, _, cum_all, _, count = guide._trace(state.at, state.ball, need)
            for idx_s in range(count):
                gone = cum_all[idx_s]
                kind = kinds[steps_all[idx_s][3]]
                base = kind[2] if kind[0] == 'grade' else kind
                if not narrow and gone < NARROW_LOOKAHEAD and base in (('roll', 'beam'), ('roll', 'narrow')):
                    narrow = True
                if need_mech:
                    if not seesaw and gone < 20.0 and base == ('ride', 'P_Modul_30_Wippe'):
                        seesaw = True
                    if (
                        not blocker and gone < 16.0 and len(base) >= 2
                        and base[0] in ('push', 'ride')
                        and isinstance(base[1], str) and base[1].startswith(('P_Ball_', 'P_Box_'))
                    ):
                        blocker = True
                if need_first_hard and first_dist == math.inf and gone < 32.0 and kind != ('roll', 'open'):
                    first_dist = gone
                    first_kind = kind
            return narrow, seesaw, blocker, first_dist, first_kind
        steps = guide.steps(state.at, state.ball, need)
        place = guide.place
        dist_fn = math.dist
        gone = 0.0
        for a, b, _, kind_idx in steps:
            kind = kinds[kind_idx]
            base = kind[2] if kind[0] == 'grade' else kind
            if not narrow and gone < NARROW_LOOKAHEAD and base in (('roll', 'beam'), ('roll', 'narrow')):
                narrow = True
            if need_mech:
                if not seesaw and gone < 20.0 and base == ('ride', 'P_Modul_30_Wippe'):
                    seesaw = True
                if (
                    not blocker and gone < 16.0 and len(base) >= 2
                    and base[0] in ('push', 'ride')
                    and isinstance(base[1], str) and base[1].startswith(('P_Ball_', 'P_Box_'))
                ):
                    blocker = True
            if need_first_hard and first_dist == math.inf and gone < 32.0 and kind != ('roll', 'open'):
                first_dist = gone
                first_kind = kind
            gone += dist_fn(place(a), place(b))
        return narrow, seesaw, blocker, first_dist, first_kind

    def options(self, node: Node) -> list[tuple]:
        """The tries of a state's next turn: label, command, cells of the
        guide's way followed, and, for an option along it, its family and
        the kind of step it has to get past."""
        state, turn, found = node.state, node.rounds, []
        self.guide = node.guide
        if not self.racing:
            # a place worked at without getting on is a hard one: its states are given at
            # once what its others have come to, turn after turn, not the plain options again
            spot = self._spot(state)
            turn += self.spots.get(spot, 0) // SPOT_TURNS
            self.spots[spot] = self.spots.get(spot, 0) + 1
        if self.racing:
            # flat out along the way first; then, a turn later each, what any state is given
            if turn == 0:
                for label, cells, how in RACE:
                    made = self.guided(state, cells, **how)
                    if made:
                        found.append((label, (made[0],), made[1], '', ()))
                return found
            turn -= 1
            if turn == 0:
                # what the way found did from where it was near here, with this ball and world
                near = [
                    (math.dist(a.state.at, state.at), n) for n, (a, _) in enumerate(self.seeded)
                    if a.state.ball == state.ball and math.dist(a.state.at, state.at) < SEED_NEAR
                    and self.moved(a.state) == self.moved(state)
                ]
                if near:
                    before = self.seeded[min(near)[1]][1]
                    found.append((f'as before: {before.label}', before.commands, 0.0, '', ()))
        elif self.objective is not None and node.rounds == 0:
            found += [
                (label, commands, 0.0, '', ())
                for label, commands in self.objective.actions(state)
            ]

        def guided(label, cells, family='', **how):
            made = self.guided(state, cells, **how)
            if made:
                ahead = self.guide.ahead_kind(state.at, state.ball, cells) if family else ()
                found.append((label, (made[0],), made[1], family, ahead))

        need_mech = not self.racing and node.rounds == 0
        if not self.racing:
            narrow, seesaw_ahead, blocker_ahead, first_dist, first_kind = self._lookahead_scan(
                state, need_first_hard=(turn in (0, 1)), need_mech=need_mech,
            )
        else:
            narrow = seesaw_ahead = blocker_ahead = False
            first_dist, first_kind = (
                self.guide.first_hard(state.at, state.ball, 32.0)
                if turn in (0, 1) else (math.inf, ('roll', 'open'))
            )
        if turn in (0, 1):
            # along the way: first the four that have got on most, before such a step
            book = self.guide.book

            def ahead_kind_fast(cells: float) -> tuple:
                return first_kind if first_dist < cells else ('roll', 'open')

            ranked = sorted(
                ALONG,
                key=lambda o: -math.sqrt(o[1]) * book.chance(
                    state.ball, ahead_kind_fast(o[1]), o[0]
                ),
            )
            if narrow:
                other = [o for o in ranked if o[0] != 'careful']
                ranked = list(CAREFUL_ALONG) + other
            for family, cells, how in ranked[:4] if turn == 0 else ranked[4:]:
                if family == 'runup':
                    made = self.run_up(state, how['back'], cells)
                    if made:
                        ahead = ahead_kind_fast(cells)
                        found.append((f'run up {cells}', made[:2], made[2], family, ahead))
                    continue
                aside = f' aside {how["aside"]:+g}' if 'aside' in how else ''
                made = self.guided(state, cells, **how)
                if made:
                    ahead = ahead_kind_fast(cells)
                    found.append((f'{"go" if aside else family} {cells}{aside}', (made[0],), made[1], family, ahead))
            if narrow and turn == 0 and state.speed > 0.20:
                guided('careful 24 slow', 24, 'careful', careful=True, pace=0.65)
            if first_kind == ('lift',) and state.ball == 'Paper' and turn == 1:
                for lc in (-1.0, 0.0, 1.2):
                    guided(f'lift glide {lc:+.1f}', 32, 'rush', rush=True, lift_clearance=lc)
        elif turn in (2, 3):
            frames = 30 if turn == 2 else 60
            found += [
                (f'keys {keys} {frames}', (f'step {frames} {keys}',), 0.0, '', ()) for keys in KEYS
            ]
            if turn == 2:
                found += [(label, (command,), 0.0, '', ()) for label, command in self.pushes(state)]
            else:
                found += [(f'wait {n}', (f'step {n} 0',), 0.0, '', ()) for n in (60, 150)]
            # a run from further back each time: what a climb or a leap asks for is speed
            for back in RUN_BACK[:2] if turn == 2 else RUN_BACK[2:]:
                made = self.run_back(node, back)
                if made:
                    found.append((f'run back {back:g}', made, 0.0, '', ()))
        else:
            for idx in range(6):
                if narrow and idx < 3:
                    cells = self.random.uniform(8, 36)
                    aside = self.random.choice((0.0, 0.0, self.random.uniform(-0.8, 0.8)))
                    pace = self.random.choice((0.65, 0.85, 1.0))
                    guided(
                        f'careful {cells:.0f} aside {aside:+.1f} pace {pace:g}',
                        cells, careful=True, aside=aside, pace=pace,
                    )
                    continue
                cells = self.random.uniform(4, 40)
                aside = self.random.choice((0.0, self.random.uniform(-3, 3)))
                rush = self.random.random() < 0.4
                lc = (-1.0, 0.0, 1.2, 1.7, 2.5, 3.4)[idx] if state.ball == 'Paper' else None
                guided(f'go {cells:.0f} aside {aside:+.1f}{" rush" if rush else ""}', cells,
                       rush=rush, aside=aside, lift_clearance=lc)
            back = self.random.uniform(15.0, 120.0)
            made = self.run_back(node, back)
            if made:
                found.append((f'run back {back:.0f}', made, 0.0, '', ()))
            for _ in range(6):
                keys, frames = self.random.choice(KEYS), self.random.randint(10, 90)
                found.append((f'keys {keys} {frames}', (f'step {frames} {keys}',), 0.0, '', ()))
        if need_mech:
            if narrow or node is self.root:
                crossing = self._braced_rail(state)
                if crossing:
                    found.append(('brace rail', crossing, 0.0, '', ()))
            found += [
                (label, given, 0.0, '', ()) for label, given in self.wait_crossings(state)
            ]
            if seesaw_ahead:
                guided('seesaw 28', 28, 'careful', careful=True, pace=0.75)
                guided('seesaw 24 go', 24, 'go', pace=0.65)
            if blocker_ahead:
                found += [(label, (command,), 0.0, '', ()) for label, command in self.pushes(state)]
        if (not self.racing and self.guide.ways.terrain_search
                and node.rounds == 0 and state.ball in ('Wood', 'Stone')):
            found += [
                (label, given, 0.0, '', ()) for label, given in self.side_pushes(state)
            ]
        return found

    # the tree

    def sim_of(self, node: Node) -> Sim:
        """The node's game, waiting: made again from its parent's if let go."""
        if node.sim is None:
            sim = self.sim_of(node.parent).fork()
            if isinstance(sim, PoolSim) and len(node.commands) > 1:
                sim.run_many(node.commands)
            else:
                for command in node.commands:
                    sim.run(command)
            node.sim = sim
        return node.sim

    def _let_go(self) -> None:
        protected = set(getattr(self, 'arrivals', ()))
        live = [
            n for n in self.nodes.values()
            if n.sim is not None and n is not self.root and n is not self.best
            and n not in protected
        ]
        if len(live) <= LIVE:
            return
        live.sort(key=self.worth)
        anchors: set[Node] = set()
        for node in live[: LIVE // 2]:
            cur = node.parent
            while cur is not None and cur is not self.root:
                if cur.depth % ANCHOR_EVERY == 0 and cur.sim is not None:
                    anchors.add(cur)
                cur = cur.parent
        excess = len(live) - LIVE * 3 // 4
        evict = [n for n in reversed(live) if n not in anchors]
        if len(evict) < excess:
            evict += [n for n in reversed(live) if n in anchors]
        closing = []
        for node in evict[:excess]:
            closing.append(node.sim)
            node.sim = None
        _close_sims(closing)

    def _take(self, limit: int | None = None) -> list[Node]:
        if limit is None:
            limit = self.turn
        taken = []
        while self.queue and len(taken) < limit:
            worth, _, node = heapq.heappop(self.queue)
            if not node.held or node.spent or node in taken:
                continue
            if self.racing and self._hopeless(node):
                continue
            self._fit(node)
            if node.version != node.guide.version:
                self._ask(node)
            if self.worth(node) > worth + 1e-6:
                self._push(node)  # the guide thinks less of it now
                continue
            taken.append(node)
        return taken

    def _end(self, attempt: Try, *, discard: list[Sim] | None = None) -> Node | None:
        """What a finished try comes to: a node if it holds a cell now."""
        state, parent = attempt.sim.state, attempt.parent
        self.frames += state.frame - parent.state.frame
        was, self.guide = parent.state, parent.guide
        if self.racing:
            return self._end_race(attempt, discard=discard)

        def drop_sim(sim: Sim) -> None:
            if discard is not None:
                discard.append(sim)
            else:
                sim.close()

        def learn(
            failed: float, got_on: bool, outcome: str, ended: Point3 | None = None,
        ) -> None:
            parent.came[outcome] = parent.came.get(outcome, 0) + 1
            if attempt.way:
                self.guide.learn(
                    was.at, was.ball, attempt.way + TAIL, ended or state.at, failed,
                )
            if attempt.family:
                self.guide.book.option(was.ball, attempt.ahead, attempt.family, got_on)

        if state.deaths > self.root.state.deaths:
            learn(DEATH_BLAME, False, 'lost', ended=state.grounded or state.at)
            drop_sim(attempt.sim)
            return None
        node = self._node(parent, attempt.label, attempt.commands, state, attempt.sim)
        self._by_itself(parent, node)
        node.done = self._arrived(state)
        if (
            isinstance(self.objective, LowerStack)
            and not node.done
            and state.bodies
        ):
            cr_id = getattr(self, '_stack_crate_id', -1)
            if cr_id == -1:
                cx, cy, cz = self.objective.crate
                cr_id = next(
                    (
                        b for b, (n, p) in (self.root.state.bodies or {}).items()
                        if n.startswith('P_Modul_34_Kiste')
                        and math.hypot(p[0] - cx, p[2] - cz) < 2.5
                        and abs(p[1] - cy) < 3.0
                    ),
                    None,
                )
                self._stack_crate_id = cr_id
            if cr_id is not None:
                c_seen = state.bodies.get(cr_id)
                s_seen = state.bodies.get(self.objective.stone)
                cx, _, cz = self.objective.crate
                if (
                    (c_seen is None or math.hypot(c_seen[1][0] - cx, c_seen[1][2] - cz) >= 6.0)
                    and s_seen is not None
                    and self.objective.start[1] - s_seen[1][1] < 2.0
                ):
                    self._wedged_count = getattr(self, '_wedged_count', 0) + 1
                    wp = getattr(self, '_wedged_parents', None)
                    if wp is None:
                        wp = set()
                        self._wedged_parents = wp
                    wp.add(parent.key)
        if (
            self.objective is None and not node.done
            and state.checkpoints > self.root.state.checkpoints
        ):
            learn(STALL_BLAME, False, 'wrong ball')
            drop_sim(attempt.sim)
            return None
        holder = self.nodes.get(node.key)
        fast_slot = len(node.key) > 5 and node.key[5] == 'fast'
        if holder is None:
            keeps = False
        elif holder.done != node.done:
            keeps = holder.done  # a state at the goal is not given up for one that is not
        elif (
            fast_slot and holder is not self.root
            and node.aligned > holder.aligned + SPEED_BETTER
            and state.frame <= holder.state.frame + FAST_FRAME_MARGIN
        ):
            keeps = False
        else:
            keeps = holder.state.frame <= state.frame + (0 if node.done else BETTER)
        if keeps or holder is self.root:
            stalled = node.key == parent.key
            outcome = 'stayed' if stalled else 'no sooner'
            learn(STALL_BLAME if stalled else 0.0, not stalled, outcome)
            drop_sim(attempt.sim)
            return None
        learn(0.0, True, 'new')
        if holder is not None:
            holder.held = False
            if holder.sim is not None and holder is not self.root:
                drop_sim(holder.sim)
                holder.sim = None
        self.nodes[node.key] = node
        return node

    def _stirring(
        self, before: State, after: State, *, restless: Collection[int] | None = None,
    ) -> bool:
        """Whether a part of the level still moves (a plank falling, a bridge
        swinging): a state is not taken till they have come to rest."""
        if not self.parts:
            return False
        nb_b = non_ball_bodies_key(before)
        if nb_b is not None and nb_b == non_ball_bodies_key(after):
            return False
        skip = self.restless if restless is None else restless
        stir_parts = getattr(self, '_stir_parts_cache', None)
        if stir_parts is None:
            stir_parts = [
                (body, part_kind(part.name) == 'P_Modul_30_Wippe')
                for body, part in self.parts.items()
                if part_kind(part.name) != 'P_Modul_29_Platte'
            ]
            self._stir_parts_cache = stir_parts
        b_bodies = before.bodies or {}
        a_bodies = after.bodies or {}
        b_turns = None
        a_turns = None
        turns_loaded = False
        b_get = b_bodies.get
        a_get = a_bodies.get
        bax, bay, baz = before.at
        aax, aay, aaz = after.at
        far_sq = 120.0 * 120.0
        wippe_sq = 12.0 * 12.0
        stir_pos, stir_turn = STIR
        stir_pos_sq = stir_pos * stir_pos
        for body, is_wippe in stir_parts:
            if body in skip:
                continue
            a, b = b_get(body), a_get(body)
            if a is None or b is None:
                continue
            ax, ay, az = a[1]
            bx, by, bz = b[1]
            adx, ady, adz = aax - bx, aay - by, aaz - bz
            dist_a_sq = adx * adx + ady * ady + adz * adz
            if dist_a_sq > far_sq:
                bdx, bdy, bdz = bax - ax, bay - ay, baz - az
                if bdx * bdx + bdy * bdy + bdz * bdz > far_sq:
                    # Distant background bodies (e.g. another sector's planks) cannot be
                    # reacting to the ball; do not stall every try waiting on them.
                    continue
            if is_wippe and dist_a_sq < wippe_sq:
                # Do not force idle settles while the ball is actively tipping/riding a seesaw.
                continue
            ddx, ddy, ddz = ax - bx, ay - by, az - bz
            if ddx * ddx + ddy * ddy + ddz * ddz > stir_pos_sq:
                return True
            if not turns_loaded:
                b_turns = before.turns or {}
                a_turns = after.turns or {}
                turns_loaded = True
            ta, tb = b_turns.get(body), a_turns.get(body)
            if ta and tb and (
                abs(ta[0] - tb[0]) > stir_turn
                or abs(ta[1] - tb[1]) > stir_turn
                or abs(ta[2] - tb[2]) > stir_turn
                or abs(ta[3] - tb[3]) > stir_turn
                or abs(ta[4] - tb[4]) > stir_turn
                or abs(ta[5] - tb[5]) > stir_turn
                or abs(ta[6] - tb[6]) > stir_turn
                or abs(ta[7] - tb[7]) > stir_turn
                or abs(ta[8] - tb[8]) > stir_turn
            ):
                return True
        return False

    def _by_itself(self, parent: Node, node: Node) -> None:
        """Notes the bodies that moved with the ball nowhere near them, and
        how they were found: one that keeps coming to rest elsewhere moves by
        itself (arms that turn once woken), and where it is tells no state
        from another; one that comes to a few (a plank that falls once woken)
        is part of the world the ball has made."""
        switches = getattr(self, 'switches', ())
        pushers = getattr(self, 'pushers', ())
        for body, there in node.key[4] - parent.key[4]:
            at = self.began[body][1]
            far = min(math.dist(at, parent.state.at), math.dist(at, node.state.at))
            if there is not None and far > 120.0 and body not in switches and body not in pushers:
                self.restless.add(body)
            elif far > PUSH_NEAR:
                seen = self.wandered.setdefault(body, set())
                seen.add(there)
                if len(seen) > WANDERS:
                    self.restless.add(body)

    def _hopeless(self, node: Node) -> bool:
        """Racing: it could not beat the best even moving at RACE_FASTEST along
        the shortest admissible physical path."""
        guide = node.guide or self.guide
        if hasattr(guide, 'min_distance'):
            dist = guide.min_distance(node.state.at)
        else:
            dist = math.dist(node.state.at, guide.goal)
        least = dist / RACE_FASTEST
        slack = EXIT_BB_MARGIN if (getattr(self, 'goal_pool', 1) > 1 and dist < EXIT_BB_DIST) else 0
        return node.state.frame + least >= self.best.state.frame + slack

    def _record_arrival(self, node: Node, drop_sim: Callable[[Sim], None]) -> None:
        """Retain up to goal_pool*2 Pareto-diverse checkpoint arrivals for sector beam."""
        assert self.best is not None
        limit = self.best.state.frame + EXIT_FRAME_MARGIN
        cap = max(self.goal_pool * 2, 6)
        # Prune any stale arrivals that fell outside the margin after a faster best arrived.
        kept: list[Node] = []
        for prev in self.arrivals:
            if prev is self.best or prev.state.frame <= limit:
                kept.append(prev)
            elif prev.sim is not None and self.nodes.get(prev.key) is not prev:
                drop_sim(prev.sim)
                prev.sim = None
        if node is not self.best and node.state.frame > limit:
            if node.sim is not None:
                drop_sim(node.sim)
                node.sim = None
            self.arrivals = kept
            return
        if all(prev is not node for prev in kept):
            kept.append(node)
        if len(kept) <= cap:
            self.arrivals = kept
            return
        # Always preserve self.best, fastest arrivals, highest exit speeds, and distinct balls.
        selected: list[Node] = [self.best] if any(n is self.best for n in kept) else []
        seen_ids = {id(n) for n in selected}
        # First keep the fastest distinct arrival per ball type.
        by_frame = sorted(kept, key=lambda n: (n.state.frame, -n.state.speed))
        seen_balls = {n.state.ball for n in selected}
        for cand in by_frame:
            if len(selected) >= cap:
                break
            if id(cand) not in seen_ids and cand.state.ball not in seen_balls:
                selected.append(cand)
                seen_ids.add(id(cand))
                seen_balls.add(cand.state.ball)
        # Next keep highest exit speed candidates with distinct pose/velocity.
        by_speed = sorted(kept, key=lambda n: (-n.state.speed, n.state.frame))
        for cand in by_speed:
            if len(selected) >= cap:
                break
            if id(cand) in seen_ids:
                continue
            too_close = any(
                other.state.ball == cand.state.ball
                and abs(other.state.frame - cand.state.frame) <= 4
                and math.dist(other.state.at, cand.state.at) < 1.2
                and math.dist(other.state.velocity, cand.state.velocity) < 0.08
                for other in selected
            )
            if not too_close:
                selected.append(cand)
                seen_ids.add(id(cand))
        for cand in by_frame:
            if len(selected) >= cap:
                break
            if id(cand) not in seen_ids:
                selected.append(cand)
                seen_ids.add(id(cand))
        for cand in kept:
            if id(cand) not in seen_ids and cand.sim is not None and self.nodes.get(cand.key) is not cand:
                drop_sim(cand.sim)
                cand.sim = None
        self.arrivals = selected

    def select_exits(
        self, count: int, next_dir: tuple[float, float] | None = None,
    ) -> list[Node]:
        """Select up to count Pareto-diverse live arrival nodes (always including best)."""
        pool = [n for n in self.arrivals if n.sim is not None]
        if self.best is not None and self.best.sim is not None and all(n is not self.best for n in pool):
            pool.insert(0, self.best)
        if not pool or count <= 0:
            return []
        if count == 1:
            best_node = min(pool, key=lambda n: n.state.frame)
            return [best_node]

        def exit_proj(node: Node) -> float:
            if next_dir is None:
                return node.state.speed
            return node.state.velocity[0] * next_dir[0] + node.state.velocity[2] * next_dir[1]

        ordered_frame = sorted(pool, key=lambda n: (n.state.frame, -exit_proj(n)))
        chosen: list[Node] = [ordered_frame[0]]
        chosen_ids = {id(chosen[0])}
        # Slot 2+: distinct ball first, then Pareto-nondominated higher exit velocity / distinct pose.
        seen_balls = {chosen[0].state.ball}
        for cand in ordered_frame[1:]:
            if len(chosen) >= count:
                break
            if cand.state.ball not in seen_balls:
                chosen.append(cand)
                chosen_ids.add(id(cand))
                seen_balls.add(cand.state.ball)
        ordered_vel = sorted(pool, key=lambda n: (-exit_proj(n), n.state.frame))
        for cand in ordered_vel:
            if len(chosen) >= count:
                break
            if id(cand) in chosen_ids:
                continue
            cproj = exit_proj(cand)
            dominated = any(
                other.state.ball == cand.state.ball
                and other.state.frame <= cand.state.frame
                and exit_proj(other) >= cproj - 0.08
                for other in chosen
            )
            if dominated:
                continue
            distinct = all(
                other.state.ball != cand.state.ball
                or abs(cproj - exit_proj(other)) >= 0.08
                for other in chosen
            )
            if distinct:
                chosen.append(cand)
                chosen_ids.add(id(cand))
        return chosen

    @staticmethod
    def _race_beats(node: Node, holder: Node) -> bool:
        """Cycle-free velocity-aligned Pareto dominance test for racing cells."""
        f_new, f_old = node.state.frame, holder.state.frame
        if f_new < f_old - RACE_FRAME_DOMINATE:
            return True
        if f_new < f_old - RACE_BETTER and node.aligned >= holder.aligned - RACE_SPEED_BETTER:
            return True
        if f_new <= f_old and node.aligned >= holder.aligned + RACE_SPEED_BETTER:
            return True
        return False

    def _end_race(self, attempt: Try, *, discard: list[Sim] | None = None) -> Node | None:
        state, was = attempt.sim.state, attempt.parent.state

        def drop_sim(sim: Sim) -> None:
            if discard is not None:
                discard.append(sim)
            else:
                sim.close()

        def learn(failed: float, ended: Point3 | None = None) -> None:
            if attempt.way:
                self.guide.learn(
                    was.at, was.ball, attempt.way + TAIL, ended or state.at, failed,
                )

        if state.deaths > self.root.state.deaths:
            learn(DEATH_BLAME, ended=state.grounded or state.at)
            drop_sim(attempt.sim)
            return None
        node = self._node(attempt.parent, attempt.label, attempt.commands, state, attempt.sim)
        learn(STALL_BLAME if node.key == attempt.parent.key else 0.0)
        if self._arrived(state):
            node.done = True
            if self.goal_pool > 1:
                if state.frame < self.best.state.frame:
                    self.best = node
                self._record_arrival(node, drop_sim)
            elif state.frame < self.best.state.frame:
                if self.best.sim is not None and self.nodes.get(self.best.key) is not self.best:
                    drop_sim(self.best.sim)
                    self.best.sim = None
                self.best = node
            else:
                drop_sim(attempt.sim)
            return None
        holder = self.nodes.get(node.key)
        if self._hopeless(node) or (
            holder is not None
            and (holder is self.root or not self._race_beats(node, holder))
        ):
            drop_sim(attempt.sim)
            return None
        if holder is not None:
            holder.held = False
            if holder.sim is not None:
                drop_sim(holder.sim)
                holder.sim = None
        self.nodes[node.key] = node
        return node

    def race(self, goal: Node, tries: int) -> Node:
        """The quickest way to the goal that tries more find, the way
        already found to beat.  The search starts again from the root with
        frames as what counts: a cell is told apart by the ball's aligned speed
        too, states are taken by the frames so far and what is left, and one
        that could not beat the best is dropped.  From each, the guide's way is
        run flat out first, near and far, and then what any state is given;
        and where the way found did something of its own (keys, a push, a
        wait), the same is tried again from the state that comes there
        sooner."""
        way, node = [], goal
        while node is not None:
            way.insert(0, node)
            node = node.parent
        self.seeded = list(zip(way, way[1:]))
        self.racing, self.best = True, goal
        if self.goal_pool > 1:
            if goal.sim is not None and all(n is not goal for n in self.arrivals):
                self.arrivals.append(goal)
            keep_set = set(self.arrivals) | {goal}
            self.close(keep=goal, keep_set=keep_set)
        else:
            self.arrivals = []
            self.close(keep=goal)
        saved_doubt = {k: g.flight_doubt for k, g in self.guides.items()}
        for g in self.guides.values():
            if g.flight_doubt > 0.0:
                g.flight_doubt = 0.0
                g.stale = True
        self.nodes, self.queue = {}, []
        root = self.root
        root.key, root.rounds, root.held, root.spent = self._key(root.state), 0, True, False
        self._ask(root)
        self.nodes[root.key] = root
        self._push(root)
        try:
            self.seek(self.tries + tries)
        finally:
            self.racing = False
            for k, g in self.guides.items():
                old = saved_doubt.get(k)
                if old is not None and g.flight_doubt != old:
                    g.flight_doubt = old
                    g.stale = True
        base = self.root.state.frame
        self.log(
            f'    race: {len(self.nodes)} states, nearest '
            f'{min(n.left for n in self.nodes.values()):.0f} left; best '
            f'{self.best.state.frame - base} (the way found: {goal.state.frame - base})'
        )
        for near in (200, 50):
            close = [n for n in self.nodes.values() if n.left < near]
            old = [n for n in way if n.left < near]
            if close and old:
                self.log(
                    f'    race: under {near} left, soonest at frame '
                    f'{min(n.state.frame for n in close) - base} '
                    f'(the way found: {min(n.state.frame for n in old) - base}), '
                    f'{len(close)} states, spent {sum(n.spent for n in close)}'
                )
        return self.best

    @staticmethod
    def _wait_fds(fds: list[int], timeout: float | None = None) -> list[int]:
        """Return readable file descriptors from fds.

        On macOS, both kqueue and poll can miss wakeups when a writer blocks on
        a single >8 KB write to a named FIFO (Sim.fork) after the reader has
        already entered kevent/poll. select() wakes immediately for fds < 1024;
        for larger fds fall back to poll() with a short bounded timeout so a
        missed wakeup is recovered within milliseconds.
        """
        if not fds:
            return []
        if max(fds) < 1024:
            readable, _, _ = select.select(fds, (), (), timeout)
            return list(readable)
        if hasattr(select, 'poll'):
            poller = select.poll()
            for fd in fds:
                poller.register(fd, select.POLLIN)
            step_ms = 10
            if timeout is None:
                while True:
                    events = poller.poll(step_ms)
                    if events:
                        return [fd for fd, _ in events]
            remaining_ms = max(0, int(timeout * 1000))
            while True:
                events = poller.poll(min(step_ms, remaining_ms))
                if events or remaining_ms <= 0:
                    return [fd for fd, _ in events]
                remaining_ms -= step_ms
        readable, _, _ = select.select(fds, (), (), timeout)
        return list(readable)

    def _record_crashed(self, node: Node, count: int = 1) -> None:
        if not self.racing:
            node.came['crashed'] = node.came.get('crashed', 0) + count

    def _check_stagnant(self) -> bool:
        """Detect an exhausted closed island (objective seek) or long distance plateau."""
        if self.racing or not self.nodes or not hasattr(self, '_stag_tries'):
            return False
        cur_nodes = len(self.nodes)
        best_left = min(n.left for n in self.nodes.values())
        if self.objective is not None:
            if self.tries >= 1800 and self.tries - self._stag_tries >= 900:
                prev_left = getattr(self, '_stag_best_left', math.inf)
                if cur_nodes - self._stag_nodes <= 6 and best_left >= prev_left - 5.0:
                    self._stagnant = True
                    return True
                self._stag_tries = self.tries
                self._stag_nodes = cur_nodes
                if best_left < prev_left:
                    self._stag_best_left = best_left
            elif self._stag_tries == 0 and self.tries >= 900:
                self._stag_tries = self.tries
                self._stag_nodes = cur_nodes
                self._stag_best_left = best_left
        plateau = getattr(self, 'plateau_tries', 0)
        if plateau > 0 and self.objective is None:
            gx, gy, gz = self.base.goal
            best_d = min(
                math.sqrt(
                    (n.state.at[0] - gx) ** 2
                    + (n.state.at[1] - gy) ** 2
                    + (n.state.at[2] - gz) ** 2
                )
                for n in self.nodes.values()
            )
            prev_left = getattr(self, '_stag_best_left', math.inf)
            growth = cur_nodes - getattr(self, '_stag_prev_nodes', cur_nodes)
            if best_d < self._stag_best_dist - 8.0 or best_left < prev_left - 25.0:
                if best_d < self._stag_best_dist - 8.0:
                    self._stag_best_dist = best_d
                if best_left < prev_left - 25.0:
                    self._stag_best_left = best_left
                self._stag_dist_tries = self.tries
                self._stag_flat_ticks = 0
            else:
                if growth <= 15:
                    self._stag_flat_ticks = getattr(self, '_stag_flat_ticks', 0) + 1
                else:
                    self._stag_flat_ticks = 0
                if (
                    self.tries - self._stag_dist_tries >= plateau
                    and best_d > 35.0
                    and self._stag_flat_ticks >= 2
                ):
                    self._stagnant = True
                    return True
            self._stag_prev_nodes = cur_nodes
        return False

    def _log_progress(self, next_log: int) -> int:
        if self.tries >= next_log and self.nodes:
            best = min(self.nodes.values(), key=lambda n: n.left)
            self.log(
                f'    {self.tries} tries, {len(self.nodes)} states, '
                f'nearest {best.left:.0f} left at ({best.state.at[0]:.0f}, '
                f'{best.state.at[1]:.0f}, {best.state.at[2]:.0f}) as {best.state.ball}'
            )
            self._check_stagnant()
            return self.tries + 1000
        return next_log

    def _next_attempt_command(
        self, attempt: Try, state: State, *,
        guide: Guide | None = None,
        restless: Collection[int] | None = None,
    ) -> str | None:
        """Advance an attempt's state machine; return next command to run or None if done."""
        alive = state.deaths == self.root.state.deaths
        arrived = (
            state.checkpoints > self.root.state.checkpoints
            or state.finished
        )
        if alive and not arrived and attempt.pending:
            cmd = attempt.pending.pop(0)
            attempt.commands.append(cmd)
            return cmd
        unsettled = not state.ball or self.becoming(state) != state.ball
        if not unsettled and not self.racing:
            is_supported = (
                self.supported(state.at) if guide is None else self.supported(state.at, guide)
            )
            if not is_supported and state.velocity[1] < -0.02:
                unsettled = True
            elif (
                is_supported
                and abs(state.velocity[1]) <= 0.15
                and isinstance(self.objective, LowerStack)
                and self.objective.reached(state)
            ):
                unsettled = False
            else:
                prev = attempt.last or attempt.parent.state
                unsettled = (
                    self._stirring(prev, state)
                    if restless is None
                    else self._stirring(prev, state, restless=restless)
                )
        attempt.last = state
        if alive and not arrived and unsettled and attempt.settles < SETTLES:
            attempt.settles += 1
            cmd = f'step {SETTLE} 0'
            attempt.commands.append(cmd)
            return cmd
        return None

    def stack_wedged(self) -> bool:
        """True when repeated distinct pushes cleared the crate yet a tilted stone stayed hung."""
        return (
            getattr(self, '_wedged_count', 0) >= 12
            and len(getattr(self, '_wedged_parents', ())) >= 4
        )

    def _root_doomed(self) -> bool:
        """True when the root is trapped on a fatal ledge with nearly all attempts dying."""
        if self.racing:
            return False
        if self.stack_wedged():
            return True
        if len(self.nodes) == 1 and self.root.rounds >= 8 and self.tries >= 64:
            came = self.root.came
            total = sum(came.values())
            if total >= 64 and came.get('lost', 0) + came.get('crashed', 0) == total:
                return True
        if self.tries >= 450 and len(self.nodes) <= 6 and self.root.left > 20.0:
            origin = getattr(self.root.state, 'at', None)
            if origin is None:
                return False
            total = lost = 0
            for node in self.nodes.values():
                at = getattr(node.state, 'at', None)
                if at is None or math.dist(at, origin) >= 8.0:
                    return False
                total += sum(node.came.values())
                lost += node.came.get('lost', 0) + node.came.get('crashed', 0)
            return total >= 450 and lost >= 0.85 * total
        if (
            self.objective is not None
            and self.tries >= 1600
            and len(self.nodes) <= 45
            and self.root.left > 20.0
        ):
            origin = getattr(self.root.state, 'at', None)
            app = getattr(self.objective, 'approach', None)
            if (
                origin is not None
                and (app is None or math.dist(origin, app) >= 12.0)
                and not any(
                    math.dist(origin, self.guide.ways.place(ln)) < 14.0
                    for ln in (getattr(self.guide.ways, 'lifts', None) or ())
                )
            ):
                best = min(node.left for node in self.nodes.values())
                if best >= max(self.root.left, 1000.0) and all(
                    getattr(node.state, 'at', None) is not None
                    and math.dist(node.state.at, origin) < 12.0
                    for node in self.nodes.values()
                ):
                    return True
        return False

    def _commit_slot(self, slot: _ParentSlot) -> Node | None:
        """Commit one completed parent slot in deterministic attempt order, freeing discarded sims."""
        reached: Node | None = None
        discarded: list[Sim] = []
        ordered = sorted(slot.finished, key=lambda a: a.order)
        slot.finished.clear()
        processed = 0
        try:
            for attempt in ordered:
                child = self._end(attempt, discard=discarded)
                processed += 1
                if child is not None:
                    self._push(child)
                    if child.done and (
                        reached is None or child.state.frame < reached.state.frame
                    ):
                        reached = child
                    elif (
                        reached is None
                        and self.seed == 1
                        and self.objective is None
                        and not self.racing
                        and getattr(self, '_drive_triggers', DRIVE_FIRST_MAX_TRIGGERS)
                        < DRIVE_FIRST_MAX_TRIGGERS
                        and child.sim is not None
                        and child.state.ball
                        and child.left <= getattr(self, '_drive_best_left', -math.inf) - DRIVE_FIRST_ADVANCE
                        and self.supported(child.state.at, child.guide)
                    ):
                        drove = self.drive_first(self.tries + 320, max_rounds=24, start=child)
                        if drove is not None:
                            reached = drove
        finally:
            if processed < len(ordered):
                discarded.extend(a.sim for a in ordered[processed:])
            if discarded:
                _close_sims(discarded, defer=True)
        if slot.node.held and not slot.node.spent:
            self._push(slot.node)
        return reached

    def _seek_pipelined(self, tries: int) -> Node | None:
        """Deterministic head-of-line sliding-window parallel search.

        Maintains up to self.turn parent expansions concurrently in flight on the
        simulation pool, eliminating wave-end straggler stalls while committing
        parent slots strictly in FIFO issue order and refilling immediately after
        each head commit so results are identical across worker counts and
        completion orders.
        """
        ppool = _parallel_pool(self.root_sim)
        assert ppool is not None
        window = max(1, self.turn)
        in_flight: deque[_ParentSlot] = deque()
        pool_active: dict[Sim, tuple[_ParentSlot, Try]] = {}
        current: Try | None = None
        next_log = self.tries + 1000

        def launch_next() -> None:
            for _ in range(4):
                skipped: list[Node] = []
                try:
                    while len(in_flight) < window and self.queue and self.tries < tries:
                        taken = self._take(limit=1)
                        if not taken:
                            break
                        node = taken[0]
                        options = self.options(node)
                        node.rounds += 1
                        if not options:
                            node.spent = self.racing
                            if node.held and not node.spent:
                                skipped.append(node)
                            continue
                        try:
                            sim = self.sim_of(node)
                        except (RuntimeError, OSError):
                            if node is self.root:
                                raise
                            if node.sim is not None:
                                node.sim.close()
                                node.sim = None
                            self._record_crashed(node)
                            if node.held and not node.spent:
                                skipped.append(node)
                            continue
                        valid = [opt for opt in options if opt[1]]
                        if not valid:
                            if node.held and not node.spent:
                                skipped.append(node)
                            continue
                        try:
                            children = sim.fork_and_submit_many(
                                [given[0] for _, given, _, _, _ in valid]
                            )
                        except (RuntimeError, OSError):
                            self._record_crashed(node, len(valid))
                            if node.held and not node.spent:
                                skipped.append(node)
                            continue
                        slot = _ParentSlot(
                            node=node,
                            pending_count=len(valid),
                            finished=[],
                            restless=frozenset(getattr(self, 'restless', None) or ()),
                        )
                        for order_idx, ((label, given, way, family, ahead), copy) in enumerate(
                            zip(valid, children), 1
                        ):
                            self.tries += 1
                            pool_active[copy] = (
                                slot,
                                Try(
                                    node, label, [given[0]], copy, way=way, family=family,
                                    ahead=ahead, pending=list(given[1:]), order=order_idx,
                                ),
                            )
                        for guide in self.guides.values():
                            guide.tries = self.tries
                        in_flight.append(slot)
                finally:
                    for node in skipped:
                        self._push(node)
                if in_flight or not skipped:
                    break

        try:
            launch_next()
            while in_flight:
                while in_flight and in_flight[0].pending_count == 0:
                    reached = self._commit_slot(in_flight.popleft())
                    if reached is not None:
                        return reached
                    if self._root_doomed():
                        return None
                    self._let_go()
                    next_log = self._log_progress(next_log)
                    if getattr(self, '_stagnant', False):
                        return None
                    # Refill the fixed window after committing this single head slot,
                    # before checking the next slot, preserving strict FIFO determinism.
                    launch_next()
                if not in_flight:
                    break
                done = ppool.wait_sims(list(pool_active))
                followups: list[tuple[_ParentSlot, Try, str]] = []
                to_close: list[Sim] = []
                fatal_err: BaseException | None = None
                for sim_done, err in done:
                    slot, attempt = pool_active.pop(sim_done)
                    current = attempt
                    if err is not None:
                        to_close.append(attempt.sim)
                        slot.pending_count -= 1
                        current = None
                        if ppool.broken or (isinstance(err, ValueError) and not _lost_try(err)):
                            if fatal_err is None:
                                fatal_err = err
                        else:
                            self._record_crashed(attempt.parent)
                        continue
                    if fatal_err is not None:
                        to_close.append(attempt.sim)
                        slot.pending_count -= 1
                        current = None
                        continue
                    state = attempt.sim.receive()
                    cmd = self._next_attempt_command(
                        attempt, state,
                        guide=attempt.parent.guide, restless=slot.restless,
                    )
                    if cmd is not None:
                        followups.append((slot, attempt, cmd))
                        current = None
                        continue
                    slot.finished.append(attempt)
                    slot.pending_count -= 1
                    current = None
                if to_close:
                    try:
                        ppool.close_many(to_close, defer=True)
                    except Exception:
                        if fatal_err is None:
                            raise
                if fatal_err is not None:
                    for slot, attempt, _ in followups:
                        pool_active[attempt.sim] = (slot, attempt)
                    raise fatal_err
                if followups:
                    try:
                        ppool.submit_sims([(a.sim, cmd) for _, a, cmd in followups])
                    except (RuntimeError, OSError):
                        ppool.close_many([a.sim for _, a, _ in followups])
                        for slot, a, _ in followups:
                            slot.pending_count -= 1
                            self._record_crashed(a.parent)
                    except BaseException:
                        for slot, a, _ in followups:
                            pool_active[a.sim] = (slot, a)
                        raise
                    else:
                        for slot, a, _ in followups:
                            pool_active[a.sim] = (slot, a)
        finally:
            leftover = list(pool_active)
            for slot in in_flight:
                for attempt in slot.finished:
                    leftover.append(attempt.sim)
            if current is not None:
                leftover.append(current.sim)
            if leftover:
                try:
                    _close_sims(leftover, defer=True)
                except Exception:
                    pass
            _flush_pool_releases(self.root_sim)
        return None

    def drive_first(
        self, budget: int, max_rounds: int = 36, *, start: Node | None = None,
    ) -> Node | None:
        """Greedy parallel long-horizon rollout along the guide, seeding grounded milestones.

        Dispatches up to 16 diverse pace/mode rollouts in one pool batch per round. Returns
        immediately on arrival; otherwise leaves all grounded milestone nodes in the queue so
        tree search starts right at the first genuine obstacle.
        """
        self._drove_first = True
        ppool = _parallel_pool(self.root_sim)
        if ppool is None or self.objective is not None or self.racing:
            return None
        cur = self.root if start is None else start
        if start is not None:
            self._drive_triggers = getattr(self, '_drive_triggers', 0) + 1
        if cur.left < getattr(self, '_drive_best_left', math.inf):
            self._drive_best_left = cur.left
        base_deaths = self.root.state.deaths
        for _ in range(max_rounds):
            if budget - self.tries < 4 or cur.sim is None:
                break
            st = cur.state
            if self._arrived(st):
                return cur
            if not st.ball:
                break
            guide = cur.guide
            self.guide = guide
            cur_rem = cur.left
            if not math.isfinite(cur_rem):
                break
            cands: list[str] = []
            seen: set[str] = set()
            for dist, kw in DRIVE_FIRST_SPECS:
                made = self.guided(st, dist, **kw)
                if made is None:
                    continue
                cmd = made[0]
                if cmd not in seen:
                    seen.add(cmd)
                    cands.append(cmd)
                    if len(cands) >= min(16, budget - self.tries):
                        break
            if not cands:
                break
            try:
                results = ppool.probe_commands_many([(cur.sim, [c]) for c in cands], bodies=False)
            except (JobFailed, RuntimeError, OSError, ValueError):
                break
            self.tries += len(cands)
            winner_cmd: str | None = None
            winner_arrived = False
            best_score: tuple[float, int, int] | None = None
            for idx, (cmd, rst) in enumerate(zip(cands, results)):
                if rst is None or rst.deaths > base_deaths:
                    continue
                if self._arrived(rst):
                    winner_cmd = cmd
                    winner_arrived = True
                    break
                if rst.ball:
                    if rst.velocity[1] < -0.35 or not self.supported(rst.at, guide):
                        continue
                    ball_kind = self.becoming(rst)
                else:
                    ball_kind = self.becoming(rst)
                    if not ball_kind:
                        continue
                rem = guide.remaining(rst.at, ball_kind)
                if rem < cur_rem - 6.0:
                    score = (rem, rst.frame, idx)
                    if best_score is None or score < best_score:
                        best_score = score
                        winner_cmd = cmd
            if winner_cmd is None:
                break
            child = cur.sim.fork()
            keep_child = False
            try:
                cmds = [winner_cmd]
                nst = child.run(winner_cmd)
                if nst.deaths > base_deaths:
                    break
                if not nst.ball and not self._arrived(nst):
                    for _ in range(8):
                        if nst.ball or nst.deaths > base_deaths or self._arrived(nst):
                            break
                        cmds.append('step 30 0')
                        nst = child.run('step 30 0')
                if nst.deaths > base_deaths or (not nst.ball and not self._arrived(nst)):
                    break
                new_node = self._node(cur, 'drive', cmds, nst, child)
                if winner_arrived or self._arrived(nst):
                    new_node.done = True
                    self.nodes[new_node.key] = new_node
                    keep_child = True
                    return new_node
                if new_node.left >= cur_rem - 6.0:
                    break
                old = self.nodes.get(new_node.key)
                if old is not None and old.state.frame <= new_node.state.frame:
                    break
                if old is not None and old.sim is not None and old.sim is not self.root_sim:
                    old.sim.close()
                    old.sim = None
                self.nodes[new_node.key] = new_node
                self._push(new_node)
                if new_node.left < getattr(self, '_drive_best_left', math.inf):
                    self._drive_best_left = new_node.left
                keep_child = True
                cur = new_node
            finally:
                if not keep_child:
                    child.close()
        self.guide = self.base
        self._let_go()
        return None

    def seek(
        self, tries: int = 20000, *,
        on_round: Callable[[list[tuple[Try, Node | None]], Collection[Node]], None] | None = None,
    ) -> Node | None:
        """Search to the goal or budget. An observer may inspect the completed merge each round."""
        if (
            not getattr(self, '_drove_first', True)
            and self.seed == 1
            and self.objective is None
            and not self.racing
            and on_round is None
            and tries - self.tries >= 32
            and _parallel_pool(self.root_sim) is not None
        ):
            drove = self.drive_first(tries)
            if drove is not None:
                return drove
        if self.pipeline and on_round is None and _parallel_pool(self.root_sim) is not None:
            return self._seek_pipelined(tries)
        next_log = self.tries + 1000
        while self.queue and self.tries < tries:
            taken = self._take()
            if not taken:
                break
            active: dict[int, Try] = {}
            sync_active: list[Try] = []
            pool_active: dict[Sim, Try] = {}
            ready: list[Try] = []
            finished: list[Try] = []
            current: Try | None = None
            completed_round = False
            next_order = 0

            def register(attempt: Try) -> None:
                fd = getattr(attempt.sim, 'response_fd', None)
                if fd is None:
                    sync_active.append(attempt)
                else:
                    active[fd] = attempt

            try:
                for node in taken:
                    options = self.options(node)
                    node.rounds += 1
                    if not options:
                        node.spent = self.racing
                        continue
                    try:
                        sim = self.sim_of(node)
                    except (RuntimeError, OSError):
                        if node is self.root:
                            raise
                        if node.sim is not None:
                            node.sim.close()
                            node.sim = None
                        if not self.racing:
                            node.came['crashed'] = node.came.get('crashed', 0) + 1
                        continue
                    valid = [opt for opt in options if opt[1]]
                    if not valid:
                        continue
                    ppool = _parallel_pool(sim)
                    children = None
                    if isinstance(sim, PoolSim):
                        first = [given[0] for _, given, _, _, _ in valid]
                        try:
                            children = (
                                sim.fork_and_submit_many(first) if ppool is not None
                                else sim.try_fork_tree(first)
                            )
                        except (RuntimeError, OSError):
                            self._record_crashed(node, len(valid))
                            continue
                    if children is not None:
                        for (label, given, way, family, ahead), copy in zip(valid, children):
                            next_order += 1
                            self.tries += 1
                            attempt = Try(
                                node, label, [given[0]], copy, way=way, family=family,
                                ahead=ahead, pending=list(given[1:]), order=next_order,
                            )
                            if ppool is not None:
                                pool_active[copy] = attempt
                            else:
                                register(attempt)
                        continue
                    for label, given, way, family, ahead in valid:
                        copy = None
                        try:
                            copy = sim.fork()
                            copy.send(given[0])
                        except (RuntimeError, OSError):
                            if copy is not None:
                                copy.close()
                            if not self.racing:
                                node.came['crashed'] = node.came.get('crashed', 0) + 1
                            continue
                        except BaseException:
                            if copy is not None:
                                try:
                                    copy.close()
                                except Exception:
                                    pass
                            raise
                        next_order += 1
                        self.tries += 1
                        register(Try(
                            node, label, [given[0]], copy, way=way, family=family,
                            ahead=ahead, pending=list(given[1:]), order=next_order,
                        ))
                for guide in self.guides.values():
                    guide.tries = self.tries
                while active or sync_active or pool_active:
                    if pool_active:
                        ppool = next(iter(pool_active)).pool
                        done = ppool.wait_sims(list(pool_active))
                        followups: list[tuple[Try, str]] = []
                        to_close: list[Sim] = []
                        fatal_err: BaseException | None = None
                        for sim_done, err in done:
                            attempt = pool_active.pop(sim_done)
                            current = attempt
                            if err is not None:
                                to_close.append(attempt.sim)
                                current = None
                                if ppool.broken or (isinstance(err, ValueError) and not _lost_try(err)):
                                    if fatal_err is None:
                                        fatal_err = err
                                else:
                                    self._record_crashed(attempt.parent)
                                continue
                            if fatal_err is not None:
                                to_close.append(attempt.sim)
                                current = None
                                continue
                            state = attempt.sim.receive()
                            self.guide = attempt.parent.guide
                            cmd = self._next_attempt_command(attempt, state)
                            if cmd is not None:
                                followups.append((attempt, cmd))
                                current = None
                                continue
                            finished.append(attempt)
                            current = None
                        if to_close:
                            try:
                                ppool.close_many(to_close)
                            except Exception:
                                if fatal_err is None:
                                    raise
                        if fatal_err is not None:
                            for a, _ in followups:
                                pool_active[a.sim] = a
                            raise fatal_err
                        if followups:
                            try:
                                ppool.submit_sims([(a.sim, cmd) for a, cmd in followups])
                            except (RuntimeError, OSError):
                                ppool.close_many([a.sim for a, _ in followups])
                                for a, _ in followups:
                                    self._record_crashed(a.parent)
                            except BaseException:
                                for a, _ in followups:
                                    pool_active[a.sim] = a
                                raise
                            else:
                                for a, _ in followups:
                                    pool_active[a.sim] = a
                        continue
                    if sync_active:
                        ready.extend(sync_active)
                        sync_active.clear()
                    elif active:
                        fds = self._wait_fds(list(active))
                        ready.extend(sorted(
                            (active.pop(fd) for fd in fds if fd in active),
                            key=lambda a: a.order,
                        ))
                    while ready:
                        attempt = ready.pop(0)
                        current = attempt
                        try:
                            state = attempt.sim.receive()
                        except (RuntimeError, OSError):
                            attempt.sim.close()
                            current = None
                            self._record_crashed(attempt.parent)
                            continue
                        self.guide = attempt.parent.guide
                        cmd = self._next_attempt_command(attempt, state)
                        if cmd is not None:
                            try:
                                attempt.sim.send(cmd)
                            except (RuntimeError, OSError):
                                attempt.sim.close()
                                current = None
                                self._record_crashed(attempt.parent)
                                continue
                            register(attempt)
                            current = None
                            continue
                        finished.append(attempt)
                        current = None
                completed_round = True
            finally:
                leftover = [*active.values(), *sync_active, *ready, *pool_active.values()]
                if current is not None:
                    leftover.append(current)
                if not completed_round:
                    leftover.extend(finished)
                if leftover:
                    try:
                        _close_sims([attempt.sim for attempt in leftover])
                    except Exception:
                        pass

            reached: Node | None = None
            decisions = [] if on_round is not None else None
            discarded: list[Sim] = []
            ordered = sorted(finished, key=lambda a: a.order)
            processed = 0
            try:
                for attempt in ordered:
                    node = self._end(attempt, discard=discarded)
                    processed += 1
                    if decisions is not None:
                        decisions.append((attempt, node))
                    if node is not None:
                        self._push(node)
                        if node.done and (
                            reached is None or node.state.frame < reached.state.frame
                        ):
                            reached = node
            finally:
                if processed < len(ordered):
                    discarded.extend(a.sim for a in ordered[processed:])
                if discarded:
                    _close_sims(discarded)
            for node in taken:
                if node.held and not node.spent:
                    self._push(node)
            if decisions is not None and on_round is not None:
                on_round(decisions, self.nodes.values())
            if reached is not None:
                return reached
            if self._root_doomed():
                return None
            self._let_go()
            next_log = self._log_progress(next_log)
            if getattr(self, '_stagnant', False):
                return None
        return None

    # a way found, made better

    def _arrived(self, state: State) -> bool:
        if self.objective is not None and self.objective.reached(state):
            return True
        if state.finished:
            allowed = self.base.goal_balls if self.objective is None else None
            return allowed is None or not state.ball or state.ball in allowed
        if state.checkpoints > self.root.state.checkpoints:
            allowed = self.base.goal_balls if self.objective is None else None
            return allowed is None or not state.ball or state.ball in allowed
        return False

    def _shorten_guided_modes(
        self,
        state: State,
        cells: float,
        full_way: list[Point3],
        full_conds: list[Flight | Lift | None],
        full_cum: list[float],
    ) -> list[tuple[str, str]]:
        """Build shorten's (go, rush, cut, pace) commands from precomputed guide steps."""
        k_end = min(len(full_conds), bisect_left(full_cum, cells + TAIL))
        if k_end <= 0:
            return []
        on = (state.at[0], state.at[1] - BALL_UP, state.at[2])
        gone, cut = 0.0, 0
        air_frames = 0.0
        flight = None
        way_end = 1
        for n in range(1, k_end + 1):
            cond = full_conds[n - 1]
            if isinstance(cond, Lift):
                if gone < cells:
                    pts_base = simplify([on] + full_way[:n])[1:]
                    landing = full_way[n]
                    distance = full_cum[n]
                    frames = int(distance / SLOWEST) + SPARE + LIFT_WAIT
                    out: list[tuple[str, str]] = []
                    for rush, tag in ((False, 'go'), (True, 'rush'), (True, 'cut'), (False, 'pace')):
                        clearance = LIFT_CLEARANCE[2 if rush else 1]
                        height = min(cond.ceiling, cond.height + clearance)
                        pts = [
                            *pts_base,
                            SteerPoint(cond.x, cond.z, height),
                            SteerPoint(
                                landing[0], landing[2], hold=-1 if rush else 0, precision=False,
                            ),
                        ]
                        out.append((tag, f'steer {frames} 0 {format_points(pts)}'))
                    return out
                break
            if gone < cells:
                if isinstance(cond, Flight):
                    if cond.air_frames > air_frames:
                        air_frames = cond.air_frames
                    if flight is None and (
                        cond.speed >= EASY or cond.air_frames >= LONG_AIR_FRAMES
                    ):
                        flight = n, cond
                gone = full_cum[n]
                cut = n
            way_end = n + 1
        if cut == 0:
            return []
        seg_way = full_way[:way_end]
        goal_pt = self.guide.goal
        add_goal = (
            way_end == k_end + 1
            and (gone < cells or way_end - 1 == cut or math.dist(seg_way[-1], goal_pt) < 3.0)
        )
        at_end = (cut == way_end - 1)
        frames = max(int(gone / SLOWEST), int(math.ceil(air_frames))) + SPARE

        # Compute plain straight (tight=False) once, shared across go, rush, and pace.
        pts_plain = simplify([on] + self.straight(on, seg_way[1 : cut + 1], tight=False))[1:]
        ahead_plain = simplify(
            [seg_way[cut]] + self.straight(seg_way[cut], seg_way[cut + 1 :], tight=False)
        )[1:]
        if flight is not None:
            pts_go = self._flight_points(on, seg_way, flight[0], cut, state.velocity, flight[1])
        else:
            pts_go = pts_plain

        def finish_cmd(
            pts: list[SteerPoint], ahead: list[SteerPoint], *, rush: bool, pace: float,
        ) -> str:
            if add_goal:
                goal_sp = SteerPoint(goal_pt[0], goal_pt[2])
                if at_end:
                    pts = [*pts, goal_sp]
                    ahead = []
                else:
                    ahead = [*ahead, goal_sp]
            if len(ahead) > 255:
                ahead = ahead[:255]
            all_pts = [*pts, *ahead]
            if rush:
                all_pts = [
                    SteerPoint(p.x, p.z, p.y, -1, p.wait, p.precision, p.push)
                    for p in all_pts
                ]
            capped_frames = min(10000, frames)
            paced = f'pace={pace:g} ' if pace != 1.0 else ''
            guard = self._early_stop_prefix(state.at[1], seg_way, capped_frames, all_pts)
            return f'steer {capped_frames} {len(ahead)} {paced}{guard}{format_points(all_pts)}'

        # go and pace share exact points and formatting except for 'pace=1.55 '.
        if add_goal:
            goal_sp = SteerPoint(goal_pt[0], goal_pt[2])
            if at_end:
                go_ahead = []
                go_all = [*pts_go, goal_sp]
            else:
                go_ahead = [*ahead_plain, goal_sp][:255]
                go_all = [*pts_go, *go_ahead]
        else:
            go_ahead = ahead_plain[:255]
            go_all = [*pts_go, *go_ahead]
        go_ahead_len = len(go_ahead)
        capped_frames = min(10000, frames)
        go_guard = self._early_stop_prefix(state.at[1], seg_way, capped_frames, go_all)
        go_fmt = format_points(go_all)
        go_cmd = f'steer {capped_frames} {go_ahead_len} {go_guard}{go_fmt}'
        pace_cmd = f'steer {capped_frames} {go_ahead_len} pace=1.55 {go_guard}{go_fmt}'
        rush_cmd = finish_cmd(pts_plain, ahead_plain, rush=True, pace=1.0)

        # cut uses tight=True.
        pts_tight = simplify([on] + self.straight(on, seg_way[1 : cut + 1], tight=True))[1:]
        ahead_tight = simplify(
            [seg_way[cut]] + self.straight(seg_way[cut], seg_way[cut + 1 :], tight=True)
        )[1:]
        cut_cmd = finish_cmd(pts_tight, ahead_tight, rush=True, pace=1.0)
        return [('go', go_cmd), ('rush', rush_cmd), ('cut', cut_cmd), ('pace', pace_cmd)]

    def shorten(self, goal: Node, passes: int = 3) -> Node:
        """A quicker way to the goal than the one found, if trying finds one:
        from each state on the way, the guide's way to a state a few steps
        on is run in one go, plainly and flat out, and the rest of the way
        played after it; the change that saves most frames is kept, and the
        whole tried again, up to passes times.  The node returned has its
        game waiting at the goal."""
        steps, node = [], goal
        while node.parent is not None:
            steps.insert(0, Step(node.label, node.commands))
            node = node.parent
        best = goal.state.frame
        fast_guided = (type(self).guided is Seeker.guided and 'guided' not in self.__dict__)
        for _ in range(passes):
            # the way played once more, a copy of the game kept at each state
            sims = [self.root_sim.fork()]
            try:
                for step in steps[:-1]:
                    sim = sims[-1].fork()
                    sims.append(sim)
                    if isinstance(sim, PoolSim) and len(step.commands) > 1:
                        sim.run_many(step.commands)
                    else:
                        for command in step.commands:
                            sim.run(command)
                found = []  # frame, first step replaced, steps
                tried = []
                seen_tried: set[tuple[int, int, str]] = set()
                for i, sim in enumerate(sims):
                    state = sim.state
                    self.guide = self.guides.get(self.lies(self.moved(state)), self.base)
                    if fast_guided:
                        steps_400 = self.guide.steps(state.at, state.ball, 400.0)
                        if not steps_400:
                            continue
                        place = self.guide.place
                        way = [place(steps_400[0][0])]
                        along = [0.0]
                        for step_s in steps_400:
                            pt = place(step_s[1])
                            along.append(along[-1] + math.dist(way[-1], pt))
                            way.append(pt)
                    else:
                        way = self.guide.ahead(state.at, state.ball, 400.0)
                        along = [0.0]
                        for a, b in zip(way, way[1:]):
                            along.append(along[-1] + math.dist(a, b))
                    if len(way) < 2:
                        continue
                    targets: list[tuple[int, float]] = []
                    for skip in SKIPS:
                        j = i + skip
                        if j > len(steps):
                            break
                        if j == len(steps):
                            cells = along[-1] + 1.0
                        else:
                            to = sims[j].state.at
                            tx, tz = to[0], to[2]
                            near = min(
                                range(len(way)),
                                key=lambda n: math.hypot(way[n][0] - tx, way[n][2] - tz),
                            )
                            if math.hypot(way[near][0] - tx, way[near][2] - tz) > OFF_WAY:
                                continue
                            cells = along[near]
                        if cells >= 2.0:
                            targets.append((j, cells))
                    if not targets:
                        continue
                    if fast_guided:
                        max_need = max(c for _, c in targets) + TAIL
                        if max_need <= along[-1]:
                            steps_ext = steps_400
                            full_way = way
                            full_cum = along
                        else:
                            steps_ext = self.guide.steps(state.at, state.ball, max_need)
                            if not steps_ext:
                                continue
                            place = self.guide.place
                            full_way = [place(steps_ext[0][0])]
                            full_cum = [0.0]
                            for step_s in steps_ext:
                                pt = place(step_s[1])
                                full_cum.append(full_cum[-1] + math.dist(full_way[-1], pt))
                                full_way.append(pt)
                        cond_fn = self.guide.condition
                        full_conds = [cond_fn(s) for s in steps_ext]
                        for j, cells in targets:
                            for tag, cmd in self._shorten_guided_modes(
                                state, cells, full_way, full_conds, full_cum,
                            ):
                                dedup = (i, j, cmd)
                                if dedup in seen_tried:
                                    continue
                                seen_tried.add(dedup)
                                label = f'{tag} {cells:.0f}'
                                tried.append((i, j, [Step(label, (cmd,))] + steps[j:]))
                    else:
                        for j, cells in targets:
                            for rush, tight, pace, tag in (
                                (False, False, 1.0, 'go'),
                                (True, False, 1.0, 'rush'),
                                (True, True, 1.0, 'cut'),
                                (False, False, 1.55, 'pace'),
                            ):
                                made = self.guided(state, cells, rush=rush, tight=tight, pace=pace)
                                if made:
                                    dedup = (i, j, made[0])
                                    if dedup in seen_tried:
                                        continue
                                    seen_tried.add(dedup)
                                    label = f'{tag} {cells:.0f}'
                                    tried.append((i, j, [Step(label, (made[0],))] + steps[j:]))
                chunk_size = (
                    max(self.at_once, 256) if isinstance(sims[0], PoolSim) else self.at_once
                )
                for first in range(0, len(tried), chunk_size):
                    chunk = tried[first : first + chunk_size]
                    group = []
                    going = []
                    try:
                        if isinstance(sims[0], PoolSim):
                            pool = sims[0].pool
                            root_deaths = self.root.state.deaths
                            need_bodies = self.objective is not None
                            states = pool.probe_commands_many(
                                [(sims[i], [rest[0].commands[0]]) for i, _, rest in chunk],
                                bodies=need_bodies,
                            )
                            going_specs: list[tuple[int, int, list[Step]]] = []
                            for (i, j, rest), state in zip(chunk, states):
                                alive = state.deaths == root_deaths
                                if alive and self._arrived(state):
                                    if state.frame < best - BETTER:
                                        found.append((state.frame, i, rest[:1]))
                                elif alive and j < len(steps):
                                    was = sims[j].state
                                    if (
                                        state.ball == was.ball
                                        and state.frame < was.frame - BETTER
                                        and math.dist(state.at, was.at) < SAME_PLACE
                                    ):
                                        going_specs.append((i, j, rest))
                            if going_specs:
                                tail_reqs = [
                                    (sims[i], [c for s in rest for c in s.commands])
                                    for i, _, rest in going_specs
                                ]
                                tail_states = pool.probe_commands_many(
                                    tail_reqs, bodies=need_bodies,
                                )
                                verify_specs = [
                                    (i, rest)
                                    for (i, _, rest), st in zip(going_specs, tail_states)
                                    if self._arrived(st)
                                ]
                                if verify_specs:
                                    by_parent: dict[int, list[tuple[list[Step], list[str]]]] = {}
                                    for i, rest in verify_specs:
                                        cmds = [c for s in rest for c in s.commands]
                                        if cmds:
                                            by_parent.setdefault(i, []).append((rest, cmds))
                                    plays: list[tuple[Sim, list[Step]]] = []
                                    play_meta: list[tuple[int, list[Step]]] = []
                                    try:
                                        for i, items in by_parent.items():
                                            if pool.workers > 1:
                                                copies = sims[i].fork_and_submit_many(
                                                    [cmds[0] for _, cmds in items],
                                                    bodies=need_bodies,
                                                )
                                                for copy, (rest, cmds) in zip(copies, items):
                                                    copy.queued.extend(cmds[1:])
                                                    plays.append((copy, rest))
                                                    play_meta.append((i, rest))
                                            else:
                                                for rest, cmds in items:
                                                    copy = sims[i].fork()
                                                    plays.append((copy, rest))
                                                    play_meta.append((i, rest))
                                                    for cmd in cmds:
                                                        copy.send(cmd)
                                    except BaseException:
                                        _close_sims([copy for copy, _ in plays])
                                        raise
                                    results = self._read_many(plays, bodies=need_bodies)
                                    for (i, rest), came in zip(play_meta, results):
                                        if came and came[0] < best - BETTER:
                                            found.append((came[0], i, rest[: came[1]]))
                            continue
                        for i, j, rest in chunk:
                            copy = sims[i].fork()
                            group.append((i, j, rest, copy))
                        for _, _, rest, copy in group:
                            copy.send(rest[0].commands[0])
                        while group:
                            i, j, rest, copy = group.pop(0)
                            # the stretch alone first: only one that ends where the way was,
                            # sooner (or at the goal), has the rest of the way played after it
                            try:
                                state = copy.receive()
                            except BaseException:
                                try:
                                    copy.close()
                                except Exception:
                                    pass
                                raise
                            alive = state.deaths == self.root.state.deaths
                            if alive and self._arrived(state):
                                if state.frame < best - BETTER:
                                    found.append((state.frame, i, rest[:1]))
                            elif alive and j < len(steps):
                                was = sims[j].state
                                if (
                                    state.ball == was.ball
                                    and state.frame < was.frame - BETTER
                                    and math.dist(state.at, was.at) < SAME_PLACE
                                ):
                                    going.append((i, rest, copy))
                                    for step in rest[1:]:
                                        for command in step.commands:
                                            copy.send(command)
                                    continue
                            copy.close()
                        results = self._read_many([(copy, rest[1:]) for _, rest, copy in going])
                        for (i, rest, _), came in zip(going, results):
                            if came and came[0] < best - BETTER:
                                found.append((came[0], i, rest[: came[1] + 1]))
                        going.clear()
                    finally:
                        leftover_sims = [
                            *[copy for _, _, _, copy in group],
                            *[copy for _, _, copy in going],
                        ]
                        if leftover_sims:
                            try:
                                _close_sims(leftover_sims)
                            except Exception:
                                pass
                self.tries += len(tried)
            finally:
                try:
                    _close_sims(sims)
                except Exception:
                    pass
            if not found:
                break
            best, i, rest = min(found, key=lambda f: f[0])
            steps = steps[:i] + rest
        # the way as nodes, its game left waiting at the goal
        node, sim = self.root, self.root_sim.fork()
        try:
            for step in steps:
                for command in step.commands:
                    sim.run(command)
                node = self._node(node, step.label, step.commands, sim.state, None)
                if self._arrived(sim.state):
                    break
        except BaseException:
            try:
                sim.close()
            except Exception:
                pass
            raise
        if node.sim is not None and node.sim is not sim and node.sim is not self.root_sim:
            node.sim.close()
        node.sim, node.done = sim, True
        return node

    def _read(self, sim: Sim, steps: list[Step]) -> tuple[int, int] | None:
        """What the steps already sent to a game come to: the frame the goal
        is reached at and how many of the steps that took, or None if the
        ball is lost first or never arrives."""
        found = None
        for n, step in enumerate(steps):
            for _ in step.commands:
                state = sim.receive()
                if found is None and state.deaths > self.root.state.deaths:
                    found = False
                if found is None and self._arrived(state):
                    found = (state.frame, n + 1)
        return found or None

    def _read_many(
        self, plays: list[tuple[Sim, list[Step]]], *, bodies: bool = True,
    ) -> list[tuple[int, int] | None]:
        """Read several independent pipelined plays concurrently and close every sim."""
        queues = [
            [n + 1 for n, step in enumerate(steps) for _ in step.commands]
            for _, steps in plays
        ]
        found: list[tuple[int, int] | bool | None] = [None] * len(plays)
        cursor = [0] * len(plays)
        try:
            pending = [idx for idx, q in enumerate(queues) if q]
            ppool = _parallel_pool(plays[0][0]) if plays else None
            if ppool is not None and pending:
                active_pool = {plays[idx][0]: idx for idx in pending}
                while active_pool:
                    done = ppool.wait_sims(list(active_pool))
                    if not done:
                        raise RuntimeError('parallel pool play has no in-flight job')
                    next_submits: list[tuple[Sim, str]] = []
                    for sim, err in done:
                        idx = active_pool.pop(sim)
                        if err is not None:
                            raise err
                        step_num = queues[idx][cursor[idx]]
                        cursor[idx] += 1
                        # Consume buffered snapshot without triggering a single-item submit yet
                        # so all completed plays in this wakeup submit their next step in one batch.
                        reply = sim.replies.popleft()
                        sim.state = _state(reply)
                        state = sim.state
                        if found[idx] is None and state.deaths > self.root.state.deaths:
                            found[idx] = False
                        if found[idx] is None and self._arrived(state):
                            found[idx] = (state.frame, step_num)
                        if cursor[idx] < len(queues[idx]):
                            if sim.job is not None:
                                active_pool[sim] = idx
                            elif sim.queued:
                                next_submits.append((sim, sim.queued.popleft()))
                                active_pool[sim] = idx
                    if next_submits:
                        ppool.submit_sims(next_submits, bodies=bodies)
            else:
                while pending:
                    next_pending = []
                    for idx in pending:
                        sim = plays[idx][0]
                        step_num = queues[idx][cursor[idx]]
                        cursor[idx] += 1
                        state = sim.receive()
                        if found[idx] is None and state.deaths > self.root.state.deaths:
                            found[idx] = False
                        if found[idx] is None and self._arrived(state):
                            found[idx] = (state.frame, step_num)
                        if cursor[idx] < len(queues[idx]):
                            next_pending.append(idx)
                    pending = next_pending
        finally:
            _close_sims([sim for sim, _ in plays])
        return [item or None for item in found]

    def sure(self, goal: Node, times: int = 12) -> int:
        """How many of times the way still arrives when played a little off:
        with a frame or a few of waiting put in before some of its steps."""
        steps, node = [], goal
        while node.parent is not None:
            steps.insert(0, Step(node.label, node.commands))
            node = node.parent
        chance, plays = random.Random(self.seed), []
        try:
            offs = []
            for _ in range(times):
                off = list(steps)
                for at in sorted(
                    chance.sample(range(len(steps)), min(3, len(steps))), reverse=True
                ):
                    off.insert(at, Step('wait', (f'step {chance.randint(1, 3)} 0',)))
                offs.append(off)
            if isinstance(self.root_sim, PoolSim) and offs:
                cmd_lists = [[c for step in off for c in step.commands] for off in offs]
                if all(cmd_lists):
                    need_bodies = self.objective is not None
                    states = self.root_sim.pool.probe_commands_many(
                        [(self.root_sim, cmds) for cmds in cmd_lists],
                        bodies=need_bodies,
                    )
                    root_deaths = self.root.state.deaths
                    passed = 0
                    verify: list[list[Step]] = []
                    for st, off in zip(states, offs):
                        if st.deaths == root_deaths and self._arrived(st):
                            passed += 1
                        elif st.deaths != root_deaths and self._arrived(st):
                            verify.append(off)
                    if verify:
                        for off in verify:
                            cmds = [c for step in off for c in step.commands]
                            if self.root_sim.pool.workers > 1:
                                copy = self.root_sim.fork_and_submit_many(
                                    [cmds[0]], bodies=need_bodies,
                                )[0]
                                copy.queued.extend(cmds[1:])
                            else:
                                copy = self.root_sim.fork()
                                for cmd in cmds:
                                    copy.send(cmd)
                            plays.append((copy, off))
                        passed += sum(
                            result is not None
                            for result in self._read_many(plays, bodies=need_bodies)
                        )
                    return passed
            for off in offs:
                copy = self.root_sim.fork()
                plays.append((copy, off))
                for step in off:
                    for command in step.commands:
                        copy.send(command)
        except BaseException:
            try:
                _close_sims([copy for copy, _ in plays])
            except Exception:
                pass
            raise
        return sum(result is not None for result in self._read_many(plays))

    def close(self, keep: Node | None = None, *, keep_set: Collection[Node] = ()) -> None:
        """Ends every waiting game but keep's, keep_set's, and the root's."""
        protected = {self.root}
        if keep is not None:
            protected.add(keep)
        protected.update(keep_set)
        closing = []
        seen_sims: set[int] = set()
        arrivals = getattr(self, 'arrivals', ())
        for node in (*self.nodes.values(), *arrivals):
            if node.sim is not None and node not in protected:
                sid = id(node.sim)
                if sid not in seen_sims:
                    seen_sims.add(sid)
                    closing.append(node.sim)
                node.sim = None
        if not keep_set and hasattr(self, 'arrivals'):
            self.arrivals = [n for n in self.arrivals if n in protected]
        _close_sims(closing)


def commands(node: Node) -> list[str]:
    """The commands from the root to a node, in order."""
    found = []
    while node.parent is not None:
        found[:0] = node.commands
        node = node.parent
    return found


def labels(node: Node) -> list[str]:
    found = []
    while node.parent is not None:
        found.insert(0, node.label)
        node = node.parent
    return found
