"""A way of playing learnt by trying (PPO), with the guide to say which way.

The game is the same one the search plays, copied and stepped HOLD frames at
a time with one of nine ways to hold the arrow keys.  A Course is a level
with a guide to each sector's goal and copies of the game waiting along a
way already found: an episode starts from one of them, so the learner meets
every part of the level from the first hour, not only its start.

What the learner sees is rotated into the active camera's horizontal frame
(right, up, forward) so that observations stay aligned with the arrow-key
action space across camera turns: velocity, guide waypoints ahead, local
ground height around the ball, ball material, and nearby moving bodies.
Starts are sampled with failure-weighted prioritization plus a uniform floor,
demonstrations can be extracted from route.ctl for behavior-cloning warm
starts, and evaluate_policy() measures zero-rollback autonomous completion.
"""

from __future__ import annotations

import csv
import math
import multiprocessing
import random
from collections import Counter
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .guide import NOWHERE, Guide
from .sim import DOWN, LEFT, RIGHT, UP, Sim, State
from .terrain import Terrain

HOLD = 4  # frames keys are held for between choices
KEYS = (0, UP, DOWN, LEFT, RIGHT, UP | LEFT, UP | RIGHT, DOWN | LEFT, DOWN | RIGHT)
KEY_TO_INDEX = {mask: idx for idx, mask in enumerate(KEYS)}
RADIUS = 2.0
AROUND = 4  # cells each way the ground is seen, SPACE apart
SPACE = 2
SEEN = (6.0, 14.0, 30.0)  # how far along the guide's way the learner is shown it
EVERY = 150  # frames between the copies of the game kept along the way found
LONGEST = 400  # choices an episode may last
STUCK = 60  # choices without getting on that end it
DEEP = 3  # floors over one another that are told apart
BALLS = ('Wood', 'Stone', 'Paper')
THINGS = 4  # things that move the learner is shown, the nearest
THING_NEAR = 24.0  # units: further off than this, a thing is not shown
START_UNIFORM = 0.25  # uniform sampling floor in failure-weighted start sampling
SIZE = 3 + 3 * len(SEEN) + (2 * AROUND + 1) ** 2 + len(BALLS) + 4 * THINGS


def camera_basis(state: State) -> tuple[float, float, float, float]:
    """Unit horizontal camera basis (fx, fz, rx, rz); falls back to world +Z/+X."""
    cam = getattr(state, 'camera', None)
    if cam is not None and len(cam) == 4:
        fx, fz, rx, rz = (float(v) for v in cam)
        fl = math.hypot(fx, fz)
        rl = math.hypot(rx, rz)
        if fl > 1e-6 and rl > 1e-6:
            return fx / fl, fz / fl, rx / rl, rz / rl
    return 0.0, 1.0, 1.0, 0.0


def to_camera_local(
    dx: float, dy: float, dz: float, basis: tuple[float, float, float, float],
) -> tuple[float, float, float]:
    """Rotate a world-space vector into camera-local (right, up, forward)."""
    fx, fz, rx, rz = basis
    return dx * rx + dz * rz, dy, dx * fx + dz * fz


def normalize_key_mask(mask: int) -> int:
    """Cancel opposing arrow keys so any 4-bit mask maps into KEYS."""
    mask &= UP | DOWN | LEFT | RIGHT
    if (mask & (UP | DOWN)) == (UP | DOWN):
        mask &= ~(UP | DOWN)
    if (mask & (LEFT | RIGHT)) == (LEFT | RIGHT):
        mask &= ~(LEFT | RIGHT)
    return mask


def parse_steer_log(path: Path) -> dict[int, int]:
    """Read frame -> arrow-key bitmask from `nmo behavior run --steer-log` CSV."""
    masks: dict[int, int] = {}
    with path.open(encoding='utf-8', newline='') as stream:
        for row in csv.reader(stream):
            if not row or row[0] == 'frame':
                continue
            frame = int(row[0])
            up, down, left, right = int(row[6]), int(row[7]), int(row[8]), int(row[9])
            mask = (UP if up else 0) | (DOWN if down else 0) | (LEFT if left else 0) | (
                RIGHT if right else 0
            )
            masks[frame] = normalize_key_mask(mask)
    return masks


@dataclass(frozen=True)
class EvalResult:
    """Zero-rollback autonomous rollout summary from the level start."""

    episodes: int
    successes: int
    success_rate: float
    best_frame: int | None
    mean_checkpoints: float
    commands: list[str]


class Course:
    def __init__(
        self, start: Callable[..., Sim], commands: list[str], ground: Terrain,
        guides: list[Guide],
    ) -> None:
        """guides: one to each sector's goal, in order."""
        self.ground, self.guides = ground, guides
        cells = np.array(sorted(ground.layers))
        self.low = cells.min(axis=0) - AROUND * SPACE - 1
        size = cells.max(axis=0) - self.low + AROUND * SPACE + 2
        self.heights = np.full((size[0], size[1], DEEP), np.nan, np.float32)
        for (i, j), heights in ground.layers.items():
            row = self.heights[i - self.low[0], j - self.low[1]]
            row[: min(DEEP, len(heights))] = heights[:DEEP]
        self.offsets = np.arange(-AROUND, AROUND + 1, dtype=np.float64) * SPACE
        # the game played as the way found, a copy kept each EVERY frames: where episodes start
        sim = start()
        self.marks = sim.state.checkpoints  # checkpoints counted before the first sector
        self.first = sim.state.frame
        self.starts: list[Sim] = [sim.fork()]
        kept = sim.state.frame
        for command in commands:
            state = sim.run(command)
            if state.frame - kept >= EVERY and state.ball and not state.finished:
                self.starts.append(sim.fork())
                kept = state.frame
        self.frames = sim.state.frame - self.first  # the way's own, to beat
        sim.close()

    def close(self) -> None:
        for sim in self.starts:
            sim.close()

    def guide(self, state: State) -> Guide:
        return self.guides[min(len(self.guides) - 1, state.checkpoints - self.marks)]

    def left(self, state: State) -> float | None:
        """What the guide has left for a state; None where it cannot say (no
        ball, or off the ground it knows)."""
        if not state.ball:
            return None
        left = self.guide(state).remaining(state.at, state.ball)
        return left if left < NOWHERE else None

    def sees(self, state: State) -> np.ndarray:
        """What the learner is shown of a state, in camera-local (right, up, forward)."""
        at, out = state.at, np.empty(SIZE, np.float32)
        basis = camera_basis(state)
        fx, fz, rx, rz = basis
        vr, vy, vf = to_camera_local(*state.velocity, basis)
        out[0:3] = (vr / 0.5, vy / 0.5, vf / 0.5)
        n = 3
        way = self.guide(state).ahead(at, state.ball, SEEN[-1]) if state.ball else []
        gone, m = 0.0, 0
        for far in SEEN:
            while m + 1 < len(way) and gone < far:
                gone += math.dist(way[m], way[m + 1])
                m += 1
            if way:
                lr, ly, lf = to_camera_local(
                    way[m][0] - at[0],
                    way[m][1] + RADIUS - at[1],
                    way[m][2] - at[2],
                    basis,
                )
                out[n : n + 3] = (lr / far, ly / far, lf / far)
            else:
                out[n : n + 3] = 0.0
            n += 3
        foot = at[1] - RADIUS
        r_grid = self.offsets[:, None]
        f_grid = self.offsets[None, :]
        wx = at[0] + r_grid * rx + f_grid * fx
        wz = at[2] + r_grid * rz + f_grid * fz
        gi = np.clip(np.floor(wx).astype(np.intp) - self.low[0], 0, self.heights.shape[0] - 1)
        gj = np.clip(np.floor(wz).astype(np.intp) - self.low[1], 0, self.heights.shape[1] - 1)
        over = self.heights[gi, gj] - foot  # each floor's height over the ball's foot
        near = np.where(np.isnan(over), np.inf, np.abs(over)).argmin(axis=2)
        picked = np.take_along_axis(over, near[:, :, None], axis=2)[:, :, 0]
        out[n : n + picked.size] = np.clip(np.nan_to_num(picked / 4.0, nan=-2.0), -2.0, 2.0).ravel()
        n += picked.size
        for ball in BALLS:
            out[n] = float(state.ball == ball)
            n += 1
        things = sorted(
            (math.dist(place, at), place) for name, place in (state.bodies or {}).values()
            if not name.startswith('Ball_') and math.dist(place, at) < THING_NEAR
        )[:THINGS]
        out[n:] = 0.0
        for _, place in things:
            lr, ly, lf = to_camera_local(
                place[0] - at[0], place[1] - at[1], place[2] - at[2], basis,
            )
            out[n : n + 4] = (1.0, lr / THING_NEAR, ly / THING_NEAR, lf / THING_NEAR)
            n += 4
        return out


def collect_demonstrations(
    course: Course, start: Callable[..., Sim], commands: list[str],
    work: Path | None = None, hold: int = HOLD,
) -> tuple[np.ndarray, np.ndarray]:
    """Extract (camera-local obs, action index) pairs from a verified route."""
    obs_list: list[np.ndarray] = []
    act_list: list[int] = []
    has_steer = any(cmd.startswith('steer') for cmd in commands)

    if has_steer and work is not None:
        log_path = work / 'demo_steer.csv'
        sim = start(steer_log=log_path)
        spans: list[tuple[int, int, str]] = []
        try:
            for cmd in commands:
                f0 = sim.state.frame
                state = sim.run(cmd)
                spans.append((f0, state.frame, cmd))
                if state.finished:
                    break
            end_frame = sim.state.frame
        finally:
            sim.close()
        steer_keys = parse_steer_log(log_path) if log_path.is_file() else {}
        frame_keys: dict[int, int] = {}
        for f0, f1, cmd in spans:
            words = cmd.split()
            if words and words[0] == 'step':
                mask = normalize_key_mask(int(words[2]))
                for f in range(f0, f1):
                    frame_keys[f] = mask
            else:
                for f in range(f0, f1):
                    frame_keys[f] = steer_keys.get(f, 0)
        sim = start()
        try:
            deaths = sim.state.deaths
            while sim.state.frame < end_frame and sim.state.deaths == deaths and not sim.state.finished:
                f0 = sim.state.frame
                window = [frame_keys.get(f, 0) for f in range(f0, min(end_frame, f0 + hold))]
                if not window:
                    break
                if sim.state.ball:
                    majority = Counter(window).most_common(1)[0][0]
                    obs_list.append(course.sees(sim.state))
                    act_list.append(KEY_TO_INDEX[normalize_key_mask(majority)])
                # Replay exact per-frame runs so physics matches the route bit for bit.
                idx = 0
                while idx < len(window) and sim.state.deaths == deaths and not sim.state.finished:
                    mask = window[idx]
                    run_len = 1
                    while idx + run_len < len(window) and window[idx + run_len] == mask:
                        run_len += 1
                    sim.step(run_len, mask)
                    idx += run_len
        finally:
            sim.close()
    else:
        sim = start()
        try:
            deaths = sim.state.deaths
            for cmd in commands:
                if sim.state.deaths != deaths or sim.state.finished:
                    break
                words = cmd.split()
                if words and words[0] == 'step':
                    total, mask = int(words[1]), normalize_key_mask(int(words[2]))
                    left = total
                    while left > 0 and sim.state.deaths == deaths and not sim.state.finished:
                        chunk = min(hold, left)
                        if sim.state.ball:
                            obs_list.append(course.sees(sim.state))
                            act_list.append(KEY_TO_INDEX[mask])
                        sim.step(chunk, mask)
                        left -= chunk
                else:
                    before = sim.state
                    after = sim.run(cmd)
                    if before.ball:
                        obs_list.append(course.sees(before))
                        act_list.append(KEY_TO_INDEX[normalize_key_mask(after.keys)])
        finally:
            sim.close()

    if not obs_list:
        return np.zeros((0, SIZE), np.float32), np.zeros((0,), np.int64)
    return np.stack(obs_list).astype(np.float32), np.array(act_list, dtype=np.int64)


def evaluate_policy(
    course: Course, choose_index: Callable[[np.ndarray], int], limit: int,
    episodes: int = 1, hold: int = HOLD,
) -> EvalResult:
    """Measure zero-rollback autonomous completion from the level's start."""
    successes = 0
    best_frame: int | None = None
    best_commands: list[str] = []
    total_checkpoints = 0
    for _ in range(max(1, episodes)):
        sim = course.starts[0].fork()
        try:
            state = sim.state
            deaths = state.deaths
            marks = state.checkpoints
            passed = 0
            least = course.left(state)
            since = 0
            given: list[str] = []
            while not state.finished and state.frame < limit and state.deaths == deaths and since < STUCK:
                action = int(choose_index(course.sees(state)))
                key = KEYS[action]
                given.append(f'step {hold} {key}')
                state = sim.step(hold, key)
                if state.deaths != deaths:
                    break
                left = course.left(state)
                if state.checkpoints != marks:
                    marks = state.checkpoints
                    passed += 1
                    least, since = left, 0
                elif left is not None and (least is None or left < least - 0.5):
                    least, since = left, 0
                else:
                    since += 1
            total_checkpoints += passed
            if state.finished and state.deaths == deaths:
                successes += 1
                if best_frame is None or state.frame < best_frame:
                    best_frame = state.frame
                    best_commands = given
        finally:
            sim.close()
    n = max(1, episodes)
    return EvalResult(
        episodes=n,
        successes=successes,
        success_rate=successes / n,
        best_frame=best_frame,
        mean_checkpoints=total_checkpoints / n,
        commands=best_commands,
    )


class Games:
    """So many games played at once, each from a failure-weighted start of the course."""

    def __init__(self, course: Course, count: int, seed: int = 1) -> None:
        self.course, self.count, self.chance = course, count, random.Random(seed)
        self.sims: list[Sim | None] = [None] * count
        self.start_idx = [0] * count
        self.start_tries = np.zeros(len(course.starts), dtype=np.float64)
        self.start_fails = np.zeros(len(course.starts), dtype=np.float64)
        self.left = [0.0] * count
        self.least = [0.0] * count
        self.since = [0] * count
        self.age = [0] * count
        self.deaths = [0] * count
        self.marks = [0] * count
        self.seen = np.zeros((count, SIZE), np.float32)
        for n in range(count):
            self.begin(n)

    def start_weights(self) -> np.ndarray:
        """Failure-weighted start probabilities with a uniform exploration floor."""
        rate = (self.start_fails + 1.0) / (self.start_tries + 2.0)
        prior = rate / rate.sum()
        return (1.0 - START_UNIFORM) * prior + START_UNIFORM / len(rate)

    def _pick_start(self) -> int:
        weights = self.start_weights()
        target = self.chance.random()
        acc = 0.0
        for idx, weight in enumerate(weights):
            acc += float(weight)
            if target <= acc:
                return idx
        return len(weights) - 1

    def begin(self, n: int) -> None:
        if self.sims[n] is not None:
            self.sims[n].close()
        idx = self._pick_start()
        self.start_idx[n] = idx
        self.start_tries[idx] += 1.0
        sim = self.course.starts[idx].fork()
        self.sims[n] = sim
        left = self.course.left(sim.state)
        self.left[n] = self.least[n] = left if left is not None else NOWHERE
        self.since[n] = self.age[n] = 0
        self.deaths[n], self.marks[n] = sim.state.deaths, sim.state.checkpoints
        self.seen[n] = self.course.sees(sim.state)

    def step(self, keys: np.ndarray):
        """Holds each game's keys for HOLD frames: what is seen then, the
        pay, whether each ended (and a new one began), whether by the clock
        alone, and why."""
        for sim, key in zip(self.sims, keys):
            sim.send_step(HOLD, KEYS[int(key)])
        pay = np.zeros(self.count, np.float32)
        over = np.zeros(self.count, bool)
        cut = np.zeros(self.count, bool)
        ends = []
        for n, sim in enumerate(self.sims):
            state = sim.receive()
            self.age[n] += 1
            if state.deaths != self.deaths[n]:
                pay[n], over[n] = -10.0, True
                self.start_fails[self.start_idx[n]] += 1.0
                ends.append('lost')
            else:
                pay[n] = -0.05
                left = self.course.left(state)
                if state.checkpoints != self.marks[n]:
                    # a checkpoint: paid for itself; the next guide's count starts here
                    pay[n] += 10.0
                    self.marks[n] = state.checkpoints
                    self.least[n], self.since[n] = (left if left is not None else NOWHERE), 0
                elif left is not None and self.left[n] < NOWHERE:
                    pay[n] += (self.left[n] - left) * 0.5
                if left is not None:
                    self.left[n] = left
                    self.since[n] = 0 if left < self.least[n] - 0.5 else self.since[n] + 1
                    self.least[n] = min(self.least[n], left)
                else:
                    self.since[n] += 1
                if state.finished:
                    pay[n] += 20.0
                    over[n] = True
                    ends.append('arrived')
                elif self.since[n] >= STUCK:
                    pay[n] -= 2.0
                    over[n] = True
                    self.start_fails[self.start_idx[n]] += 1.0
                    ends.append('stuck')
                elif self.age[n] >= LONGEST:
                    over[n] = cut[n] = True
                    ends.append('time')
            if over[n]:
                self.begin(n)
            else:
                self.seen[n] = self.course.sees(state)
        return self.seen.copy(), pay, over, cut, ends

    def close(self) -> None:
        for sim in self.sims:
            if sim is not None:
                sim.close()


def bodies_met(start: Callable[..., Sim], commands: list[str]) -> dict:
    """Every body that can move met along a way, where it first was: the
    game puts a sector's there only as the sector begins."""
    sim = start()
    met = dict(sim.state.bodies or {})
    for command in commands:
        for body, what in (sim.run(command).bodies or {}).items():
            met.setdefault(body, what)
    sim.close()
    return met


def _work(pipe, make: Callable[[int], Course], count: int, number: int) -> None:
    """A process of its own playing count games of a course it makes."""
    course = make(number)
    games = Games(course, count, seed=number + 1)
    pipe.send(games.seen.copy())
    while True:
        keys = pipe.recv()
        if keys is None:
            break
        pipe.send(games.step(keys))
    games.close()
    course.close()


class Farm:
    """Games played in several processes at once: stepped as one lot, each
    process looking after its own games and what is seen of them, so the
    learner waits for no one process."""

    def __init__(self, make: Callable[[int], Course], processes: int, each: int) -> None:
        fork = multiprocessing.get_context('fork')
        self.each, self.pipes, self.workers = each, [], []
        for number in range(processes):
            ours, theirs = fork.Pipe()
            worker = fork.Process(target=_work, args=(theirs, make, each, number), daemon=True)
            worker.start()
            self.pipes.append(ours)
            self.workers.append(worker)
        self.count = processes * each
        self.seen = np.concatenate([pipe.recv() for pipe in self.pipes])

    def step(self, keys: np.ndarray):
        for n, pipe in enumerate(self.pipes):
            pipe.send(keys[n * self.each : (n + 1) * self.each])
        parts = [pipe.recv() for pipe in self.pipes]
        seen, pay, over, cut = (np.concatenate([p[c] for p in parts]) for c in range(4))
        return seen, pay, over, cut, [why for p in parts for why in p[4]]

    def close(self) -> None:
        for pipe in self.pipes:
            pipe.send(None)
        for worker in self.workers:
            worker.join(timeout=10)
