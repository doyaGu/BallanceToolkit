"""A way made quicker frame by frame, along the road it already takes.

The way's own path is the road.  Where the way rolls the ball along it by
steering, the steering is replaced by pure arrow-key masks chosen every
HOLD frames (cardinal + simultaneous dual-key diagonal masks by default, or
cardinal-only with `diagonal=False`, without ever rotating the camera): each
mask is probed in copies of the game that then roll out along the road (flat
out, paced for bends, precision micro-steer, and the original route's
outer-line steer waypoints).  A multi-step beam keeps diverse live
trajectories in parallel (fastest line alongside tighter centerline lines) so
multi-step corner setups survive without falling into greedy traps.

When beam width >= 2 and no push commands are present, Refiner first attempts
sector-chained continuous beam driving (`drive_sectors` / `drive`) with local
hazard bridging across narrow rails or steep spirals, falling back to
stretch-by-stretch beam refinement with lockstep handoff evaluation, seam
micro-bridges, checkpoint rollback recovery, and sub-stretch bisection.
"""

from __future__ import annotations

import csv
import math
from collections.abc import Callable
from dataclasses import dataclass, replace
from pathlib import Path

from .pool import PoolSim
from .sim import Sim
from ..runtime.control import DOWN, LEFT, RIGHT, UP, Probe
from .steer import SteerPoint, format_points, parse as parse_points, simplify

Point3 = tuple[float, float, float]
HOLD = 8  # frames keys are held for between choices
MAX_STEP_HOLD = 10000  # coalesced step runs recognized as plain rolling
MAX_IDLE_ABSORB = 60  # grounded idle settle frames absorbed between plain commands
AFTER = 90  # max frames a copy steers on for, to see what the keys come to
MIN_AFTER = 48  # floor on lookahead rollout near stretch ends
CARDINAL_KEYS = (0, UP, DOWN, LEFT, RIGHT)
DIAGONAL_KEYS = (UP | LEFT, UP | RIGHT, DOWN | LEFT, DOWN | RIGHT)
KEYS = CARDINAL_KEYS + DIAGONAL_KEYS
APART = 2.0  # units between the road's points
SEE = 90.0  # units of the road a copy is given to steer on along
AHEAD = 4.0  # and how far ahead of the ball it starts
PACE = 1.7  # aggressive pace of the copies that slow for the road's bends
SAFE_PACE = 1.0  # fallback pace when fast probes struggle or during recovery
BEAM = 2  # default parallel beam trajectories maintained through each stretch
HAND = 18.0  # points of the road before a stretch's end where handoffs are tried
HANDOFF_EVERY = 3  # choices between repeated handoff attempts in the seam zone
SEAM_ZONE = 24.0  # units before a stretch's end where seam alignment activates
SEAM_POS_WEIGHT = 0.6  # road-point penalty per unit off centerline / exit pose
SEAM_VEL_WEIGHT = 6.0  # road-point penalty per unit/frame exit velocity mismatch
BRIDGE_NEAR = 18.0  # units from exit pose within which seam micro-bridges are tried
BACKUPS = 6  # sliding checkpoint forks kept inside a stretch for rollback recovery
BACKUP_EVERY = 4  # choices between checkpoints
MAX_ROLLBACKS = 4  # conservative rewinds allowed per stretch
RECOVER_STEPS = 10  # conservative choices after a rollback
STALL_STEPS = 12  # choices without road progress before triggering rollback
BALLS = ('Ball_Wood', 'Ball_Stone', 'Ball_Paper')
LEAST = 60  # frames: a stretch shorter than this is left as it is
SPLIT_AT = 320  # frames: failed multi-command stretches longer than this split in two
MAX_SPLIT_DEPTH = 2  # recursion cap for sub-stretch splitting
NEAR = 12.0  # units: a stretch ends this near where it ended before for direct handoff


@dataclass
class _Branch:
    """One live beam trajectory inside a stretch."""

    sim: Sim
    keys: list[str]
    k: float
    best_k: float
    stalled: int = 0
    steps_since_handoff: int = HANDOFF_EVERY


def _parallel_pool(sims: list[Sim]):
    """Return the shared SimPool when all sims belong to one multi-worker pool."""
    if not sims:
        return None
    first = sims[0]
    if not isinstance(first, PoolSim) or first.pool.workers <= 1:
        return None
    pool = first.pool
    for sim in sims[1:]:
        if not isinstance(sim, PoolSim) or sim.pool is not pool:
            return None
    return pool


def _probe_many(
    requests: list[tuple[Sim, int, int, tuple[int, ...], str]],
) -> list[list[Probe]]:
    """Batch probe requests across a multi-worker SimPool, falling back sequentially."""
    if not requests:
        return []
    pool = _parallel_pool([req[0] for req in requests])
    if pool is not None:
        return pool.probe_many(requests)
    return [
        sim.probe(hold, after, keys, points)
        for sim, hold, after, keys, points in requests
    ]


def _close_many(sims: list[Sim]) -> None:
    if not sims:
        return
    unique: list[Sim] = []
    seen: set[int] = set()
    for sim in sims:
        sid = id(sim)
        if sid not in seen:
            seen.add(sid)
            unique.append(sim)
    pool = _parallel_pool(unique)
    if pool is not None:
        pool.close_many(unique)
        return
    for sim in unique:
        sim.close()


def _wait_all(sims: list[Sim]) -> None:
    """Drain all in-flight pool jobs concurrently so subsequent receive() calls never stall."""
    pool = _parallel_pool(sims)
    if pool is None:
        return
    pending = [sim for sim in sims if sim.job is not None]
    while pending:
        completed = pool.wait_sims(pending)
        for _, error in completed:
            if error is not None:
                raise error
        pending = [sim for sim in pending if sim.job is not None]


def _parse_step(command: str) -> tuple[int, int] | None:
    words = command.split()
    if len(words) == 3 and words[0] == 'step':
        try:
            return int(words[1]), int(words[2])
        except ValueError:
            return None
    return None


def coalesce_steps(commands: list[str]) -> list[str]:
    """Merge consecutive identical-mask step commands without crossing non-step anchors."""
    merged: list[str] = []
    for cmd in commands:
        parsed = _parse_step(cmd)
        if parsed is None:
            merged.append(cmd)
            continue
        frames, mask = parsed
        if frames <= 0:
            continue
        if merged:
            prev = _parse_step(merged[-1])
            if prev is not None and prev[1] == mask and prev[0] + frames <= 10000:
                merged[-1] = f'step {prev[0] + frames} {mask}'
                continue
        merged.append(f'step {frames} {mask}')
    return merged


def _boundary_candidates(
    runs: list[str], idx: int, delta: int, *, diagonal: bool = True,
) -> list[list[str]]:
    """Generate local timing-shift (and optional diagonal-apex) edits at boundary (idx, idx+1)."""
    p0 = _parse_step(runs[idx])
    p1 = _parse_step(runs[idx + 1])
    if p0 is None or p1 is None or p0[1] == p1[1]:
        return []
    n0, m0 = p0
    n1, m1 = p1
    rest = runs[idx + 2:]
    raw_prefixes: list[list[tuple[int, int]]] = []
    if n0 > delta:
        raw_prefixes.append([(n0 - delta, m0), (n1 + delta, m1)])
        raw_prefixes.append([(n0 - delta, m0), (n1, m1)])
    else:
        raw_prefixes.append([(n1 + n0, m1)])
        raw_prefixes.append([(n1, m1)])
    if n1 > delta:
        raw_prefixes.append([(n0 + delta, m0), (n1 - delta, m1)])
    elif idx + 2 == len(runs):
        raw_prefixes.append([(n0 + n1, m0)])
    raw_prefixes.append([(n0 + delta, m0), (n1, m1)])
    if diagonal and m0 != 0 and m1 != 0 and (m0 & m1) == 0 and (m0 | m1) in KEYS:
        diag = m0 | m1
        if n0 > delta:
            raw_prefixes.append([(n0 - delta, m0), (delta, diag), (n1, m1)])
        if n0 <= 2 * delta:
            raw_prefixes.append([(n0, diag), (n1, m1)])
        if n1 > delta:
            raw_prefixes.append([(n0, m0), (delta, diag), (n1 - delta, m1)])
        if n0 > delta and n1 > delta:
            raw_prefixes.append([(n0 - delta, m0), (delta, diag), (n1 - delta, m1)])
    seen: set[tuple[str, ...]] = {tuple(coalesce_steps(runs[idx:]))}
    tails: list[list[str]] = []
    for pref in raw_prefixes:
        cand = coalesce_steps([f'step {n} {m}' for n, m in pref if n > 0] + rest)
        key = tuple(cand)
        if cand and key not in seen:
            seen.add(key)
            tails.append(cand)
    return tails


def _clamp_tail_for_probe(tail: list[str], max_frames: int | None) -> tuple[list[str], bool]:
    """Truncate pure-step tails at max_frames so slow probes stop early."""
    if max_frames is None:
        return tail, False
    if max_frames <= 0:
        return [], True
    out: list[str] = []
    acc = 0
    for idx, cmd in enumerate(tail):
        parsed = _parse_step(cmd)
        if parsed is None:
            out.extend(tail[idx:])
            return out, False
        frames, mask = parsed
        if acc + frames <= max_frames:
            out.append(cmd)
            acc += frames
        else:
            if max_frames > acc:
                out.append(f'step {max_frames - acc} {mask}')
            return out, True
    return out, False


def _replay_tail_exact(
    sim: Sim, tail: list[str], deaths: int, reached: Callable, *,
    frame_limit: int | None = None,
) -> tuple[Sim, object, int] | None:
    """Replay a tail one command at a time; return (sim, state, used_len) on first reach."""
    exact = sim.fork()
    try:
        for eidx, ecmd in enumerate(tail):
            st_e = exact.run(ecmd)
            if st_e.deaths != deaths:
                exact.close()
                return None
            if reached(st_e):
                if frame_limit is not None and st_e.frame >= frame_limit:
                    exact.close()
                    return None
                return exact, st_e, eidx + 1
            if frame_limit is not None and st_e.frame >= frame_limit:
                exact.close()
                return None
        exact.close()
        return None
    except BaseException:
        exact.close()
        raise


def _sector_configs(step_hold: int, width: int) -> list[tuple[int, int]]:
    """Return deduplicated (hold, beam) configs tried on each sector in drive_sectors."""
    if width >= 5:
        configs = [(step_hold, width)]
    elif step_hold >= 8:
        configs = [(step_hold, width), (step_hold, width + 1), (6, width)]
    elif step_hold >= 4:
        configs = [(step_hold, width), (step_hold, width + 1), (6, width + 1)]
    else:
        configs = [(step_hold, width), (step_hold, width + 1)]
    return list(dict.fromkeys(configs))


def _replay_incumbent_sector(
    cur_sim: Sim, inc_cmds: list[str], target_cp: int | None,
) -> tuple[Sim | None, list[str], int] | None:
    """Replay the incumbent sector commands from cur_sim; return (keep_sim, cmds, frame) if valid."""
    inc_sim: Sim | None = cur_sim.fork()
    try:
        deaths = cur_sim.state.deaths
        used = 0
        for idx, cmd in enumerate(inc_cmds):
            st = inc_sim.run(cmd)
            used = idx + 1
            if st.deaths != deaths:
                return None
            if st.finished or (target_cp is not None and st.checkpoints >= target_cp):
                keep = None if (target_cp is None or st.finished) else inc_sim
                if keep is not None:
                    inc_sim = None
                return keep, list(inc_cmds[:used]), st.frame
        return None
    finally:
        if inc_sim is not None:
            inc_sim.close()


def _replay_or_bridge_incumbent_sector(
    cur_sim: Sim, inc_cmds: list[str], target_cp: int | None, start_at: Point3 | None,
) -> tuple[Sim | None, list[str], int] | None:
    """Replay incumbent sector commands, bridging back to start_at first if nearby."""
    inc_res = _replay_incumbent_sector(cur_sim, inc_cmds, target_cp)
    if inc_res is not None:
        return inc_res
    if start_at is not None and math.dist(cur_sim.state.at, start_at) < BRIDGE_NEAR:
        bridge_cmd = f'steer 160 0 {start_at[0]:.2f},{start_at[2]:.2f}'
        return _replay_incumbent_sector(cur_sim, [bridge_cmd] + inc_cmds, target_cp)
    return None


def places(trace: Path) -> dict[int, Point3]:
    """Where the ball was, frame by frame."""
    found: dict[int, Point3] = {}
    with trace.open(encoding='utf-8', newline='') as stream:
        for row in csv.reader(stream):
            if row[0] != 'frame' and row[2] in BALLS:
                found.setdefault(int(row[0]), (float(row[15]), float(row[16]), float(row[17])))
    return found


def road(where: dict[int, Point3], first: int, last: int) -> list[Point3]:
    """The ball's path from frame first to last, a point each APART."""
    points: list[Point3] = []
    for frame in range(first, last + 1):
        at = where.get(frame)
        if at is not None and (not points or math.dist(at, points[-1]) >= APART):
            points.append(at)
    # Remove short backtracking loops so refiner probes don't get pulled backward.
    if len(points) > 6:
        cleaned: list[Point3] = []
        i = 0
        while i < len(points):
            cleaned.append(points[i])
            jump = None
            for j in range(min(len(points) - 1, i + 25), i + 2, -1):
                if abs(points[i][1] - points[j][1]) < 1.5 and math.dist(points[i], points[j]) < 3.5:
                    jump = j
                    break
            i = jump if jump is not None else i + 1
        return cleaned
    return points


def along_with_offset(
    road_: list[Point3], at: Point3, hint: float, far: bool = False,
) -> tuple[float, float]:
    """Progress along road_ and weighted distance off the road centerline."""
    low = max(0, int(hint) - 4)
    high = len(road_) if far else min(len(road_), int(hint) + 60)

    def off(a: Point3, b: Point3) -> float:
        return math.dist((a[0], a[1] * 1.5, a[2]), (b[0], b[1] * 1.5, b[2]))

    n = min(range(low, high), key=lambda idx: off(at, road_[idx]))
    best = (off(at, road_[n]), float(n))
    for a in (n - 1, n):
        if a < 0 or a + 1 >= len(road_):
            continue
        p, q = road_[a], road_[a + 1]
        d = [q[c] - p[c] for c in range(3)]
        length = sum(v * v for v in d) or 1.0
        t = max(0.0, min(1.0, sum((at[c] - p[c]) * d[c] for c in range(3)) / length))
        foot = tuple(p[c] + d[c] * t for c in range(3))
        best = min(best, (off(at, foot), a + t))
    return best[1], best[0]


def along(road_: list[Point3], at: Point3, hint: float, far: bool = False) -> float:
    """How far along a road a place is, in points of it and parts of a
    point: looking on from where it was (hint), a little way or, far, all
    the way."""
    return along_with_offset(road_, at, hint, far)[0]


def plain(command: str) -> bool:
    """Whether a command only rolls the ball along: steering that passes on,
    or keys this module chose."""
    words = command.split()
    if words[0] == 'step':
        return words[2] != '0' and 1 <= int(words[1]) <= MAX_STEP_HOLD
    return words[0] == 'steer' and words[2] != '0' and 'push' not in command


def idle_settle(command: str) -> bool:
    """Short no-key settle step that may be absorbed between plain rolling commands."""
    words = command.split()
    return words[0] == 'step' and words[2] == '0' and 1 <= int(words[1]) <= MAX_IDLE_ABSORB


def find_stretches(
    commands: list[str], absorbable: list[bool] | None = None,
) -> dict[int, int]:
    """Group consecutive plain commands, absorbing grounded idle settles between them."""
    flags = [plain(cmd) for cmd in commands]
    if absorbable is not None:
        # Absorb grounded idle settles that sit directly between plain rolling commands.
        for i, ok in enumerate(absorbable):
            if ok and not flags[i] and i > 0 and i + 1 < len(commands):
                if flags[i - 1] and flags[i + 1]:
                    flags[i] = True
    stretches: dict[int, int] = {}
    n = 0
    while n < len(commands):
        m = n
        while m < len(commands) and flags[m]:
            m += 1
        if m > n:
            stretches[n] = m
        n = max(m, n + 1)
    return stretches


class Refiner:
    def __init__(
        self, start: Callable[..., Sim], commands: list[str], work: Path,
        log: Callable[[str], None] = print, hold: int = HOLD, beam: int = BEAM,
        guide_commands: list[str] | None = None, *, multiscale: bool = False,
        diagonal: bool = True,
        guide_spans: list[tuple[Point3, Point3, str]] | None = None,
    ) -> None:
        """start(trace=None) begins the game the commands are for; the
        commands are those after the ones start gives itself.

        Uses only standard arrow-key masks (never 45-degree camera rotation);
        set diagonal=False to restrict choices to single cardinal arrow keys.
        """
        self.start, self.commands, self.work, self.log = start, list(commands), work, log
        self.hold = hold
        self.beam = max(1, beam)
        self.guide_commands = list(guide_commands) if guide_commands is not None else None
        self.multiscale = multiscale
        self.diagonal = diagonal
        self.keys = KEYS if diagonal else CARDINAL_KEYS
        self.probes = 0
        self.road: list[Point3] = []
        self._initial_guide_spans = list(guide_spans) if guide_spans is not None else None
        self.steer_guides: list[tuple[float, float, list[SteerPoint]]] = []
        self.guide_spans: list[tuple[Point3, Point3, str]] = []
        self.cmd_spans: list[tuple[float, float, str]] = []

    def _along(self, at: Point3, hint: float, far: bool = False) -> float:
        return along(self.road, at, hint, far)

    def _along_offset(self, at: Point3, hint: float, far: bool = False) -> tuple[float, float]:
        return along_with_offset(self.road, at, hint, far)

    def _road_y(self, prog: float) -> float:
        if not self.road:
            return 0.0
        idx = max(0, min(len(self.road) - 1, int(prog)))
        nxt = min(len(self.road) - 1, idx + 1)
        frac = max(0.0, min(1.0, prog - idx))
        return self.road[idx][1] * (1.0 - frac) + self.road[nxt][1] * frac

    def _build_steer_guides(self, spans: list[tuple[Point3, Point3, str]]) -> None:
        """Index forward-moving original steer command waypoints along self.road."""
        self.steer_guides = []
        self.cmd_spans = []
        if not self.road:
            return
        cursor = 0.0
        for start_at, end_at, cmd in spans:
            k_start = self._along(start_at, cursor)
            k_end = self._along(end_at, k_start)
            self.cmd_spans.append((k_start, k_end, cmd))
            if k_end > cursor:
                cursor = k_end
            if not cmd.startswith('steer ') or k_end <= k_start + 0.5:
                continue
            parts = cmd.split(' ', 3)
            if len(parts) < 4:
                continue
            body = parts[3].strip()
            while body.startswith(('pace=', 'miny=', 'stall=')):
                _, _, body = body.partition(' ')
                body = body.strip()
            if not body:
                continue
            try:
                pts = parse_points(body)
            except (ValueError, IndexError):
                continue
            if pts:
                self.steer_guides.append((k_start, k_end, pts))

    def _orig_seen(self, k: float) -> str | None:
        """Proven waypoints from the original steer route covering road point k and ahead."""
        if not self.steer_guides or not self.road:
            return None
        start_idx = None
        for idx, (k_b, k_a, _) in enumerate(self.steer_guides):
            if k_a > k + 0.5 and k_b <= k + 18.0:
                start_idx = idx
                break
        if start_idx is None:
            return None
        low = max(0, int(k) - 12)
        high = min(len(self.road), int(k) + 80)
        window = self.road[low:high]

        def pt_k(pt: SteerPoint) -> float:
            best_i = min(
                range(len(window)),
                key=lambda i: (window[i][0] - pt.x) ** 2 + (window[i][2] - pt.z) ** 2,
            )
            return float(low + best_i)

        stitched: list[SteerPoint] = []
        last_pt: SteerPoint | None = None
        for g_idx in range(start_idx, min(len(self.steer_guides), start_idx + 3)):
            _, _, pts = self.steer_guides[g_idx]
            if g_idx == start_idx:
                # Start from the first waypoint ahead of the ball so steer never turns back.
                ahead_from = 0
                for j, pt in enumerate(pts):
                    if pt_k(pt) >= k + 1.5:
                        ahead_from = j
                        break
                else:
                    ahead_from = max(0, len(pts) - 1)
                pts = pts[ahead_from:]
            for pt in pts:
                if last_pt is not None and math.hypot(pt.x - last_pt.x, pt.z - last_pt.z) < 0.8:
                    continue
                # Avoid stopping mid-rollout on a temporary non-rush checkpoint waypoint.
                stitched.append(pt)
                last_pt = pt
                if len(stitched) >= 24:
                    break
            if len(stitched) >= 24:
                break
        return format_points(stitched) if stitched else None

    def _bridge_candidates(
        self, snap_k: float, fail_k: float, pass_target: float,
    ) -> list[list[str]]:
        """Build diverse short command sequences crossing [snap_k -> fail_k + 16]."""
        end_k = float(len(self.road) - 1)
        lo = min(len(self.road) - 1, max(0, int(snap_k) + 2))
        hi = min(len(self.road), int(fail_k) + 16)
        seg = self.road[lo:hi]
        if len(seg) < 2:
            return []
        pts_base = simplify(seg)
        if not pts_base:
            return []
        reach = min(2, max(1, len(pts_base) - 1))
        candidates: list[list[str]] = []

        # 1) Proven original steer waypoints sliced up to fail_k + 16.
        orig = self._orig_seen(snap_k)
        if orig:
            orig_pts = parse_points(orig)
            low = max(0, int(snap_k) - 6)
            high = min(len(self.road), int(fail_k) + 28)
            window = self.road[low:high]
            sliced: list[SteerPoint] = []
            for pt in orig_pts:
                best_i = min(
                    range(len(window)),
                    key=lambda i: (window[i][0] - pt.x) ** 2 + (window[i][2] - pt.z) ** 2,
                )
                sliced.append(pt)
                if float(low + best_i) >= min(end_k, fail_k + 12.0) and len(sliced) >= 2:
                    break
            if sliced:
                r_orig = min(1, max(0, len(sliced) - 1))
                candidates.append([f'steer 420 {r_orig} {format_points(sliced)}'])
                prec_orig = [replace(p, precision=True, hold=0) for p in sliced]
                candidates.append([f'steer 520 {r_orig} {format_points(prec_orig)}'])

        # 2) Road-derived rush, fast-paced, paced, and precision bridges.
        rush_pts = [replace(p, hold=-1, precision=False) for p in pts_base]
        pace_pts = [replace(p, hold=0, precision=False) for p in pts_base]
        prec_pts = [replace(p, hold=0, precision=True) for p in pts_base]
        candidates.append([f'steer 340 {reach} {format_points(rush_pts)}'])
        candidates.append([f'steer 380 {reach} pace=1.35 {format_points(pace_pts)}'])
        candidates.append([f'steer 400 {reach} pace=0.95 {format_points(pace_pts)}'])
        candidates.append([f'steer 480 {reach} {format_points(prec_pts)}'])

        # 3) On steep uphill spirals, add a longer precision/paced bridge past the hairpin.
        climb_end = min(len(self.road) - 1, int(fail_k) + 24)
        if self.road[climb_end][1] - self.road[min(len(self.road) - 1, int(snap_k))][1] > 4.0:
            long_pts = simplify(self.road[lo : climb_end + 1])
            if len(long_pts) >= 2:
                long_pace = format_points([replace(p, hold=0, precision=False) for p in long_pts])
                long_prec = format_points([replace(p, hold=0, precision=True) for p in long_pts])
                candidates.append([f'steer 600 1 pace=1.0 {long_pace}'])
                candidates.append([f'steer 660 1 {long_prec}'])

        # 4) Proven local baseline command slice covering [snap_k -> fail_k + 12].
        if self.cmd_spans:
            start_ci = next(
                (
                    ci for ci, (ks, ke, _) in enumerate(self.cmd_spans)
                    if ke > snap_k + 0.5 and ks <= snap_k + 10.0
                ),
                None,
            )
            if start_ci is not None:
                def slice_from(idx0: int) -> list[str]:
                    seq_out: list[str] = []
                    steer_cnt = 0
                    for ci in range(idx0, min(len(self.cmd_spans), idx0 + 60)):
                        _, ke, cmd = self.cmd_spans[ci]
                        seq_out.append(cmd)
                        if cmd.startswith('steer '):
                            steer_cnt += 1
                        if ke >= pass_target + 2.0 or steer_cnt >= 4:
                            break
                    return seq_out

                seq = slice_from(start_ci)
                if seq:
                    candidates.append(seq)
                if start_ci + 1 < len(self.cmd_spans):
                    seq2 = slice_from(start_ci + 1)
                    if seq2 and seq2 != seq:
                        candidates.append(seq2)
        return candidates

    def _eval_bridges(
        self, sim: Sim, candidates: list[list[str]], snap_k: float,
        pass_target: float, deaths: int,
    ) -> tuple[Sim, list[str], float] | None:
        """Evaluate bridge sequences in parallel lockstep and return the fastest valid crossing."""
        if not candidates:
            return None
        end_k = float(len(self.road) - 1)
        active: list[tuple[Sim, list[str], int]] = []
        winner: tuple[tuple[int, float, int], Sim, list[str], float] | None = None
        parallel = isinstance(sim, PoolSim) and sim.pool.workers > 1
        try:
            if parallel:
                copies = sim.fork_and_submit_many([seq[0] for seq in candidates])
                active = [(cp, seq, 0) for cp, seq in zip(copies, candidates)]
                already_sent = True
            else:
                for seq in candidates:
                    active.append((sim.fork(), seq, 0))
                already_sent = False
            while active:
                if not already_sent:
                    if parallel:
                        sim.pool.submit_sims([(cp, seq[pos]) for cp, seq, pos in active])
                    else:
                        for cp, seq, pos in active:
                            cp.send(seq[pos])
                already_sent = False
                if parallel:
                    _wait_all([cp for cp, _, _ in active])
                next_active: list[tuple[Sim, list[str], int]] = []
                to_close: list[Sim] = []
                for cp, seq, pos in active:
                    st = cp.receive()
                    if st.deaths != deaths:
                        to_close.append(cp)
                        continue
                    if st.finished:
                        key = (0, -end_k, st.frame)
                        if winner is None or key < winner[0]:
                            if winner is not None:
                                to_close.append(winner[1])
                            winner = (key, cp, seq[: pos + 1], end_k)
                        else:
                            to_close.append(cp)
                        continue
                    if pos + 1 < len(seq):
                        next_active.append((cp, seq, pos + 1))
                        continue
                    if not st.ball:
                        to_close.append(cp)
                        continue
                    prog, off = self._along_offset(st.at, snap_k)
                    drop = self._road_y(prog) - st.at[1]
                    if prog >= pass_target and drop <= 2.2 and off <= 3.2:
                        frames_used = max(1, st.frame - sim.state.frame)
                        key = (1, frames_used / max(1.0, prog - snap_k), st.frame)
                        if winner is None or key < winner[0]:
                            if winner is not None:
                                to_close.append(winner[1])
                            winner = (key, cp, seq, prog)
                        else:
                            to_close.append(cp)
                    else:
                        to_close.append(cp)
                _close_many(to_close)
                active = next_active
            return (winner[1], winner[2], winner[3]) if winner is not None else None
        except BaseException:
            if winner is not None:
                winner[1].close()
            raise
        finally:
            _close_many([cp for cp, _, _ in active])

    def _bridge_hazard(
        self, sim: Sim, snap_k: float, fail_k: float, deaths: int,
    ) -> tuple[Sim, list[str], float] | None:
        """Cross a stubborn local hazard [snap_k -> fail_k + 16] with short steer/step commands."""
        if not self.road:
            return None
        end_k = float(len(self.road) - 1)
        pass_target = min(end_k - 1.0, max(snap_k + 4.0, fail_k + 4.0))
        candidates = self._bridge_candidates(snap_k, fail_k, pass_target)
        if not candidates:
            return None
        return self._eval_bridges(sim, candidates, snap_k, pass_target, deaths)

    def _seen(
        self, k: float, rush: bool, pace: float = PACE, precision: bool = False,
    ) -> str:
        """The road ahead of its point k, as a copy is given it to steer on:
        flat out, paced for bends, or precision micro-steer for tight rails."""
        first = min(len(self.road) - 1, int(k) + 1 + int(AHEAD / APART))
        ahead = self.road[first : first + int(SEE / APART)]
        points = simplify(ahead) if len(ahead) > 1 else [SteerPoint(ahead[0][0], ahead[0][2])]
        if precision:
            for point in points:
                point.precision = True
            return format_points(points)
        for point in points:
            point.hold = -1 if rush else 0
        return ('' if rush else f'pace={pace:g} ') + format_points(points)

    def _seam_road(self, end_k: float, target_at: Point3, rush: bool) -> str:
        """Short guide road pulling probes through the stretch's exit point and on."""
        beyond_start = min(len(self.road) - 1, int(end_k) + 1)
        beyond = self.road[beyond_start : beyond_start + int(36.0 / APART)]
        pts = [SteerPoint(target_at[0], target_at[2])]
        if len(beyond) > 1:
            pts.extend(simplify([target_at] + beyond)[1:])
        elif beyond:
            pts.append(SteerPoint(beyond[0][0], beyond[0][2]))
        for point in pts:
            point.hold = -1 if rush else 0
        return ('' if rush else f'pace={SAFE_PACE:g} ') + format_points(pts)

    def _road_tangent(self, k: float) -> tuple[float, float] | None:
        """Unit 2D horizontal tangent along self.road starting at road point k."""
        if not self.road:
            return None
        lo = max(0, min(len(self.road) - 1, int(k)))
        hi = min(len(self.road) - 1, lo + 5)
        if hi == lo:
            return None
        dx = self.road[hi][0] - self.road[lo][0]
        dz = self.road[hi][2] - self.road[lo][2]
        length = math.hypot(dx, dz)
        return (dx / length, dz / length) if length > 1e-6 else None

    def _score_probe(
        self, probe: Probe, k: float, end_k: float, target_at: Point3,
        target_vel: Point3, last: bool, conservative: bool, speed_cap: float = 0.42, *,
        target_cp: int | None = None, cp_k: float | None = None,
        exit_dir: tuple[float, float] | None = None,
        branch_frame: int = 0, step_hold: int = HOLD,
    ) -> tuple[bool, float, float]:
        if probe.finished:
            return (True, float(-probe.frame), probe.speed)
        prog, off = self._along_offset(probe.at, k)
        if target_cp is not None and probe.checkpoints >= target_cp:
            has_vel = any(abs(v) > 1e-6 for v in probe.velocity)
            exit_vel = (
                (probe.velocity[0] * exit_dir[0] + probe.velocity[2] * exit_dir[1])
                if (exit_dir is not None and has_vel)
                else probe.speed
            )
            if cp_k is not None and prog > cp_k + 3.0:
                return (True, float(-(branch_frame + step_hold)), prog)
            return (True, float(-probe.frame), exit_vel)
        drop = max(0.0, self._road_y(prog) - probe.at[1] - 2.5)
        excess_off = max(0.0, off - 3.0)
        if conservative:
            speed_excess = max(0.0, probe.speed - speed_cap)
            return (False, prog - 0.8 * off - 12.0 * drop - 8.0 * speed_excess, -off)
        if not last and end_k - k <= SEAM_ZONE / APART:
            # Never penalize fast probes for rolling cleanly past target_at along the
            # continuing road; only score exit pose/velocity when ending near the seam,
            # and otherwise keep lateral deviation small along the continuing road.
            near_seam = abs(prog - end_k) <= 4.0
            pos_err = math.dist(probe.at, target_at) if near_seam else off
            has_vel = near_seam and (
                any(abs(v) > 1e-6 for v in probe.velocity)
                or any(abs(v) > 1e-6 for v in target_vel)
            )
            vel_err = math.dist(probe.velocity, target_vel) if has_vel else 0.0
            score = prog - (SEAM_POS_WEIGHT * pos_err + SEAM_VEL_WEIGHT * vel_err + 12.0 * drop)
            return (False, score, -pos_err)
        return (False, prog - 1.5 * excess_off - 12.0 * drop, probe.speed)

    def _eval_tails(
        self, sim: Sim, tails: list[list[str]], *,
        target_cp: int | None = None,
        frame_limit: int | None = None,
        keep_best_sim: bool = False,
    ) -> tuple[list[int | None], int | None, Sim | None, int]:
        """Evaluate multiple continuation command lists in parallel copies.

        Steps one command per round across active copies so neither stdin nor
        stdout FIFO buffers can ever fill and deadlock on long routes, and
        stops early as soon as a copy finishes, hits target_cp, loses the ball,
        or reaches frame_limit. Returns (results, best_idx, best_sim, best_used_len)
        where best_used_len is the exact executed prefix length of tails[best_idx].
        """
        if not tails:
            return [], None, None, 0
        results: list[int | None] = [None] * len(tails)
        active: list[tuple[int, Sim, list[str], int, int]] = []
        best_idx: int | None = None
        best_frame: int | None = None
        best_sim: Sim | None = None
        best_used_len = 0

        def reached(state) -> bool:
            if target_cp is None:
                return state.finished
            return state.checkpoints >= target_cp or state.finished

        def record_reach(idx: int, state, copy: Sim, used_len: int, to_close: list[Sim]) -> None:
            nonlocal best_frame, best_idx, best_used_len, best_sim
            if frame_limit is not None and state.frame >= frame_limit:
                to_close.append(copy)
                return
            results[idx] = state.frame
            if best_frame is not None and state.frame >= best_frame:
                to_close.append(copy)
                return
            if best_sim is not None:
                to_close.append(best_sim)
            best_frame = state.frame
            best_idx = idx
            best_used_len = used_len
            if keep_best_sim and target_cp is not None and not state.finished:
                best_sim = copy
            else:
                best_sim = None
                to_close.append(copy)

        non_empty: list[tuple[int, list[str]]] = []
        for idx, tail in enumerate(tails):
            if not tail:
                if reached(sim.state) and (frame_limit is None or sim.state.frame < frame_limit):
                    results[idx] = sim.state.frame
                    if best_frame is None or sim.state.frame < best_frame:
                        best_frame = sim.state.frame
                        best_idx = idx
                        best_used_len = 0
                continue
            non_empty.append((idx, tail))

        try:
            if isinstance(sim, PoolSim):
                probe_items: list[tuple[int, list[str], list[str], bool]] = []
                for idx, tail in non_empty:
                    max_f = (frame_limit - sim.state.frame - 1) if frame_limit is not None else None
                    probed, clamped = _clamp_tail_for_probe(tail, max_f)
                    if probed:
                        probe_items.append((idx, tail, probed, clamped))
                if probe_items:
                    states = sim.pool.probe_commands_many(
                        [(sim, probed) for _, _, probed, _ in probe_items]
                    )
                    deaths = sim.state.deaths
                    for (idx, tail, _, clamped), st in zip(probe_items, states):
                        if not reached(st):
                            continue
                        if len(tail) == 1 and not clamped and st.deaths == deaths:
                            if frame_limit is not None and st.frame >= frame_limit:
                                continue
                            results[idx] = st.frame
                            if best_frame is None or st.frame < best_frame:
                                if keep_best_sim and target_cp is not None and not st.finished:
                                    exact = sim.fork()
                                    try:
                                        st_ex = exact.run(tail[0])
                                    except BaseException:
                                        exact.close()
                                        raise
                                    if st_ex.deaths != deaths or not reached(st_ex):
                                        exact.close()
                                        continue
                                    if best_sim is not None:
                                        best_sim.close()
                                    best_sim = exact
                                else:
                                    if best_sim is not None:
                                        best_sim.close()
                                        best_sim = None
                                best_frame = st.frame
                                best_idx = idx
                                best_used_len = 1
                        else:
                            cur_limit = best_frame if best_frame is not None else frame_limit
                            exact_res = _replay_tail_exact(
                                sim, tail, deaths, reached, frame_limit=cur_limit,
                            )
                            if exact_res is not None:
                                exact_sim, exact_state, used_len = exact_res
                                to_close: list[Sim] = []
                                record_reach(idx, exact_state, exact_sim, used_len, to_close)
                                _close_many(to_close)
                if keep_best_sim and best_idx is not None and best_sim is None and not tails[best_idx]:
                    if target_cp is not None and not sim.state.finished:
                        best_sim = sim.fork()
                return results, best_idx, best_sim, best_used_len
            for idx, tail in non_empty:
                copy = sim.fork()
                active.append((idx, copy, tail, 0, copy.state.deaths))
            already_sent = False
            while active:
                if not already_sent:
                    for _, copy, tail, pos, _ in active:
                        copy.send(tail[pos])
                already_sent = False
                next_active: list[tuple[int, Sim, list[str], int, int]] = []
                to_close: list[Sim] = []
                for idx, copy, tail, pos, deaths in active:
                    state = copy.receive()
                    if state.deaths != deaths:
                        to_close.append(copy)
                        continue
                    if reached(state):
                        record_reach(idx, state, copy, pos + 1, to_close)
                        continue
                    if frame_limit is not None and state.frame >= frame_limit:
                        to_close.append(copy)
                        continue
                    if pos + 1 < len(tail):
                        next_active.append((idx, copy, tail, pos + 1, deaths))
                    else:
                        to_close.append(copy)
                _close_many(to_close)
                active = next_active
            if keep_best_sim and best_idx is not None and best_sim is None and not tails[best_idx]:
                if target_cp is not None and not sim.state.finished:
                    best_sim = sim.fork()
            return results, best_idx, best_sim, best_used_len
        except BaseException:
            if best_sim is not None:
                best_sim.close()
            raise
        finally:
            _close_many([copy for _, copy, _, _, _ in active])

    def _arrives_many(
        self, sim: Sim, tails: list[list[str]], *, frame_limit: int | None = None,
    ) -> list[int | None]:
        """Evaluate multiple continuation command lists in parallel copies."""
        results, _, _, _ = self._eval_tails(sim, tails, frame_limit=frame_limit)
        return results

    def _arrives(self, sim: Sim, rest: list[str]) -> int | None:
        """The frame a copy of the game finishes the way at, given the rest
        of its commands; None if it loses the ball or does not finish."""
        res = self._arrives_many(sim, [rest])
        return res[0] if res else None

    def _seam_bridges(
        self, at: Point3, end_k: float, target_at: Point3, rest: list[str],
    ) -> list[list[str]]:
        """Candidate 1-command micro-bridges reconnecting a faster exit into rest."""
        dist = math.dist(at, target_at)
        if dist > BRIDGE_NEAR or not rest:
            return []
        frames = max(60, min(260, int(dist / 0.12) + 80))
        beyond_idx = min(len(self.road) - 1, int(end_k) + int(10.0 / APART))
        beyond = self.road[beyond_idx] if beyond_idx > int(end_k) else None
        bridges: list[list[str]] = []
        tx, tz = target_at[0], target_at[2]
        if beyond is not None and math.hypot(beyond[0] - tx, beyond[2] - tz) > 2.0:
            bx, bz = beyond[0], beyond[2]
            bridges.append([f'steer {frames} 1 {tx:.2f},{tz:.2f};{bx:.2f},{bz:.2f}'])
            bridges.append([f'steer {frames} 1 {tx:.2f},{tz:.2f},,rush;{bx:.2f},{bz:.2f},,rush'])
        bridges.append([f'steer {frames + 40} 0 {tx:.2f},{tz:.2f}'])
        return bridges

    def _pick_beam_candidates(
        self, scored: list[tuple[tuple[bool, float, float], float, int, int, Probe]],
    ) -> list[tuple[int, int, Probe]]:
        """Choose up to self.beam diverse (branch_idx, key_mask, probe) transitions."""
        if not scored:
            return []
        ranked = sorted(scored, key=lambda item: item[0], reverse=True)
        chosen: list[tuple[int, int, Probe]] = []
        seen_pairs: set[tuple[int, int]] = set()
        # Slot 0: overall best score (fastest progress).
        top_sc, _, b0, k0, p0 = ranked[0]
        chosen.append((b0, k0, p0))
        seen_pairs.add((b0, k0))
        if self.beam == 1:
            return chosen
        # Remaining slots: prefer centerline-disciplined / diverse parent lines while
        # avoiding near-identical converged probe endpoints.
        by_line = sorted(
            ranked[1:],
            key=lambda item: (item[0][0], item[0][1] - 0.45 * item[1], item[0][2]),
            reverse=True,
        )
        n_parents = len({item[2] for item in scored})
        if n_parents <= 1:
            for _, _, bi, ki, pi in by_line:
                if len(chosen) >= self.beam:
                    break
                if (bi, ki) in seen_pairs:
                    continue
                chosen.append((bi, ki, pi))
                seen_pairs.add((bi, ki))
            return chosen

        def too_similar(p1: Probe, p2: Probe) -> bool:
            return (
                p1.finished == p2.finished
                and p1.checkpoints == p2.checkpoints
                and math.dist(p1.at, p2.at) < 1.2
                and math.dist(p1.velocity, p2.velocity) < 0.06
            )

        parent_counts: dict[int, int] = {b0: 1}
        parent_cap = max(2, math.ceil(self.beam / n_parents))
        top_term, top_score = top_sc[0], top_sc[1]

        # Pass 1: preserve one competitive non-similar child per unrepresented parent.
        for sc, _, bi, ki, pi in by_line:
            if len(chosen) >= self.beam:
                break
            if (bi, ki) in seen_pairs or bi in parent_counts:
                continue
            if sc[0] != top_term or top_score - sc[1] > 4.0:
                continue
            if any(too_similar(pi, p_kept) for _, _, p_kept in chosen):
                continue
            chosen.append((bi, ki, pi))
            seen_pairs.add((bi, ki))
            parent_counts[bi] = 1

        # Pass 2: allow up to parent_cap non-similar children per parent.
        for _, _, bi, ki, pi in by_line:
            if len(chosen) >= self.beam:
                break
            if (bi, ki) in seen_pairs or parent_counts.get(bi, 0) >= parent_cap:
                continue
            if any(too_similar(pi, p_kept) for _, _, p_kept in chosen):
                continue
            chosen.append((bi, ki, pi))
            seen_pairs.add((bi, ki))
            parent_counts[bi] = parent_counts.get(bi, 0) + 1

        # Pass 3: fill any remaining slots so the beam width stays utilized.
        for _, _, bi, ki, pi in by_line:
            if len(chosen) >= self.beam:
                break
            if (bi, ki) in seen_pairs:
                continue
            chosen.append((bi, ki, pi))
            seen_pairs.add((bi, ki))
        return chosen

    @staticmethod
    def _advance_beam(
        branches: list[_Branch], picks: list[tuple[int, int, Probe]],
        step_hold: int, *, bump_handoff: bool = False,
    ) -> list[_Branch]:
        """Fork extra beam children before mutating any parent sim, then send step commands."""
        last_use: dict[int, int] = {}
        for idx_p, (bi, _, _) in enumerate(picks):
            last_use[bi] = idx_p
        staged: list[tuple[Sim, int, _Branch]] = []
        try:
            for idx_p, (bi, key_mask, _) in enumerate(picks):
                parent = branches[bi]
                child_sim = parent.sim if last_use[bi] == idx_p else parent.sim.fork()
                staged.append((child_sim, key_mask, parent))
            _close_many([
                branch.sim for bi, branch in enumerate(branches) if bi not in last_use
            ])
            pool = _parallel_pool([child_sim for child_sim, _, _ in staged])
            if pool is not None:
                pool.submit_sims([
                    (child_sim, f'step {step_hold} {key_mask}')
                    for child_sim, key_mask, _ in staged
                ])
            else:
                for child_sim, key_mask, _ in staged:
                    child_sim.send_step(step_hold, key_mask)
        except BaseException:
            _close_many([child_sim for child_sim, _, _ in staged])
            raise
        next_branches: list[_Branch] = []
        for child_sim, key_mask, parent in staged:
            next_branches.append(_Branch(
                child_sim,
                parent.keys + [f'step {step_hold} {key_mask}'],
                parent.k,
                parent.best_k,
                parent.stalled,
                parent.steps_since_handoff + 1 if bump_handoff else parent.steps_since_handoff,
            ))
        return next_branches

    def _score_branch_probes(
        self, bi: int, branch: _Branch, tries: list[Probe], end_k: float,
        target_at: Point3, target_vel: Point3, last: bool, conservative: bool, *,
        speed_cap: float = 0.42, max_drop: float | None = None,
        target_cp: int | None = None, cp_k: float | None = None,
        exit_dir: tuple[float, float] | None = None, step_hold: int = HOLD,
    ) -> list[tuple[tuple[bool, float, float], float, int, int, Probe]]:
        """Deduplicate probes by key mask for one branch, keeping each key's best score."""
        best_by_key: dict[int, tuple[tuple[bool, float, float], float, Probe]] = {}
        branch_frame = branch.sim.state.frame
        for p in tries:
            prog_p, off = self._along_offset(p.at, branch.k)
            if max_drop is not None and not p.finished and self._road_y(prog_p) - p.at[1] > max_drop:
                continue
            sc = self._score_probe(
                p, branch.k, end_k, target_at, target_vel, last, conservative,
                speed_cap=speed_cap, target_cp=target_cp, cp_k=cp_k,
                exit_dir=exit_dir, branch_frame=branch_frame, step_hold=step_hold,
            )
            prev_best = best_by_key.get(p.keys)
            if prev_best is None or sc > prev_best[0]:
                best_by_key[p.keys] = (sc, off, p)
        return [
            (sc, off, bi, key_mask, p)
            for key_mask, (sc, off, p) in best_by_key.items()
        ]

    def _drive_roads(self, k: float, conservative: bool) -> tuple[list[str], str | None]:
        """Select rollout guide roads for continuous beam driving at road point k."""
        orig_road = self._orig_seen(k)
        if conservative:
            roads = [
                self._seen(k, False, pace=SAFE_PACE),
                self._seen(k, False, precision=True),
            ]
            if orig_road is not None:
                roads.insert(0, orig_road)
            return list(dict.fromkeys(roads)), orig_road
        roads = [self._seen(k, True)]
        if orig_road is not None:
            roads.append(orig_road)
            if 'precision' in orig_road:
                roads.append(self._seen(k, False))
        else:
            roads.append(self._seen(k, False))
        return list(dict.fromkeys(roads)), orig_road

    def _drive_leg(
        self, start_sim: Sim, best: int, *, beam: int, hold: int,
        target_cp: int | None = None, start_k: float | None = None,
        cp_k: float | None = None, exit_dir: tuple[float, float] | None = None,
        quiet: bool = False,
    ) -> tuple[Sim | None, list[str], int] | None:
        """Drive continuously from start_sim until target_cp (or finished) with beam search.

        Takes ownership of start_sim and closes it unless returned as the live winning Sim.
        Returns (live_sim_or_None, commands, arrival_frame) if strictly faster than best.
        """
        width = max(2, beam)
        step_hold = hold
        if not self.road:
            start_sim.close()
            return None
        deaths = start_sim.state.deaths
        k0 = start_k if start_k is not None else self._along(start_sim.state.at, 0.0, far=True)
        branches: list[_Branch] = [_Branch(start_sim, [], k0, k0)]
        backups: list[tuple[Sim, list[str], float, int]] = []
        banned: dict[int, set[int]] = {}
        hazard_hits: dict[int, int] = {}
        max_backups = 28
        max_rollbacks = 25  # per sector (resets whenever a new checkpoint is reached)
        backup_gap = 5.0  # road points (~10 units) between healthy milestone backups
        stall_limit = max(STALL_STEPS, int(96 / max(1, step_hold)))
        recover_steps = max(RECOVER_STEPS, int(80 / max(1, step_hold)))
        last_backup_k = k0 - backup_gap
        furthest_k = k0
        best_cp = start_sim.state.checkpoints
        rollbacks = 0
        total_rollbacks = 0
        bridges_used = 0
        recover = 0
        found: tuple[int, float, list[str], Sim | None] | None = None
        end_k = float(len(self.road) - 1)
        zero_vel = (0.0, 0.0, 0.0)
        end_at = self.road[-1]
        saved_beam = self.beam
        self.beam = width

        def leg_reached(st) -> bool:
            if target_cp is None:
                return st.finished
            return st.checkpoints >= target_cp or st.finished

        def win_alignment(st) -> float:
            has_vel = any(abs(v) > 1e-6 for v in st.velocity)
            if exit_dir is not None and has_vel:
                return st.velocity[0] * exit_dir[0] + st.velocity[2] * exit_dir[1]
            return st.speed

        def record_win(win_sim: Sim, win_keys: list[str]) -> None:
            nonlocal found
            align = win_alignment(win_sim.state)
            if found is None:
                better = win_sim.state.frame < best
            else:
                better = (
                    win_sim.state.frame < found[0]
                    or (win_sim.state.frame == found[0] and align > found[1])
                )
            if better:
                if found is not None and found[3] is not None:
                    found[3].close()
                keep = win_sim if target_cp is not None and not win_sim.state.finished else None
                if keep is None:
                    win_sim.close()
                found = (win_sim.state.frame, align, list(win_keys), keep)
            else:
                win_sim.close()

        def do_rollback(fail_k: float) -> bool:
            nonlocal branches, last_backup_k, rollbacks, total_rollbacks, bridges_used, recover, furthest_k
            if not backups or rollbacks >= max_rollbacks:
                return False
            bucket = int(fail_k // 8.0)
            hits = hazard_hits.get(bucket, 0) + 1
            hazard_hits[bucket] = hits
            for b in branches:
                b.sim.close()
            branches = []
            rollbacks += 1
            total_rollbacks += 1
            if hits >= 2:
                # Try bridging the local hazard from before the entrance (10..18 points back)
                # first, falling back to right at the edge (2..0 points back) for chained climbs.
                tried_idx: set[int] = set()
                for rewind_dist in (10.0, 18.0, 2.0, 0.0):
                    cand_idx = None
                    for idx in range(len(backups) - 1, -1, -1):
                        if backups[idx][2] <= fail_k - rewind_dist + 1e-6:
                            cand_idx = idx
                            break
                    if cand_idx is None:
                        cand_idx = 0
                    if cand_idx in tried_idx:
                        continue
                    tried_idx.add(cand_idx)
                    snap_sim, snap_keys, snap_k, _ = backups[cand_idx]
                    bridged = self._bridge_hazard(snap_sim, snap_k, fail_k, deaths)
                    if bridged is not None:
                        win_sim, win_cmds, win_k = bridged
                        for old_sim, _, _, _ in backups[cand_idx:]:
                            old_sim.close()
                        del backups[cand_idx:]
                        new_keys = snap_keys + win_cmds
                        bridges_used += 1
                        if leg_reached(win_sim.state):
                            record_win(win_sim, new_keys)
                            return False
                        furthest_k = max(furthest_k, win_k)
                        # Anchor a backup right after the bridge so later rollbacks don't
                        # undo a successful hazard crossing.
                        backups.append((win_sim.fork(), list(new_keys), win_k, 0))
                        while len(backups) > max_backups:
                            backups.pop(0)[0].close()
                        branches = [_Branch(win_sim, new_keys, win_k, win_k)]
                        last_backup_k = win_k
                        recover = 0
                        return True
            snap_sim, snap_keys, snap_k, bad_key = backups.pop()
            banned.setdefault(len(snap_keys), set()).add(bad_key)
            branches = [_Branch(snap_sim, snap_keys, snap_k, snap_k)]
            last_backup_k = snap_k
            recover = recover_steps
            return True

        try:
            while branches:
                lead = max(branches, key=lambda b: b.k)
                if lead.sim.state.frame >= (found[0] if found else best) - step_hold:
                    break
                scored: list[tuple[tuple[bool, float, float], float, int, int, Probe]] = []
                active_meta: list[tuple[int, _Branch, tuple[int, ...], list[str], str | None, bool, int]] = []
                primary_reqs: list[tuple[Sim, int, int, tuple[int, ...], str]] = []
                drive_after = 96 if width >= 6 else 120
                for bi, branch in enumerate(branches):
                    if not branch.sim.state.ball:
                        # Hidden inside a trafo animation: hold 0 cleanly.
                        p_wait = Probe(
                            0, branch.sim.state.frame + step_hold, deaths,
                            branch.sim.state.checkpoints, False, branch.sim.state.at, 0.0,
                        )
                        scored.append(((False, branch.k, 0.0), 0.0, bi, 0, p_wait))
                        continue
                    conservative = recover > 0
                    roads, orig_road = self._drive_roads(branch.k, conservative)
                    step_ban = banned.get(len(branch.keys), ())
                    cand_keys = tuple(mask for mask in self.keys if mask not in step_ban) or self.keys
                    req_start = len(primary_reqs)
                    for road_ in roads:
                        primary_reqs.append((branch.sim, step_hold, drive_after, cand_keys, road_))
                    active_meta.append((
                        bi, branch, cand_keys, roads, orig_road, conservative, req_start,
                    ))

                primary_out = _probe_many(primary_reqs) if primary_reqs else []
                branch_tries: list[list[Probe]] = []
                fallback_meta: list[tuple[int, int, int]] = []
                fallback_reqs: list[tuple[Sim, int, int, tuple[int, ...], str]] = []
                for idx_m, (bi, branch, cand_keys, roads, orig_road, conservative, req_start) in enumerate(active_meta):
                    tries = [
                        p for r_off in range(len(roads))
                        for p in primary_out[req_start + r_off]
                        if p.deaths == deaths
                    ]
                    branch_tries.append(tries)
                    if not conservative:
                        on_track = sum(
                            1 for p in tries
                            if p.finished or self._road_y(self._along(p.at, branch.k)) - p.at[1] <= 4.0
                        )
                        if on_track < 3:
                            fallback_roads = [
                                self._seen(branch.k, False, pace=SAFE_PACE),
                                self._seen(branch.k, False, precision=True),
                            ]
                            if orig_road is not None:
                                fallback_roads.insert(0, self._seen(branch.k, False))
                            fb_start = len(fallback_reqs)
                            for road_ in fallback_roads:
                                fallback_reqs.append((branch.sim, step_hold, drive_after, cand_keys, road_))
                            fallback_meta.append((idx_m, fb_start, len(fallback_roads)))

                if fallback_reqs:
                    fallback_out = _probe_many(fallback_reqs)
                    for idx_m, fb_start, fb_len in fallback_meta:
                        branch_tries[idx_m].extend(
                            p for r_off in range(fb_len)
                            for p in fallback_out[fb_start + r_off]
                            if p.deaths == deaths
                        )

                for idx_m, (bi, branch, _, _, _, conservative, _) in enumerate(active_meta):
                    self.probes += 1
                    scored.extend(self._score_branch_probes(
                        bi, branch, branch_tries[idx_m], end_k, end_at, zero_vel, True, conservative,
                        speed_cap=0.38, max_drop=4.5,
                        target_cp=target_cp, cp_k=cp_k, exit_dir=exit_dir, step_hold=step_hold,
                    ))

                if not scored:
                    if not do_rollback(lead.k):
                        break
                    continue

                picks = self._pick_beam_candidates(scored)
                lead_bi, lead_key, _ = picks[0]
                lead_parent = branches[lead_bi]
                lead_prog, lead_off = (
                    self._along_offset(lead_parent.sim.state.at, lead_parent.k)
                    if lead_parent.sim.state.ball else (lead_parent.k, 0.0)
                )
                lead_drop = (
                    max(0.0, self._road_y(lead_prog) - lead_parent.sim.state.at[1])
                    if lead_parent.sim.state.ball else 0.0
                )
                if (
                    lead_parent.sim.state.ball
                    and lead_parent.stalled == 0
                    and lead_off <= 3.0
                    and lead_drop <= 2.0
                    and lead_parent.k >= last_backup_k + backup_gap
                    and len(lead_parent.keys) not in banned
                ):
                    backups.append((
                        lead_parent.sim.fork(), list(lead_parent.keys),
                        lead_parent.k, lead_key,
                    ))
                    last_backup_k = lead_parent.k
                    while len(backups) > max_backups:
                        backups.pop(0)[0].close()

                branches = self._advance_beam(branches, picks, step_hold)
                _wait_all([b.sim for b in branches])

                if recover > 0:
                    recover -= 1

                surviving: list[_Branch] = []
                dead_sims: list[Sim] = []
                fail_k = lead_parent.k
                next_branches = branches
                branches = []
                try:
                    for idx_b, branch in enumerate(next_branches):
                        state = branch.sim.receive()
                        if state.deaths != deaths:
                            fail_k = max(fail_k, branch.k)
                            dead_sims.append(branch.sim)
                            continue
                        if leg_reached(state):
                            record_win(branch.sim, branch.keys)
                            continue
                        if state.ball:
                            new_k, new_off = self._along_offset(state.at, branch.k)
                            if self._road_y(new_k) - state.at[1] > 4.5:
                                fail_k = max(fail_k, new_k)
                                dead_sims.append(branch.sim)
                                continue
                            branch.k = new_k
                            if state.checkpoints > best_cp:
                                best_cp = state.checkpoints
                                rollbacks = 0
                            if branch.k > furthest_k:
                                furthest_k = branch.k
                            if branch.k > branch.best_k + 0.35 and new_off <= 4.5:
                                branch.best_k, branch.stalled = branch.k, 0
                            else:
                                branch.stalled += 1
                        if branch.stalled >= stall_limit:
                            fail_k = max(fail_k, branch.k)
                            dead_sims.append(branch.sim)
                            continue
                        surviving.append(branch)
                except BaseException:
                    branches = surviving + next_branches[idx_b:]
                    _close_many(dead_sims)
                    raise
                _close_many(dead_sims)
                branches = surviving
                if found is not None:
                    break
                if not branches:
                    if not do_rollback(fail_k):
                        break
            if found is not None:
                if not quiet:
                    self.log(
                        f'  continuous beam drive (hold={step_hold}, beam={width}): '
                        f'arrives at {found[0]} (saved {best - found[0]} frames, '
                        f'{total_rollbacks} rollbacks, {bridges_used} bridges)'
                    )
                win_frame, _, win_cmds, win_sim = found
                found = None
                return win_sim, win_cmds, win_frame
            if not quiet:
                self.log(
                    f'  continuous beam drive (hold={step_hold}, beam={width}): '
                    f'did not beat {best} (reached {furthest_k:.0f} of {end_k:.0f} points, '
                    f'{total_rollbacks} rollbacks, {bridges_used} bridges)'
                )
            return None
        finally:
            self.beam = saved_beam
            extra = [found[3]] if (found is not None and found[3] is not None) else []
            _close_many(
                [b.sim for b in branches]
                + [snap_sim for snap_sim, _, _, _ in backups]
                + extra
            )

    def _maybe_polish(self, cmds: list[str], frame: int) -> tuple[list[str], int]:
        if not self.multiscale:
            return cmds, frame
        p_cmds, p_frame = self.polish(cmds, frame)
        if p_frame is not None and p_frame < frame:
            return p_cmds, p_frame
        return cmds, frame

    def drive(
        self, best: int, *, beam: int | None = None, hold: int | None = None,
    ) -> tuple[list[str], int] | None:
        """Drive continuously from spawn to finish along self.road with beam search.

        Eliminates mid-sector handoffs to brittle steer commands so speed gains
        compound seamlessly across the entire route using pure arrow-key masks.
        Returns (commands, finish_frame) if it finishes strictly faster than best.
        """
        width = max(2, beam if beam is not None else max(3, self.beam))
        step_hold = hold if hold is not None else self.hold
        if not self.road:
            return None
        res = self._drive_leg(self.start(), best, beam=width, hold=step_hold)
        if res is None:
            return None
        _, cmds, frame = res
        return self._maybe_polish(cmds, frame)

    def drive_sectors(
        self, best: int, cp_frames: list[int], *,
        beam: int | None = None, hold: int | None = None,
        cp_splits: list[int] | None = None,
        cp_positions: list[Point3] | None = None,
    ) -> tuple[list[str], int] | None:
        """Chain continuous beam drive sector-by-sector across checkpoint boundaries.

        Tests a small portfolio of (hold, beam) widths on each sector starting from
        the exact live exit state of the previous sector's winner, keeping the
        fastest sector trajectory (including the incumbent sector when starting from
        the same state) so gains never cancel across sectors.
        """
        if not self.road or not cp_frames:
            return self.drive(best, beam=beam, hold=hold)
        width = max(2, beam if beam is not None else max(3, self.beam))
        step_hold = hold if hold is not None else self.hold
        cur_sim: Sim | None = self.start()
        try:
            first_frame = cur_sim.state.frame
            first_at = cur_sim.state.at
            cur_k = self._along(cur_sim.state.at, 0.0, far=True)
            acc_cmds: list[str] = []
            leg_targets: list[int | None] = list(range(1, len(cp_frames) + 1)) + [None]
            leg_starts = [first_frame] + list(cp_frames)
            leg_ends = list(cp_frames) + [best]
            leg_start_at = [first_at] + (list(cp_positions) if cp_positions else [])
            leg_incumbent: list[list[str]] = []
            if cp_splits and len(cp_splits) == len(cp_frames):
                prev_i = 0
                for split_i in cp_splits:
                    leg_incumbent.append(self.commands[prev_i:split_i])
                    prev_i = split_i
                leg_incumbent.append(self.commands[prev_i:])
            seen_cfg = _sector_configs(step_hold, width)
            cp_ks: list[float | None] = []
            if cp_positions:
                hint_cp = cur_k
                for pos in cp_positions:
                    k_cp = self._along(pos, hint_cp, far=True)
                    cp_ks.append(k_cp)
                    hint_cp = max(hint_cp, k_cp)
            cp_ks.append(None)
            improved_any = False
            for idx, target_cp in enumerate(leg_targets):
                cur_sim.rebase()  # every candidate of this sector descends from here
                base_dur = max(120, leg_ends[idx] - leg_starts[idx])
                leg_limit = best if target_cp is None else (cur_sim.state.frame + base_dur + 180)
                leg_win: tuple[Sim | None, list[str], int, str] | None = None
                cp_k = cp_ks[idx] if idx < len(cp_ks) else None
                exit_dir = self._road_tangent(cp_k) if cp_k is not None else None
                has_push = idx < len(leg_incumbent) and any('push' in cmd for cmd in leg_incumbent[idx])
                start_at = leg_start_at[idx] if idx < len(leg_start_at) else None
                if has_push:
                    inc_res = _replay_or_bridge_incumbent_sector(
                        cur_sim, leg_incumbent[idx], target_cp, start_at,
                    )
                    if inc_res is not None:
                        keep_sim, inc_used, inc_frame = inc_res
                        leg_win = (keep_sim, inc_used, inc_frame, 'push kept')
                else:
                    inc_tried = False
                    # When re-refining from an identical sector start state, seed with the
                    # incumbent sector trajectory so Pass 2 can never regress a winning sector.
                    if (
                        idx < len(leg_incumbent)
                        and start_at is not None
                        and cur_sim.state.frame == leg_starts[idx]
                        and math.dist(cur_sim.state.at, start_at) < 0.05
                    ):
                        inc_tried = True
                        inc_res = _replay_incumbent_sector(cur_sim, leg_incumbent[idx], target_cp)
                        if inc_res is not None:
                            keep_sim, inc_used, inc_frame = inc_res
                            leg_win = (keep_sim, inc_used, inc_frame, 'kept')
                            leg_limit = min(leg_limit, inc_frame)
                    try:
                        for cand_hold, cand_beam in seen_cfg:
                            res = self._drive_leg(
                                cur_sim.fork(), leg_limit,
                                beam=cand_beam, hold=cand_hold,
                                target_cp=target_cp, start_k=cur_k,
                                cp_k=cp_k, exit_dir=exit_dir, quiet=True,
                            )
                            if res is not None:
                                w_sim, w_cmds, w_frame = res
                                if leg_win is not None and leg_win[0] is not None:
                                    leg_win[0].close()
                                leg_win = (w_sim, w_cmds, w_frame, f'hold={cand_hold}, beam={cand_beam}')
                                leg_limit = w_frame
                                improved_any = True
                        if leg_win is None and step_hold < 8 and (8, width) not in seen_cfg:
                            res = self._drive_leg(
                                cur_sim.fork(), leg_limit,
                                beam=width, hold=8,
                                target_cp=target_cp, start_k=cur_k,
                                cp_k=cp_k, exit_dir=exit_dir, quiet=True,
                            )
                            if res is not None:
                                w_sim, w_cmds, w_frame = res
                                leg_win = (w_sim, w_cmds, w_frame, f'hold=8, beam={width}')
                                leg_limit = w_frame
                                improved_any = True
                        if leg_win is None and idx < len(leg_incumbent) and not inc_tried:
                            inc_res = _replay_or_bridge_incumbent_sector(
                                cur_sim, leg_incumbent[idx], target_cp, start_at,
                            )
                            if inc_res is not None:
                                keep_sim, inc_used, inc_frame = inc_res
                                leg_win = (keep_sim, inc_used, inc_frame, 'incumbent fallback')
                    except BaseException:
                        if leg_win is not None and leg_win[0] is not None:
                            leg_win[0].close()
                        raise
                if leg_win is None:
                    self.log(f'  sector-chained beam drive: stalled on sector {idx + 1}')
                    return None
                w_sim, w_cmds, w_frame, tag = leg_win
                if self.multiscale and sum(1 for c in w_cmds if _parse_step(c) is not None) >= 2:
                    polished = self._polish_leg(
                        cur_sim, w_cmds, w_frame, target_cp=target_cp, scales=(4, 2, 1),
                    )
                    if polished is not None:
                        p_sim, p_cmds, p_frame = polished
                        if w_sim is not None:
                            w_sim.close()
                        saved_p = w_frame - p_frame
                        w_sim, w_cmds, w_frame = p_sim, p_cmds, p_frame
                        tag = f'{tag} + polish -{saved_p}f'
                        improved_any = True
                took = w_frame - cur_sim.state.frame
                self.log(
                    f'  sector {idx + 1} beam drive ({tag}): '
                    f'{took} frames (base {base_dur}, total {w_frame})'
                )
                cur_sim.close()
                cur_sim = w_sim
                acc_cmds.extend(w_cmds)
                if cur_sim is None:
                    if w_frame < best and improved_any:
                        self.log(
                            f'  sector-chained beam drive: arrives at {w_frame} '
                            f'(saved {best - w_frame} frames)'
                        )
                        return acc_cmds, w_frame
                    return None
                cur_k = self._along(cur_sim.state.at, cur_k, far=True)
            return None
        finally:
            if cur_sim is not None:
                cur_sim.close()

    def _polish_leg(
        self, start_sim: Sim, leg_cmds: list[str], best_frame: int, *,
        target_cp: int | None = None, scales: tuple[int, ...] = (4, 2, 1),
    ) -> tuple[Sim | None, list[str], int] | None:
        """Multi-scale (4->2->1f) parallel timing-shift & diagonal-apex polish on step runs.

        Evaluates candidate edits in parallel from start_sim without closing start_sim.
        Returns (live_sim_or_None, commands, arrival_frame) if strictly faster than best_frame.
        """
        best_runs = coalesce_steps(leg_cmds)
        if len(best_runs) < 2:
            return None
        best = best_frame
        best_sim: Sim | None = None
        improved = False
        deaths = start_sim.state.deaths

        def reached_fn(st) -> bool:
            if target_cp is None:
                return st.finished
            return st.checkpoints >= target_cp or st.finished

        try:
            for delta in scales:
                cur_sim = start_sim.fork()
                try:
                    idx = 0
                    while idx + 1 < len(best_runs):
                        if isinstance(cur_sim, PoolSim) and cur_sim.pool.workers > 8:
                            groups: list[tuple[int, list[str], list[list[str]]]] = []
                            total_tails = 0
                            for off in range(4):
                                if idx + off + 1 >= len(best_runs):
                                    break
                                if off > 0 and _parse_step(best_runs[idx + off - 1]) is None:
                                    break
                                cands_off = _boundary_candidates(
                                    best_runs, idx + off, delta, diagonal=self.diagonal,
                                )
                                if off > 0 and total_tails + len(cands_off) > cur_sim.pool.workers:
                                    break
                                groups.append((off, best_runs[idx : idx + off], cands_off))
                                total_tails += len(cands_off)
                            if len(groups) > 1 and total_tails > 0:
                                all_entries: list[tuple[int, list[str], list[str]]] = []
                                group_slices: list[tuple[int, int, int]] = []
                                max_f = best - 1 - cur_sim.state.frame
                                for off, prefix, cands_off in groups:
                                    start_pos = len(all_entries)
                                    for cand in cands_off:
                                        full_tail = prefix + cand
                                        probed, _ = _clamp_tail_for_probe(full_tail, max_f)
                                        if probed:
                                            all_entries.append((off, full_tail, probed))
                                    group_slices.append((off, start_pos, len(all_entries)))
                                states = (
                                    cur_sim.pool.probe_commands_many(
                                        [(cur_sim, probed) for _, _, probed in all_entries]
                                    )
                                    if all_entries
                                    else []
                                )
                                def advance_cur(step_slice: list[str], more_after: bool) -> bool:
                                    if len(step_slice) > 1 and more_after:
                                        st = cur_sim.run_many(step_slice)
                                        return (
                                            st.deaths != deaths
                                            or st.finished
                                            or (target_cp is not None and st.checkpoints >= target_cp)
                                        )
                                    for cmd in step_slice:
                                        st = cur_sim.run(cmd)
                                        if (
                                            st.deaths != deaths
                                            or st.finished
                                            or (target_cp is not None and st.checkpoints >= target_cp)
                                        ):
                                            return True
                                    return False

                                advanced = False
                                broke = False
                                for off, g_start, g_end in group_slices:
                                    reaching_tails = [
                                        all_entries[k][1]
                                        for k in range(g_start, g_end)
                                        if reached_fn(states[k])
                                    ]
                                    if not reaching_tails:
                                        continue
                                    results, win_idx, win_sim, win_used = self._eval_tails(
                                        cur_sim, reaching_tails, target_cp=target_cp,
                                        frame_limit=best, keep_best_sim=(target_cp is not None),
                                    )
                                    if win_idx is not None:
                                        win_frame = results[win_idx]
                                        assert win_frame is not None and win_frame < best
                                        if best_sim is not None:
                                            best_sim.close()
                                        best = win_frame
                                        best_sim = win_sim
                                        best_runs = best_runs[:idx] + reaching_tails[win_idx][:win_used]
                                        improved = True
                                        step_slice = best_runs[idx : min(len(best_runs), idx + off + 1)]
                                        broke = advance_cur(step_slice, idx + off + 1 < len(best_runs))
                                        idx += off + 1
                                        advanced = True
                                        break
                                if broke:
                                    break
                                if not advanced:
                                    step_slice = best_runs[idx : idx + len(groups)]
                                    broke = advance_cur(step_slice, idx + len(groups) < len(best_runs))
                                    idx += len(groups)
                                    if broke:
                                        break
                                continue
                        cands = _boundary_candidates(
                            best_runs, idx, delta, diagonal=self.diagonal,
                        )
                        if cands:
                            results, win_idx, win_sim, win_used = self._eval_tails(
                                cur_sim, cands, target_cp=target_cp,
                                frame_limit=best, keep_best_sim=(target_cp is not None),
                            )
                            if win_idx is not None:
                                win_frame = results[win_idx]
                                assert win_frame is not None and win_frame < best
                                if best_sim is not None:
                                    best_sim.close()
                                best = win_frame
                                best_sim = win_sim
                                # Keep best_runs[:idx] intact so cur_sim stays aligned with idx,
                                # and truncate the winning tail at win_used so no unexecuted
                                # post-checkpoint commands leak into the next sector.
                                best_runs = best_runs[:idx] + cands[win_idx][:win_used]
                                improved = True
                        if idx >= len(best_runs):
                            break
                        st = cur_sim.run(best_runs[idx])
                        if st.deaths != deaths or st.finished:
                            break
                        if target_cp is not None and st.checkpoints >= target_cp:
                            break
                        idx += 1
                finally:
                    cur_sim.close()
                best_runs = coalesce_steps(best_runs)
            if not improved:
                return None
            return best_sim, best_runs, best
        except BaseException:
            if best_sim is not None:
                best_sim.close()
            raise

    def polish(
        self, commands: list[str] | None = None, best: int | None = None, *,
        scales: tuple[int, ...] = (4, 2, 1),
    ) -> tuple[list[str], int | None]:
        """Run end-to-end multi-scale (4->2->1f) key-timing & diagonal-apex polish."""
        seq = list(self.commands if commands is None else commands)
        start_sim = self.start()
        try:
            if best is None:
                probe_sim = start_sim.fork()
                try:
                    deaths = probe_sim.state.deaths
                    for cmd in seq:
                        st = probe_sim.run(cmd)
                        if st.deaths != deaths:
                            return seq, None
                        if st.finished:
                            best = st.frame
                            break
                finally:
                    probe_sim.close()
                if best is None:
                    return seq, None
            start_sim.rebase()
            res = self._polish_leg(start_sim, seq, best, target_cp=None, scales=scales)
            if res is None:
                return seq, best
            w_sim, polished_cmds, polished_frame = res
            if w_sim is not None:
                w_sim.close()
            self.log(
                f'  multiscale polish ({scales}): arrives at {polished_frame} '
                f'(saved {best - polished_frame} frames)'
            )
            return polished_cmds, polished_frame
        finally:
            start_sim.close()

    def _trace_route(
        self,
    ) -> tuple[int | None, list[bool], list[int], list[int], list[Point3]]:
        """Replay self.commands once to build self.road, steer guides, and checkpoint metadata."""
        trace = self.work / 'refine.csv'
        sim = self.start(trace=trace)
        try:
            first, absorbable, spans = sim.state.frame, [], []
            cp_frames: list[int] = []
            cp_splits: list[int] = []
            cp_positions: list[Point3] = []
            for idx_cmd, command in enumerate(self.commands):
                before = sim.state
                after = sim.run(command)
                spans.append((before.at, after.at, command))
                if after.checkpoints > before.checkpoints:
                    cp_frames.append(after.frame)
                    cp_splits.append(idx_cmd + 1)
                    cp_positions.append(after.at)
                absorbable.append(
                    idle_settle(command)
                    and bool(before.ball) and before.ball == after.ball
                    and before.checkpoints == after.checkpoints
                    and before.deaths == after.deaths
                    and not after.finished
                )
            best, ended = (sim.state.frame if sim.state.finished else None), sim.state.frame
        finally:
            sim.close()
        if best is None:
            return None, absorbable, cp_frames, cp_splits, cp_positions
        self.road = road(places(trace), first, ended)
        self._build_steer_guides(spans)
        self.guide_spans = list(spans)
        if (
            self.guide_commands is not None
            and len(self.steer_guides) * 2 < sum(
                1 for c in self.guide_commands if c.startswith('steer ')
            )
        ):
            # Preserve proven outer-line steer guides across multi-pass refinement
            # after Pass 1 has replaced most steer commands with step commands.
            if self._initial_guide_spans:
                saved_spans = self.cmd_spans
                self._build_steer_guides(self._initial_guide_spans)
                self.cmd_spans = saved_spans
                self.guide_spans = list(self._initial_guide_spans)
            else:
                gsim = self.start(trace=self.work / 'refine_guide.csv')
                try:
                    gspans = []
                    for gcmd in self.guide_commands:
                        gb = gsim.state
                        ga = gsim.run(gcmd)
                        gspans.append((gb.at, ga.at, gcmd))
                    saved_spans = self.cmd_spans
                    self._build_steer_guides(gspans)
                    self.cmd_spans = saved_spans
                    self.guide_spans = list(gspans)
                finally:
                    gsim.close()
        return best, absorbable, cp_frames, cp_splits, cp_positions

    def run(self) -> tuple[list[str], int | None]:
        """The commands with their stretches of plain steering made quicker
        where the way still arrives, sooner; and the frame it arrives at
        (None if the way given does not arrive)."""
        best, absorbable, cp_frames, cp_splits, cp_positions = self._trace_route()
        if best is None:
            return self.commands, None
        if self.beam >= 2:
            has_push = any('push' in cmd for cmd in self.commands)
            driven = (
                self.drive_sectors(
                    best, cp_frames, cp_splits=cp_splits, cp_positions=cp_positions,
                )
                if cp_frames
                else (None if has_push else self.drive(best))
            )
            if driven is None and cp_frames and self.hold >= 8 and not has_push:
                driven = self.drive(best)
            if driven is not None:
                return driven
            if sum(c.startswith('step ') for c in self.commands) > len(self.commands) // 2:
                return self.commands, best
        cmds, frame = self._refine_stretches(absorbable, best)
        if cmds != self.commands:
            cmds, frame = self._maybe_polish(cmds, frame)
        return cmds, frame

    def _refine_stretches(self, absorbable: list[bool], best: int) -> tuple[list[str], int]:
        """Fallback stretch-by-stretch beam refinement with seam handoffs and bisection."""
        stretches = find_stretches(self.commands, absorbable)
        owned: dict[str, Sim | None] = {'sim': self.start(), 'as_is': None, 'start': None}
        try:
            return self._refine_stretches_loop(stretches, best, owned)
        finally:
            for handle in owned.values():
                if handle is not None:
                    try:
                        handle.close()
                    except Exception:
                        pass

    def _refine_stretches_loop(
        self, stretches: dict[int, int], best: int, owned: dict[str, Sim | None],
    ) -> tuple[list[str], int]:
        sim = owned['sim']
        assert sim is not None
        out: list[str] = []
        k, n, gained = 0.0, 0, 0
        pending: list[tuple[int, int, int]] = []
        while n < len(self.commands) or pending:
            if not pending:
                if n not in stretches:
                    sim.run(self.commands[n])
                    out.append(self.commands[n])
                    n += 1
                    continue
                pending.append((n, stretches[n], 0))
                n = stretches[n]
            seg_start, seg_end, depth = pending.pop(0)
            was, rest = self.commands[seg_start:seg_end], self.commands[seg_end:]
            sim.rebase()  # every branch of this stretch descends from here
            as_is, ends, cmd_frames = sim.fork(), [], []
            owned['as_is'] = as_is
            seg_began = sim.state.frame
            for command in was:
                st = as_is.run(command)
                ends.append(self._along(st.at, ends[-1] if ends else k, far=True))
                cmd_frames.append(st.frame - seg_began)
            took, last = as_is.state.frame - seg_began, as_is.state.finished
            target_at, target_vel = as_is.state.at, as_is.state.velocity
            k0 = k = self._along(sim.state.at, k)
            began, deaths = sim.state.frame, sim.state.deaths
            start = sim.fork() if took >= LEAST else None
            owned['start'] = start
            hand_indices = [len(was) - 1]
            if len(was) > 2:
                hand_indices.insert(0, len(was) - 2)
            hand_start = max(
                ends[hand_indices[0] - 1] if hand_indices[0] > 0 else k0,
                ends[-1] - HAND,
            )
            found: tuple[int, list[str], list[str]] | None = None
            why, handed = 'ran out of frames', []
            backups: list[tuple[Sim, list[str], float, int]] = []
            banned: dict[int, set[int]] = {}
            rollbacks = 0
            recover = 0
            branches: list[_Branch] = [_Branch(sim, [], k, k)]
            owned['sim'] = None  # owned by branches until the stretch finishes
            last_k = k
            last_steps = 0

            def try_handoff(branch: _Branch, at_end: bool, extra_backs: list[int] | None = None) -> None:
                nonlocal found
                tails: list[list[str]] = []
                tail_parts: list[list[str]] = []
                seen_tails: set[tuple[str, ...]] = set()

                def add_tail(prefix: list[str]) -> None:
                    sig = tuple(prefix)
                    if sig in seen_tails:
                        return
                    seen_tails.add(sig)
                    tail_parts.append(prefix)
                    tails.append(prefix + rest)

                for back in hand_indices:
                    if (
                        at_end
                        or branch.k >= (ends[back - 1] if back > 0 else k0) - 2.0
                        or branch.k >= ends[-1] - HAND
                    ):
                        add_tail(was[back:])
                for back in (extra_backs or ()):
                    if 0 < back < len(was):
                        add_tail(was[back:])
                if math.dist(branch.sim.state.at, target_at) < NEAR:
                    add_tail([])
                for bridge in self._seam_bridges(branch.sim.state.at, ends[-1], target_at, rest):
                    add_tail(bridge)
                if not tails:
                    return
                results = self._arrives_many(
                    branch.sim, tails, frame_limit=(found[0] if found else best),
                )
                handed.extend(results)
                for arrives, prefix in zip(results, tail_parts):
                    if arrives is not None and arrives < (found[0] if found else best):
                        found = (arrives, list(branch.keys), prefix)

            def close_branches(items: list[_Branch]) -> None:
                for b in items:
                    b.sim.close()

            def rollback(reason: str) -> bool:
                nonlocal branches, rollbacks, recover, why
                if not backups or rollbacks >= MAX_ROLLBACKS:
                    why = reason
                    return False
                snap_sim, snap_keys, snap_k, bad_key = backups.pop()
                banned.setdefault(len(snap_keys), set()).add(bad_key)
                close_branches(branches)
                branches = [_Branch(snap_sim, snap_keys, snap_k, snap_k)]
                rollbacks += 1
                recover = RECOVER_STEPS
                return True

            try:
                while start is not None and branches:
                    lead = max(branches, key=lambda b: b.k)
                    last_k = max(last_k, lead.k)
                    last_steps = len(lead.keys)
                    if lead.sim.state.frame - began >= took - self.hold:
                        break
                    conservative = recover > 0
                    # Score all 9 keys across every active beam branch in one batched RPC.
                    scored: list[tuple[tuple[bool, float, float], float, int, int, Probe]] = []
                    stretch_meta: list[tuple[int, _Branch, tuple[int, ...], int, int, int]] = []
                    primary_reqs: list[tuple[Sim, int, int, tuple[int, ...], str]] = []
                    for bi, branch in enumerate(branches):
                        at = next((q for q, e in enumerate(ends) if e > branch.k + 1), len(was) - 1)
                        in_seam = not last and ends[-1] - branch.k <= SEAM_ZONE / APART
                        after = min(
                            AFTER,
                            max(MIN_AFTER, int(max(0.0, ends[-1] - branch.k) * APART / 0.25) + 24),
                        ) if not last else AFTER
                        if conservative:
                            roads = [self._seen(branch.k, False, pace=SAFE_PACE)]
                        else:
                            roads = [self._seen(branch.k, True), self._seen(branch.k, False)]
                        if in_seam:
                            roads.append(self._seam_road(ends[-1], target_at, rush=True))
                        if was[at].startswith('steer') and not (conservative and 'rush' in was[at]):
                            roads.append(was[at].split(' ', 3)[3])
                        roads = list(dict.fromkeys(roads))
                        step_ban = banned.get(len(branch.keys), ())
                        cand_keys = tuple(mask for mask in self.keys if mask not in step_ban) or self.keys
                        req_start = len(primary_reqs)
                        for road_ in roads:
                            primary_reqs.append((branch.sim, self.hold, after, cand_keys, road_))
                        stretch_meta.append((bi, branch, cand_keys, after, req_start, len(roads)))

                    primary_out = _probe_many(primary_reqs) if primary_reqs else []
                    branch_tries: list[list[Probe]] = []
                    fb_meta: list[tuple[int, int]] = []
                    fb_reqs: list[tuple[Sim, int, int, tuple[int, ...], str]] = []
                    for idx_m, (bi, branch, cand_keys, after, req_start, n_roads) in enumerate(stretch_meta):
                        tries = [
                            p for r_off in range(n_roads)
                            for p in primary_out[req_start + r_off]
                            if p.deaths == deaths
                        ]
                        branch_tries.append(tries)
                        if len(tries) < 3 and not conservative:
                            fb_meta.append((idx_m, len(fb_reqs)))
                            fb_reqs.append((
                                branch.sim, self.hold, after, cand_keys,
                                self._seen(branch.k, False, pace=SAFE_PACE),
                            ))

                    if fb_reqs:
                        fb_out = _probe_many(fb_reqs)
                        for idx_m, fb_idx in fb_meta:
                            branch_tries[idx_m].extend(
                                p for p in fb_out[fb_idx] if p.deaths == deaths
                            )

                    for idx_m, (bi, branch, _, _, _, _) in enumerate(stretch_meta):
                        self.probes += 1
                        scored.extend(self._score_branch_probes(
                            bi, branch, branch_tries[idx_m], ends[-1], target_at, target_vel,
                            last, conservative,
                        ))

                    if not scored:
                        at = next((q for q, e in enumerate(ends) if e > lead.k + 1), len(was) - 1)
                        if at > 0 and lead.sim.state.frame - began < cmd_frames[at - 1] - self.hold:
                            try_handoff(lead, False, extra_backs=[at])
                        if rollback('every choice lost the ball'):
                            continue
                        break

                    picks = self._pick_beam_candidates(scored)
                    # Save a periodic rollback checkpoint from the lead pick's parent.
                    lead_bi, lead_key, _ = picks[0]
                    lead_parent = branches[lead_bi]
                    if len(lead_parent.keys) % BACKUP_EVERY == 0:
                        backups.append((
                            lead_parent.sim.fork(), list(lead_parent.keys),
                            lead_parent.k, lead_key,
                        ))
                        while len(backups) > BACKUPS:
                            backups.pop(0)[0].close()

                    branches = self._advance_beam(
                        branches, picks, self.hold, bump_handoff=True,
                    )
                    _wait_all([b.sim for b in branches])

                    if recover > 0:
                        recover -= 1

                    surviving: list[_Branch] = []
                    finished_early = False
                    reached_end = False
                    next_branches = branches
                    branches = []
                    try:
                        for idx_b, branch in enumerate(next_branches):
                            state = branch.sim.receive()
                            if state.deaths != deaths:
                                branch.sim.close()
                                continue
                            branch.k = self._along(state.at, branch.k)
                            if branch.k > branch.best_k + 0.5:
                                branch.best_k, branch.stalled = branch.k, 0
                            else:
                                branch.stalled += 1
                            if state.finished:
                                if state.frame < (found[0] if found else best):
                                    found = (state.frame, list(branch.keys), [])
                                finished_early = True
                                branch.sim.close()
                                continue
                            at_end = not last and (
                                branch.k >= ends[-1] - 0.5
                                or math.dist(state.at, target_at) < 4.0
                            )
                            if not last and (
                                at_end
                                or (branch.k >= hand_start and branch.steps_since_handoff >= HANDOFF_EVERY)
                            ):
                                try_handoff(branch, at_end)
                                branch.steps_since_handoff = 0
                            if at_end:
                                reached_end = True
                                branch.sim.close()
                                continue
                            if branch.stalled >= STALL_STEPS:
                                branch.sim.close()
                                continue
                            surviving.append(branch)
                    except BaseException:
                        branches = surviving + next_branches[idx_b:]
                        raise

                    branches = surviving
                    if finished_early:
                        break
                    if not branches:
                        if reached_end:
                            why = 'reached its end'
                            break
                        if rollback('lost the ball'):
                            continue
                        break
            finally:
                close_branches(branches)
                branches = []
                for snap_sim, _, _, _ in backups:
                    snap_sim.close()
                backups.clear()

            if found is None and depth < MAX_SPLIT_DEPTH and took >= SPLIT_AT and len(was) >= 2:
                half = took / 2.0
                mid = min(
                    range(1, len(was)),
                    key=lambda idx: abs(cmd_frames[idx - 1] - half),
                )
                as_is.close()
                owned['as_is'] = None
                assert start is not None
                sim, owned['sim'], owned['start'] = start, start, None
                k = k0
                pending.insert(0, (seg_start + mid, seg_end, depth + 1))
                pending.insert(0, (seg_start, seg_start + mid, depth + 1))
                continue
            if found is None:
                sim, owned['sim'], owned['as_is'], taken = as_is, as_is, None, was
                if start is not None:
                    start.close()
                    owned['start'] = None
            else:
                as_is.close()
                owned['as_is'] = None
                assert start is not None
                sim, owned['sim'], owned['start'], taken = start, start, None, found[1] + found[2]
                for command in taken:
                    sim.run(command)
                gained += best - found[0]
                best = found[0]
            if took >= LEAST:
                self.log(
                    f'    stretch of {took} frames from {began}: '
                    + (
                        f'{sim.state.frame - began} now' if found else
                        f'kept ({why} at {last_k - k0:.0f} of {ends[-1] - k0:.0f} points, '
                        f'{last_steps * self.hold} frames; handed back: {handed})'
                    )
                )
            out += taken
            k = self._along(sim.state.at, k, far=True)
        sim.close()
        owned['sim'] = None
        self.log(f'  refined: {gained} frames gained with {self.probes} choices; arrives at {best}')
        return out, best
