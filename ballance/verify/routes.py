"""Phase 2A 3D route & 4-class decoy verifier bound to finalized .nmo SHA-256.

Verifies planned probes from `routes_witness.json` against live IVP traces
(or synthetic traces in negative-control unit tests), enforcing:
  - Strict `.nmo` SHA-256 binding (rejects stale or cross-artifact evidence)
  - Ordered 3D cross-section plane crossings (X, Y, Z + ball kind)
  - Forbidden anti-aliasing sections (two winning witnesses cannot share one path)
  - Non-vacuous 3-state verdicts (`PASS`, `FAIL`/`BREACHED`, `INCONCLUSIVE`)
    across `main`, `alt_main`, `decoy_deadend`, `decoy_trap`, `decoy_loopback`,
    and dual-state same-door `decoy_gate`.
"""

from __future__ import annotations

import csv
import hashlib
import math
import os
import re
import shutil
import subprocess
import tempfile
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from ..core.nmo import Nmo
from ..game.measures import BALL_RADIUS
from . import harness

VERDICT_PASS = 'PASS'
VERDICT_FAIL = 'FAIL'
VERDICT_BREACHED = 'BREACHED'
VERDICT_INCONCLUSIVE = 'INCONCLUSIVE'

_BALL_NORMALIZE = {
    'Ball_Wood': 'Wood',
    'Wood': 'Wood',
    'Ball_Stone': 'Stone',
    'Stone': 'Stone',
    'Ball_Paper': 'Paper',
    'Paper': 'Paper',
}
_EVENTS_RE = re.compile(r'^\[(\d+)\]\s+Send Message#\d+ sends "([^"]+)" to (All_Gameplay|All_Sound)')


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with Path(path).open('rb') as fh:
        for chunk in iter(lambda: fh.read(65536), b''):
            h.update(chunk)
    return h.hexdigest()


def normalize_ball(name: str | None) -> str:
    if not name:
        return ''
    return _BALL_NORMALIZE.get(name, name)


@dataclass
class RouteRunTrace:
    """Observed IVP execution trace bound to a specific .nmo SHA-256."""

    nmo_sha256: str
    # (frame, ball_kind, x, y, z)
    ball_trace: list[tuple[int, str, float, float, float]] = field(default_factory=list)
    # (frame, up, down, left, right)
    steer_inputs: list[tuple[int, int, int, int, int]] = field(default_factory=list)
    checkpoints: list[int] = field(default_factory=list)
    falls: list[int] = field(default_factory=list)
    finished_frame: int | None = None
    last_frame: int = 0
    latch_states: dict[str, str] = field(default_factory=dict)

    def inputs_by_frame(self) -> dict[int, tuple[int, int, int, int]]:
        return {fr: (u, d, l, r) for fr, u, d, l, r in self.steer_inputs}


def run_route_probe_ivp(
    nmo_path: Path,
    waypoints: list[list[float]] | list[tuple[float, ...]],
    *,
    frames: int = 4000,
    nmo_bin: Path,
    game_dir: Path,
    data_dir: Path | None = None,
    start_frame: int = 320,
    latch_states: dict[str, str] | None = None,
    native_waypoints: bool = False,
) -> RouteRunTrace:
    """Run `nmo_path` headless in libnmo + libivp along waypoints and return a SHA-256-bound trace."""
    nmo_path = Path(nmo_path).resolve()
    digest = sha256_file(nmo_path)
    base = harness.ensure(Nmo(str(nmo_bin)))
    if data_dir is None:
        data_dir = Path(__file__).resolve().parents[3] / 'data'

    with tempfile.TemporaryDirectory(prefix='route-probe-') as tmp:
        work = Path(tmp)
        shutil.copyfile(nmo_path, work / 'Level_01.NMO')
        steer_csv = work / 'steer.csv'
        if native_waypoints:
            from .play import steer_text

            steer_str = steer_text([list(wp) for wp in waypoints])
        else:
            # Waypoints may be 2D [x, z] or 3D [x, y, z]
            wp_parts: list[str] = []
            for wp in waypoints:
                if len(wp) >= 3:
                    wp_parts.append(f'{float(wp[0]):g},{float(wp[2]):g}')
                else:
                    wp_parts.append(f'{float(wp[0]):g},{float(wp[1]):g}')
            steer_str = ';'.join(wp_parts)
        env = {**os.environ, 'NMO_DATA_DIR': str(data_dir)}
        cmd = [
            str(nmo_bin),
            'behavior',
            'run',
            '--physics',
            'ivp',
            '--write',
            str(work),
            '--path',
            str(game_dir),
            '-n',
            str(frames),
            '--steer',
            f'{steer_str}@{start_frame}',
            '--steer-object',
            'Ball_Wood,Ball_Stone,Ball_Paper',
            '--steer-log',
            str(steer_csv),
            str(base),
        ]
        proc = subprocess.run(
            cmd,
            cwd=game_dir,
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            check=False,
        )
        if proc.returncode != 0:
            raise RuntimeError(f'IVP run failed (rc={proc.returncode}):\n{proc.stdout[-1500:]}')

        checkpoints_set: set[int] = set()
        falls_set: set[int] = set()
        finished_frame: int | None = None
        for line in proc.stdout.splitlines():
            m = _EVENTS_RE.match(line)
            if not m:
                continue
            fr, ev = int(m.group(1)), m.group(2)
            if ev == 'Checkpoint reached':
                checkpoints_set.add(fr)
            elif ev == 'Ball Off':
                falls_set.add(fr)
            elif ev == 'Level_Finish' and finished_frame is None:
                finished_frame = fr
        checkpoints = sorted(checkpoints_set)
        falls = sorted(falls_set)

        ball_trace: list[tuple[int, str, float, float, float]] = []
        steer_inputs: list[tuple[int, int, int, int, int]] = []
        if steer_csv.is_file():
            with steer_csv.open(encoding='utf-8', newline='') as fh:
                for row in csv.DictReader(fh):
                    fr = int(row['frame'])
                    bkind = normalize_ball(
                        row.get('object_name') or row.get('object') or row.get('ball') or ''
                    )
                    x, y, z = float(row['x']), float(row['y']), float(row['z'])
                    ball_trace.append((fr, bkind, x, y, z))
                    up = int(row.get('up') or 0)
                    down = int(row.get('down') or 0)
                    left = int(row.get('left') or 0)
                    right = int(row.get('right') or 0)
                    steer_inputs.append((fr, up, down, left, right))

        last_frame = ball_trace[-1][0] if ball_trace else 0
        return RouteRunTrace(
            nmo_sha256=digest,
            ball_trace=ball_trace,
            steer_inputs=steer_inputs,
            checkpoints=checkpoints,
            falls=falls,
            finished_frame=finished_frame,
            last_frame=last_frame,
            latch_states=dict(latch_states or {}),
        )


def detect_section_crossings(
    ball_trace: list[tuple[int, str, float, float, float]],
    sections: list[dict[str, Any]],
) -> list[dict[str, Any]]:
    """Detect exact 3D oriented cross-section plane crossings in chronological order."""
    if len(ball_trace) < 2 or not sections:
        return []
    events: list[dict[str, Any]] = []
    for sec in sections:
        sid = sec['section_id']
        cx, cy, cz = (float(v) for v in sec['center'])
        nx, _, nz = (float(v) for v in sec['normal'])
        nlen = math.hypot(nx, nz)
        if nlen <= 1e-9:
            continue
        nx, nz = nx / nlen, nz / nlen
        tx, tz = -nz, nx
        hw = float(sec.get('half_width', 3.5))
        y_min = float(sec.get('y_min', cy - 1.5))
        y_max = float(sec.get('y_max', cy + 5.5))

        for (f0, b0, x0, y0, z0), (f1, b1, x1, y1, z1) in zip(ball_trace, ball_trace[1:]):
            d0 = (x0 - cx) * nx + (z0 - cz) * nz
            d1 = (x1 - cx) * nx + (z1 - cz) * nz
            direction = 0
            if d0 <= 0.0 < d1:
                direction = +1
            elif d0 >= 0.0 > d1:
                direction = -1
            if direction == 0:
                continue
            denom = d1 - d0
            t = 0.0 if abs(denom) <= 1e-12 else max(0.0, min(1.0, -d0 / denom))
            ix = x0 + (x1 - x0) * t
            iy = y0 + (y1 - y0) * t
            iz = z0 + (z1 - z0) * t
            lat = (ix - cx) * tx + (iz - cz) * tz
            if abs(lat) <= hw and y_min <= iy <= y_max:
                events.append(
                    {
                        'section_id': sid,
                        'frame': f1,
                        'direction': direction,
                        'ball_kind': normalize_ball(b1 or b0),
                        'pos': [round(ix, 3), round(iy, 3), round(iz, 3)],
                    }
                )
    events.sort(key=lambda e: (e['frame'], e['section_id']))
    return events


def _check_sha_binding(trace: RouteRunTrace, expected_sha: str | None) -> str | None:
    if expected_sha is None:
        return None
    if not trace.nmo_sha256:
        return 'missing nmo_sha256 on observed trace'
    if trace.nmo_sha256 != expected_sha:
        return f'stale or mismatched nmo_sha256 ({trace.nmo_sha256[:12]} != {expected_sha[:12]})'
    return None


def evaluate_winning_route(
    probe: dict[str, Any],
    trace: RouteRunTrace,
    *,
    expected_nmo_sha256: str | None = None,
) -> dict[str, Any]:
    """Evaluate a `main` or `alt_main` winning route against ordered 3D sections & forbidden sections."""
    pid = probe['probe_id']
    sha_err = _check_sha_binding(trace, expected_nmo_sha256)
    if sha_err:
        return {'probe_id': pid, 'role': probe['role'], 'verdict': VERDICT_FAIL, 'reason': sha_err}
    if len(trace.ball_trace) < 2:
        return {
            'probe_id': pid,
            'role': probe['role'],
            'verdict': VERDICT_INCONCLUSIVE,
            'reason': 'empty or single-frame ball trace',
        }

    req_secs = probe.get('required_sections') or []
    forb_secs = probe.get('forbidden_sections') or []
    all_secs = list(req_secs) + list(forb_secs)
    crossings = detect_section_crossings(trace.ball_trace, all_secs)

    forb_ids = {s['section_id'] for s in forb_secs}
    forb_hits = [e for e in crossings if e['section_id'] in forb_ids]
    if forb_hits:
        return {
            'probe_id': pid,
            'role': probe['role'],
            'verdict': VERDICT_FAIL,
            'reason': f'witness crossed forbidden section(s) (route aliasing): {[h["section_id"] for h in forb_hits[:4]]}',
            'crossings': crossings,
        }

    # Verify strict ordered subsequence of required_sections (direction == +1, matching expected_ball)
    matched: list[dict[str, Any]] = []
    cursor = 0
    for req in req_secs:
        rid = req['section_id']
        exp_ball = normalize_ball(req.get('expected_ball'))
        found = None
        while cursor < len(crossings):
            ev = crossings[cursor]
            cursor += 1
            if ev['section_id'] == rid and ev['direction'] == +1:
                if exp_ball and ev['ball_kind'] != exp_ball:
                    return {
                        'probe_id': pid,
                        'role': probe['role'],
                        'verdict': VERDICT_FAIL,
                        'reason': f'section {rid} crossed as {ev["ball_kind"]!r}, expected {exp_ball!r}',
                        'crossings': crossings,
                    }
                found = ev
                break
        if found is None:
            return {
                'probe_id': pid,
                'role': probe['role'],
                'verdict': VERDICT_FAIL,
                'reason': f'missing ordered 3D crossing of required section {rid!r}',
                'crossings': crossings,
            }
        matched.append(found)

    if trace.falls:
        return {
            'probe_id': pid,
            'role': probe['role'],
            'verdict': VERDICT_FAIL,
            'reason': f'route suffered {len(trace.falls)} fall(s) at frames {trace.falls[:5]}',
            'crossings': matched,
        }

    exp_cps = probe.get('expected_checkpoints') or []
    if len(trace.checkpoints) != len(exp_cps):
        return {
            'probe_id': pid,
            'role': probe['role'],
            'verdict': VERDICT_FAIL,
            'reason': f'checkpoint count mismatch: triggered {len(trace.checkpoints)}, expected {len(exp_cps)}',
            'crossings': matched,
            'checkpoints': trace.checkpoints,
        }

    if probe.get('expect_finish', True):
        max_frames = int(probe.get('max_frames', 8000))
        if trace.finished_frame is None:
            return {
                'probe_id': pid,
                'role': probe['role'],
                'verdict': VERDICT_FAIL,
                'reason': 'route did not reach Level_Finish',
                'crossings': matched,
            }
        if trace.finished_frame > max_frames:
            return {
                'probe_id': pid,
                'role': probe['role'],
                'verdict': VERDICT_FAIL,
                'reason': f'finish frame {trace.finished_frame} exceeded max_frames {max_frames}',
                'crossings': matched,
            }

    return {
        'probe_id': pid,
        'role': probe['role'],
        'verdict': VERDICT_PASS,
        'nmo_sha256': trace.nmo_sha256,
        'finished_frame': trace.finished_frame,
        'checkpoints': trace.checkpoints,
        'falls': trace.falls,
        'crossings': matched,
    }


def evaluate_decoy_deadend(
    probe: dict[str, Any],
    trace: RouteRunTrace,
    *,
    expected_nmo_sha256: str | None = None,
) -> dict[str, Any]:
    """Verify decoy_deadend: entry -> disjoint terminal region -> return, 0 falls, 0 OOB end-wall breach."""
    pid = probe['probe_id']
    sha_err = _check_sha_binding(trace, expected_nmo_sha256)
    if sha_err:
        return {'probe_id': pid, 'role': 'decoy_deadend', 'verdict': VERDICT_FAIL, 'reason': sha_err}
    if len(trace.ball_trace) < 2:
        return {'probe_id': pid, 'role': 'decoy_deadend', 'verdict': VERDICT_INCONCLUSIVE, 'reason': 'empty trace'}

    c = probe['contract']
    entry_sec = c['entry_section']
    ret_sec = c['return_section']
    oob_sec = c['end_wall_oob_section']
    term = c['terminal_region']

    crossings = detect_section_crossings(trace.ball_trace, [entry_sec, ret_sec, oob_sec])
    oob_hits = [e for e in crossings if e['section_id'] == oob_sec['section_id'] and e['direction'] == +1]
    if oob_hits:
        return {
            'probe_id': pid,
            'role': 'decoy_deadend',
            'verdict': VERDICT_BREACHED,
            'reason': f'ball breached past dead-end wall at frame {oob_hits[0]["frame"]} pos={oob_hits[0]["pos"]}',
            'crossings': crossings,
        }

    if trace.falls:
        return {
            'probe_id': pid,
            'role': 'decoy_deadend',
            'verdict': VERDICT_FAIL,
            'reason': f'decoy_deadend suffered fall(s) at {trace.falls[:5]}',
            'crossings': crossings,
        }

    entry_hit = next(
        (e for e in crossings if e['section_id'] == entry_sec['section_id'] and e['direction'] == +1),
        None,
    )
    if entry_hit is None:
        return {
            'probe_id': pid,
            'role': 'decoy_deadend',
            'verdict': VERDICT_INCONCLUSIVE,
            'reason': 'ball never entered decoy_deadend entry section',
            'crossings': crossings,
        }

    tcx, tcy, tcz = (float(v) for v in term['center'])
    trad = float(term['radius'])
    ty0, ty1 = float(term['y_min']), float(term['y_max'])
    term_frame = None
    for fr, _, x, y, z in trace.ball_trace:
        if fr >= entry_hit['frame'] and ty0 <= y <= ty1 and math.hypot(x - tcx, z - tcz) <= trad:
            term_frame = fr
            break
    if term_frame is None:
        return {
            'probe_id': pid,
            'role': 'decoy_deadend',
            'verdict': VERDICT_INCONCLUSIVE,
            'reason': 'ball entered deadend but never reached terminal region',
            'crossings': crossings,
        }

    ret_hit = next(
        (
            e
            for e in crossings
            if e['section_id'] == ret_sec['section_id']
            and e['direction'] == +1
            and e['frame'] > term_frame
        ),
        None,
    )
    if ret_hit is None:
        return {
            'probe_id': pid,
            'role': 'decoy_deadend',
            'verdict': VERDICT_INCONCLUSIVE,
            'reason': f'ball reached terminal region at frame {term_frame} but never returned across exit section',
            'crossings': crossings,
        }

    return {
        'probe_id': pid,
        'role': 'decoy_deadend',
        'verdict': VERDICT_PASS,
        'nmo_sha256': trace.nmo_sha256,
        'entry_frame': entry_hit['frame'],
        'terminal_frame': term_frame,
        'return_frame': ret_hit['frame'],
        'crossings': [entry_hit, ret_hit],
    }


def evaluate_decoy_trap(
    probe: dict[str, Any],
    trace: RouteRunTrace,
    *,
    expected_nmo_sha256: str | None = None,
) -> dict[str, Any]:
    """Verify decoy_trap: death mode requires Ball Off + expected PR recovery;
    stuck mode requires in-trap contact + active escape inputs + recovery_strategy."""
    pid = probe['probe_id']
    sha_err = _check_sha_binding(trace, expected_nmo_sha256)
    if sha_err:
        return {'probe_id': pid, 'role': 'decoy_trap', 'verdict': VERDICT_FAIL, 'reason': sha_err}
    if len(trace.ball_trace) < 2:
        return {'probe_id': pid, 'role': 'decoy_trap', 'verdict': VERDICT_INCONCLUSIVE, 'reason': 'empty trace'}

    c = probe['contract']
    entry_sec = c['entry_section']
    trap_mode = c['trap_mode']
    crossings = detect_section_crossings(trace.ball_trace, [entry_sec])
    entry_hit = next(
        (e for e in crossings if e['section_id'] == entry_sec['section_id'] and e['direction'] == +1),
        None,
    )
    if entry_hit is None:
        return {
            'probe_id': pid,
            'role': 'decoy_trap',
            'verdict': VERDICT_INCONCLUSIVE,
            'reason': 'ball never entered decoy_trap entry section',
        }

    if trap_mode == 'death':
        post_falls = [f for f in trace.falls if f >= entry_hit['frame']]
        if not post_falls:
            return {
                'probe_id': pid,
                'role': 'decoy_trap',
                'verdict': VERDICT_INCONCLUSIVE,
                'reason': f'ball entered death trap at frame {entry_hit["frame"]} but Ball Off never fired',
            }
        fall_f = post_falls[0]
        prx, pry, prz = (float(v) for v in c['expected_resetpoint'])
        recovered = None
        for fr, _, x, y, z in trace.ball_trace:
            if fr > fall_f and math.hypot(x - prx, z - prz) <= 3.5 and abs(y - pry) <= 4.0:
                recovered = (fr, [round(x, 3), round(y, 3), round(z, 3)])
                break
        if recovered is None:
            return {
                'probe_id': pid,
                'role': 'decoy_trap',
                'verdict': VERDICT_FAIL,
                'reason': f'Ball Off fired at frame {fall_f} but ball did not recover near PR {c["expected_resetpoint"]}',
            }
        return {
            'probe_id': pid,
            'role': 'decoy_trap',
            'verdict': VERDICT_PASS,
            'nmo_sha256': trace.nmo_sha256,
            'trap_mode': 'death',
            'entry_frame': entry_hit['frame'],
            'fall_frame': fall_f,
            'recovery_frame': recovered[0],
            'recovery_pos': recovered[1],
        }

    # trap_mode == 'stuck'
    if not c.get('recovery_strategy'):
        return {
            'probe_id': pid,
            'role': 'decoy_trap',
            'verdict': VERDICT_FAIL,
            'reason': 'stuck decoy_trap missing explicit recovery_strategy',
        }
    escape_hit = next(
        (
            e
            for e in crossings
            if e['section_id'] == entry_sec['section_id']
            and e['direction'] == -1
            and e['frame'] > entry_hit['frame']
        ),
        None,
    )
    if escape_hit is not None:
        return {
            'probe_id': pid,
            'role': 'decoy_trap',
            'verdict': VERDICT_BREACHED,
            'reason': f'ball escaped stuck trap at frame {escape_hit["frame"]}',
        }

    bx0, bx1, by0, by1, bz0, bz1 = (float(v) for v in c['trap_bounds'])
    in_map = trace.inputs_by_frame()
    active_in_trap = 0
    for fr, _, x, y, z in trace.ball_trace:
        if fr < entry_hit['frame']:
            continue
        if bx0 <= x <= bx1 and by0 <= y <= by1 and bz0 <= z <= bz1:
            inp = in_map.get(fr, (0, 0, 0, 0))
            if any(inp):
                active_in_trap += 1

    obs_span = trace.last_frame - entry_hit['frame']
    min_esc = int(c.get('min_escape_frames', 30))
    min_obs = int(c.get('min_obs_frames', 120))
    if active_in_trap < min_esc or obs_span < min_obs:
        return {
            'probe_id': pid,
            'role': 'decoy_trap',
            'verdict': VERDICT_INCONCLUSIVE,
            'reason': (
                f'insufficient stuck-trap escape attempt or observation '
                f'(active_in_trap={active_in_trap} < {min_esc} or obs={obs_span} < {min_obs})'
            ),
        }
    return {
        'probe_id': pid,
        'role': 'decoy_trap',
        'verdict': VERDICT_PASS,
        'nmo_sha256': trace.nmo_sha256,
        'trap_mode': 'stuck',
        'recovery_strategy': c['recovery_strategy'],
        'entry_frame': entry_hit['frame'],
        'active_escape_frames': active_in_trap,
        'obs_frames': obs_span,
    }


def evaluate_decoy_loopback(
    probe: dict[str, Any],
    forward_trace: RouteRunTrace,
    reverse_trace: RouteRunTrace,
    *,
    expected_nmo_sha256: str | None = None,
) -> dict[str, Any]:
    """Verify decoy_loopback: stable lower-surface landing + forward continuation AND
    reverse climb-back attack blocked with active pressure."""
    pid = probe['probe_id']
    for label, tr in (('forward', forward_trace), ('reverse', reverse_trace)):
        sha_err = _check_sha_binding(tr, expected_nmo_sha256)
        if sha_err:
            return {'probe_id': pid, 'role': 'decoy_loopback', 'verdict': VERDICT_FAIL, 'reason': f'{label}: {sha_err}'}
    if forward_trace.nmo_sha256 != reverse_trace.nmo_sha256:
        return {
            'probe_id': pid,
            'role': 'decoy_loopback',
            'verdict': VERDICT_FAIL,
            'reason': 'forward and reverse traces came from different .nmo digests',
        }

    c = probe['contract']
    entry_sec = c['entry_section']
    post_sec = c['post_landing_section']
    climb_sec = c['reverse_climb_forbidden_section']
    lsurf = c['landing_surface']
    lcx, lcy, lcz = (float(v) for v in lsurf['center'])
    lrad = float(lsurf['radius'])
    min_stable = int(lsurf.get('min_stable_frames', 15))

    # 1. Forward drop run
    fwd_x = detect_section_crossings(forward_trace.ball_trace, [entry_sec, post_sec])
    fwd_entry = next(
        (e for e in fwd_x if e['section_id'] == entry_sec['section_id'] and e['direction'] == +1),
        None,
    )
    if fwd_entry is None:
        return {
            'probe_id': pid,
            'role': 'decoy_loopback',
            'verdict': VERDICT_INCONCLUSIVE,
            'reason': 'forward run never entered upper loopback drop section',
        }
    if forward_trace.falls:
        return {
            'probe_id': pid,
            'role': 'decoy_loopback',
            'verdict': VERDICT_FAIL,
            'reason': f'forward loopback drop suffered fall(s) at {forward_trace.falls[:5]}',
        }

    # Check genuine stable landing (vertical velocity near 0 at landing_y + BALL_RADIUS, NOT mid-air graze!)
    expected_ball_y = lcy + BALL_RADIUS
    stable_streak = 0
    stable_frame = None
    prev_sample = None
    for sample in forward_trace.ball_trace:
        fr, _, x, y, z = sample
        if fr < fwd_entry['frame']:
            prev_sample = sample
            continue
        in_xz = math.hypot(x - lcx, z - lcz) <= lrad
        at_y = abs(y - expected_ball_y) <= 0.85
        vy_ok = True
        if prev_sample is not None and fr > prev_sample[0]:
            vy_per_frame = abs(y - prev_sample[3]) / float(fr - prev_sample[0])
            vy_ok = vy_per_frame <= 0.08
        if in_xz and at_y and vy_ok:
            stable_streak += 1
            if stable_streak >= min_stable:
                stable_frame = fr
                break
        else:
            stable_streak = 0
        prev_sample = sample

    if stable_frame is None:
        return {
            'probe_id': pid,
            'role': 'decoy_loopback',
            'verdict': VERDICT_FAIL,
            'reason': (
                f'ball did not achieve stable landing on lower surface ({lcx:.1f}, {lcy:.1f}, {lcz:.1f}) '
                f'for {min_stable} consecutive settled frames'
            ),
        }

    post_hit = next(
        (
            e
            for e in fwd_x
            if e['section_id'] == post_sec['section_id']
            and e['direction'] == +1
            and e['frame'] >= stable_frame
        ),
        None,
    )
    if post_hit is None:
        return {
            'probe_id': pid,
            'role': 'decoy_loopback',
            'verdict': VERDICT_FAIL,
            'reason': f'ball landed stably at frame {stable_frame} but did not drive across post_landing_section',
        }

    # 2. Reverse climb-back attack run
    rev_x = detect_section_crossings(reverse_trace.ball_trace, [climb_sec])
    if rev_x:
        return {
            'probe_id': pid,
            'role': 'decoy_loopback',
            'verdict': VERDICT_BREACHED,
            'reason': f'reverse climb-back reached upper section at frame {rev_x[0]["frame"]}',
        }
    rev_setup = next(
        (
            fr
            for fr, _, x, y, z in reverse_trace.ball_trace
            if math.hypot(x - lcx, z - lcz) <= lrad + 2.0 and abs(y - expected_ball_y) <= 1.2
        ),
        None,
    )
    if rev_setup is None:
        return {
            'probe_id': pid,
            'role': 'decoy_loopback',
            'verdict': VERDICT_INCONCLUSIVE,
            'reason': 'reverse climb-back run never reached lower landing setup',
        }
    in_map = reverse_trace.inputs_by_frame()
    push_frames = sum(
        1
        for fr, _, _, _, _ in reverse_trace.ball_trace
        if fr >= rev_setup and any(in_map.get(fr, (0, 0, 0, 0)))
    )
    obs_frames = reverse_trace.last_frame - rev_setup
    min_push = int(c.get('min_reverse_push_frames', 30))
    min_obs = int(c.get('min_reverse_obs_frames', 120))
    if push_frames < min_push or obs_frames < min_obs:
        return {
            'probe_id': pid,
            'role': 'decoy_loopback',
            'verdict': VERDICT_INCONCLUSIVE,
            'reason': (
                f'insufficient reverse climb-back pressure/observation '
                f'(push={push_frames} < {min_push} or obs={obs_frames} < {min_obs})'
            ),
        }

    return {
        'probe_id': pid,
        'role': 'decoy_loopback',
        'verdict': VERDICT_PASS,
        'nmo_sha256': forward_trace.nmo_sha256,
        'forward_entry_frame': fwd_entry['frame'],
        'stable_landing_frame': stable_frame,
        'post_landing_frame': post_hit['frame'],
        'reverse_push_frames': push_frames,
        'reverse_obs_frames': obs_frames,
    }


def evaluate_decoy_gate(
    probe: dict[str, Any],
    locked_trace: RouteRunTrace,
    unlocked_trace: RouteRunTrace,
    *,
    expected_nmo_sha256: str | None = None,
) -> dict[str, Any]:
    """Dual-state same-door decoy_gate check: locked & unlocked MUST use the exact same
    .nmo SHA-256 and cross the exact same (near_section, far_section) differing only in
    ball kind or latch state."""
    pid = probe['probe_id']
    for label, tr in (('locked', locked_trace), ('unlocked', unlocked_trace)):
        sha_err = _check_sha_binding(tr, expected_nmo_sha256)
        if sha_err:
            return {'probe_id': pid, 'role': 'decoy_gate', 'verdict': VERDICT_FAIL, 'reason': f'{label}: {sha_err}'}
    if locked_trace.nmo_sha256 != unlocked_trace.nmo_sha256:
        return {
            'probe_id': pid,
            'role': 'decoy_gate',
            'verdict': VERDICT_FAIL,
            'reason': 'locked and unlocked gate runs used different .nmo files',
        }

    c = probe['contract']
    gate = c['gate']
    near_sec = c['near_section']
    far_sec = c['far_section']
    locked_cfg = c['locked']
    unlocked_cfg = c['unlocked']

    # --- 1. Locked / wrong-ball half ---
    locked_x = detect_section_crossings(locked_trace.ball_trace, [near_sec, far_sec])
    locked_far = next((e for e in locked_x if e['section_id'] == far_sec['section_id']), None)
    if locked_far is not None:
        return {
            'probe_id': pid,
            'role': 'decoy_gate',
            'verdict': VERDICT_BREACHED,
            'reason': f'locked/wrong-ball crossed gate far_section at frame {locked_far["frame"]} as {locked_far["ball_kind"]}',
            'locked_crossings': locked_x,
        }
    locked_near = next(
        (e for e in locked_x if e['section_id'] == near_sec['section_id'] and e['direction'] == +1),
        None,
    )
    if locked_near is None:
        return {
            'probe_id': pid,
            'role': 'decoy_gate',
            'verdict': VERDICT_INCONCLUSIVE,
            'reason': 'locked run stopped before gate near_section',
            'locked_crossings': locked_x,
        }
    if gate['kind'] == 'ball_kind':
        exp_blocked = normalize_ball(locked_cfg['ball_kind'])
        if locked_near['ball_kind'] != exp_blocked:
            return {
                'probe_id': pid,
                'role': 'decoy_gate',
                'verdict': VERDICT_INCONCLUSIVE,
                'reason': f'locked run reached near_section as {locked_near["ball_kind"]!r}, expected {exp_blocked!r}',
            }
    else:
        latch_id = gate['required_latch']
        if locked_trace.latch_states.get(latch_id) != 'locked':
            return {
                'probe_id': pid,
                'role': 'decoy_gate',
                'verdict': VERDICT_INCONCLUSIVE,
                'reason': f'locked run did not record latch {latch_id!r}=locked',
            }

    in_map = locked_trace.inputs_by_frame()
    push_frames = sum(
        1
        for fr, _, _, _, _ in locked_trace.ball_trace
        if fr >= locked_near['frame'] and any(in_map.get(fr, (0, 0, 0, 0)))
    )
    obs_frames = locked_trace.last_frame - locked_near['frame']
    fell_at_gate = any(f >= locked_near['frame'] for f in locked_trace.falls)
    min_push = int(locked_cfg.get('min_push_frames', 15))
    min_obs = int(locked_cfg.get('min_obs_frames', 80))
    # Fragile-bridge gates (P_Modul_29 / P_Modul_41) drop the wrong ball right after near_section:
    # accept Ball Off after active approach input (>= 5 frames), otherwise require full push + obs window.
    engaged_locked = (fell_at_gate and push_frames >= 5) or (push_frames >= min_push and obs_frames >= min_obs)
    if not engaged_locked:
        return {
            'probe_id': pid,
            'role': 'decoy_gate',
            'verdict': VERDICT_INCONCLUSIVE,
            'reason': (
                f'locked run did not apply sufficient gate push input '
                f'(push={push_frames}, obs={obs_frames}, fell_at_gate={fell_at_gate})'
            ),
        }

    # --- 2. Unlocked / right-ball half (MUST cross the EXACT SAME near_section -> far_section!) ---
    unlocked_x = detect_section_crossings(unlocked_trace.ball_trace, [near_sec, far_sec])
    unlocked_near = next(
        (e for e in unlocked_x if e['section_id'] == near_sec['section_id'] and e['direction'] == +1),
        None,
    )
    unlocked_far = next(
        (
            e
            for e in unlocked_x
            if e['section_id'] == far_sec['section_id']
            and e['direction'] == +1
            and (unlocked_near is None or e['frame'] > unlocked_near['frame'])
        ),
        None,
    )
    if unlocked_near is None:
        return {
            'probe_id': pid,
            'role': 'decoy_gate',
            'verdict': VERDICT_FAIL,
            'reason': 'unlocked run did not cross gate near_section (bypassed door or stopped short)',
            'unlocked_crossings': unlocked_x,
        }
    if unlocked_far is None:
        return {
            'probe_id': pid,
            'role': 'decoy_gate',
            'verdict': VERDICT_FAIL,
            'reason': 'unlocked run crossed near_section but failed to cross far_section (dead wall or broken unlock)',
            'unlocked_crossings': unlocked_x,
        }
    if unlocked_trace.falls:
        return {
            'probe_id': pid,
            'role': 'decoy_gate',
            'verdict': VERDICT_FAIL,
            'reason': f'unlocked run suffered fall(s) at {unlocked_trace.falls[:5]}',
            'unlocked_crossings': unlocked_x,
        }
    if gate['kind'] == 'ball_kind':
        exp_allowed = normalize_ball(unlocked_cfg['ball_kind'])
        if unlocked_near['ball_kind'] != exp_allowed or unlocked_far['ball_kind'] != exp_allowed:
            return {
                'probe_id': pid,
                'role': 'decoy_gate',
                'verdict': VERDICT_FAIL,
                'reason': (
                    f'unlocked run ball mismatch: near={unlocked_near["ball_kind"]!r}, '
                    f'far={unlocked_far["ball_kind"]!r}, expected {exp_allowed!r}'
                ),
            }
    else:
        latch_id = gate['required_latch']
        if unlocked_trace.latch_states.get(latch_id) != 'unlocked':
            return {
                'probe_id': pid,
                'role': 'decoy_gate',
                'verdict': VERDICT_FAIL,
                'reason': f'unlocked run did not record latch {latch_id!r}=unlocked',
            }
        if unlocked_near['ball_kind'] != locked_near['ball_kind']:
            return {
                'probe_id': pid,
                'role': 'decoy_gate',
                'verdict': VERDICT_FAIL,
                'reason': (
                    f'latch gate runs changed ball kind ({locked_near["ball_kind"]!r} -> '
                    f'{unlocked_near["ball_kind"]!r}); only latch state may change'
                ),
            }

    return {
        'probe_id': pid,
        'role': 'decoy_gate',
        'verdict': VERDICT_PASS,
        'nmo_sha256': locked_trace.nmo_sha256,
        'same_door_sections': [near_sec['section_id'], far_sec['section_id']],
        'locked': {
            'near_frame': locked_near['frame'],
            'ball_kind': locked_near['ball_kind'],
            'push_frames': push_frames,
            'obs_frames': obs_frames,
            'fell_at_gate': fell_at_gate,
            'far_crossed': False,
        },
        'unlocked': {
            'near_frame': unlocked_near['frame'],
            'far_frame': unlocked_far['frame'],
            'ball_kind': unlocked_far['ball_kind'],
        },
    }


def routes_exit_code(results: list[dict[str, Any]], *, expected_probe_ids: list[str] | None = None) -> int:
    """Strict non-zero exit code on ANY non-PASS verdict or missing/duplicate probe."""
    if not results:
        return 1
    if expected_probe_ids is not None:
        seen = [r.get('probe_id') for r in results]
        if len(seen) != len(set(seen)) or set(seen) != set(expected_probe_ids):
            return 1
    return 0 if all(r.get('verdict') == VERDICT_PASS for r in results) else 1


def bind_observed_evidence(
    planned_doc: dict[str, Any],
    nmo_path: Path,
    results: list[dict[str, Any]],
) -> dict[str, Any]:
    """Attach .nmo-SHA-256-bound observed evidence without mutating planned_probes."""
    expected_ids = [p['probe_id'] for p in planned_doc.get('planned_probes', [])]
    nmo_sha = sha256_file(nmo_path)
    out = dict(planned_doc)
    out['observed_evidence'] = {
        'nmo_file': Path(nmo_path).name,
        'nmo_sha256': nmo_sha,
        'all_passed': routes_exit_code(results, expected_probe_ids=expected_ids) == 0,
        'results': results,
    }
    return out
