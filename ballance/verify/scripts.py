"""Verification helpers for declarative Stock-BB visual scripts and physics elevators.

Visual scripts (`shuttle`, `waypoints`, `bob`, `rotate`) are verified directly
against their analytical `script_keyframes.json` schedules using controlled
`nmo behavior run --control --strict --observe ...` sampling (including signed
axis-aware rotation checks that detect both reversed spin and wrong axis).

Physical elevators (`physics_elevator`) are verified against live IVP physics
traces (`physics.csv` + gameplay event logs) for stroke accuracy, stability,
ball carriage, `"Ball Off"` mid-ride reset, and `"Checkpoint reached"` sector
handoff.
"""

from __future__ import annotations

import csv
import json
import math
import subprocess
from pathlib import Path
from typing import Any

from ..core.nmo import Nmo
from ..core.registry import Registry
from ..core.scripts import VISUAL_SCRIPT_KINDS, evaluate_position_at
from ..core.types import Vec3, v_len, v_sub, v_unit

VISUAL_SAMPLE_VERIFIERS = Registry('visual_sample_verifier')


def _mat_pos(m: list[float]) -> Vec3:
    return (float(m[12]), float(m[13]), float(m[14]))


def _mat_rot3(m: list[float]) -> tuple[tuple[float, float, float], ...]:
    return (
        (float(m[0]), float(m[1]), float(m[2])),
        (float(m[4]), float(m[5]), float(m[6])),
        (float(m[8]), float(m[9]), float(m[10])),
    )


def signed_rotation_around_axis(
    r0: tuple[tuple[float, float, float], ...],
    rt: tuple[tuple[float, float, float], ...],
    axis: Vec3,
) -> tuple[float, float]:
    """Compute (signed_angle_deg, axis_drift) of R_rel = R0^T * Rt around unit `axis`.

    Uses Virtools' row-vector matrix convention (`v' = v * M`, `nmo_matrix_from_rotation`),
    where `R_rel[2][1] - R_rel[1][2] = 2*ax*sin(theta)`, `R_rel[0][2] - R_rel[2][0] = 2*ay*sin(theta)`,
    and `R_rel[1][0] - R_rel[0][1] = 2*az*sin(theta)`.
    `axis_drift = ||axis * R_rel - axis||` is 0 iff the rotation is purely about `axis`.
    """
    ax, ay, az = v_unit(axis)
    # R_rel = R0^T * Rt
    rel = tuple(
        tuple(sum(r0[k][i] * rt[k][j] for k in range(3)) for j in range(3))
        for i in range(3)
    )
    # Row-vector transform of axis: axis_rot = axis * R_rel
    rx = ax * rel[0][0] + ay * rel[1][0] + az * rel[2][0]
    ry = ax * rel[0][1] + ay * rel[1][1] + az * rel[2][1]
    rz = ax * rel[0][2] + ay * rel[1][2] + az * rel[2][2]
    axis_drift = v_len(v_sub((rx, ry, rz), (ax, ay, az)))

    sin_theta = 0.5 * (
        (rel[2][1] - rel[1][2]) * ax
        + (rel[0][2] - rel[2][0]) * ay
        + (rel[1][0] - rel[0][1]) * az
    )
    cos_theta = 0.5 * (rel[0][0] + rel[1][1] + rel[2][2] - 1.0)
    return math.degrees(math.atan2(sin_theta, cos_theta)), axis_drift


def _circular_angle_diff_deg(a: float, b: float) -> float:
    return abs(((a - b + 180.0) % 360.0) - 180.0)


def _visual_sample_times_ms(schedule: dict[str, Any], max_time_ms: float) -> list[float]:
    times: set[float] = set()
    for kf in schedule.get('keyframes', []):
        t = float(kf['time_ms'])
        if 0.0 <= t <= max_time_ms:
            times.add(t)
    sorted_t = sorted(times)
    for a, b in zip(sorted_t, sorted_t[1:]):
        if b - a >= 80.0:
            times.add(0.5 * (a + b))
    return sorted(times)


def _verify_position_sample(
    sched: dict[str, Any],
    frame: int,
    t_ms: float,
    mat: list[float],
    _r0: tuple[tuple[float, float, float], ...],
    *,
    delta_ms: float,
    pos_tolerance: float,
    angle_tolerance_deg: float,
    axis_drift_tolerance: float,
) -> tuple[float, float, float, dict[str, Any] | None]:
    del angle_tolerance_deg, axis_drift_tolerance
    observed = _mat_pos(mat)
    best_err = min(
        v_len(
            v_sub(
                observed,
                evaluate_position_at(sched, max(0.0, t_ms + dt), frame_ms=delta_ms),
            )
        )
        for dt in (-2 * delta_ms, -delta_ms, 0.0, delta_ms, 2 * delta_ms)
    )
    failure: dict[str, Any] | None = None
    if best_err > pos_tolerance:
        expected = evaluate_position_at(sched, t_ms, frame_ms=delta_ms)
        failure = {
            'script': str(sched['id']),
            'kind': str(sched['kind']),
            'frame': frame,
            'time_ms': t_ms,
            'expected_position': list(expected),
            'observed_position': list(observed),
            'error': round(best_err, 4),
            'tolerance': pos_tolerance,
        }
    return best_err, 0.0, 0.0, failure


def _verify_rotate_sample(
    sched: dict[str, Any],
    frame: int,
    t_ms: float,
    mat: list[float],
    r0: tuple[tuple[float, float, float], ...],
    *,
    delta_ms: float,
    pos_tolerance: float,
    angle_tolerance_deg: float,
    axis_drift_tolerance: float,
) -> tuple[float, float, float, dict[str, Any] | None]:
    del pos_tolerance
    delay = float(sched.get('initial_delay_ms', 0.0))
    period = float(sched['period_ms'])
    angle_deg = float(sched['angle_deg'])
    loop = bool(sched.get('loop', True))
    axis_raw = sched.get('axis', [0.0, 1.0, 0.0])
    axis = (float(axis_raw[0]), float(axis_raw[1]), float(axis_raw[2]))
    obs_ang, axis_drift = signed_rotation_around_axis(r0, _mat_rot3(mat), axis)

    def _expected_signed_deg(t_probe: float) -> float:
        if t_probe <= delay:
            return 0.0
        elapsed = t_probe - delay
        if not loop:
            elapsed = min(elapsed, period)
        return ((elapsed / period) * angle_deg + 180.0) % 360.0 - 180.0

    best_err = min(
        _circular_angle_diff_deg(obs_ang, _expected_signed_deg(max(0.0, t_ms + dt)))
        for dt in (-2 * delta_ms, -delta_ms, 0.0, delta_ms, 2 * delta_ms)
    )
    failure: dict[str, Any] | None = None
    if best_err > angle_tolerance_deg or axis_drift > axis_drift_tolerance:
        failure = {
            'script': str(sched['id']),
            'kind': str(sched['kind']),
            'frame': frame,
            'time_ms': t_ms,
            'expected_signed_deg': round(_expected_signed_deg(t_ms), 3),
            'observed_signed_deg': round(obs_ang, 3),
            'error_deg': round(best_err, 4),
            'axis_drift': round(axis_drift, 5),
            'tolerance_deg': angle_tolerance_deg,
        }
    return 0.0, best_err, axis_drift, failure


for _pos_kind in ('shuttle', 'waypoints', 'bob'):
    VISUAL_SAMPLE_VERIFIERS.register(_pos_kind, _verify_position_sample)
VISUAL_SAMPLE_VERIFIERS.register('rotate', _verify_rotate_sample)


def verify_visual_schedules(
    level_nmo: Path,
    schedules: list[dict[str, Any]],
    nmo: Nmo,
    *,
    delta_ms: float = 20.0,
    max_time_ms: float = 12000.0,
    pos_tolerance: float = 1.25,
    angle_tolerance_deg: float = 6.0,
    axis_drift_tolerance: float = 0.05,
) -> dict[str, Any]:
    """Run controlled headless execution and assert observed poses match keyframe schedules."""
    visual = [s for s in schedules if s.get('kind') in VISUAL_SCRIPT_KINDS]
    if not visual:
        return {
            'status': 'passed',
            'checked_samples': 0,
            'max_position_error': 0.0,
            'max_angle_error_deg': 0.0,
            'per_script': [],
            'failures': [],
        }

    targets = sorted({str(s['target']) for s in visual})
    sample_frames_by_script: dict[str, list[int]] = {}
    all_frames: set[int] = {0}
    for sched in visual:
        sid = str(sched['id'])
        frames = sorted(
            {
                max(0, int(round(t / delta_ms)))
                for t in _visual_sample_times_ms(sched, max_time_ms)
            }
        )
        sample_frames_by_script[sid] = frames
        all_frames.update(frames)

    ordered_frames = sorted(all_frames)
    commands: list[str] = []
    current = 0
    for target_frame in ordered_frames:
        if target_frame > current:
            commands.append(f'step {target_frame - current} 0')
            current = target_frame
    commands.append('quit')

    proc = subprocess.run(
        [
            nmo.executable,
            'behavior',
            'run',
            '--control',
            '--strict',
            '--start',
            'all',
            '--delta',
            f'{delta_ms:g}',
            '--observe',
            ','.join(targets),
            str(level_nmo),
        ],
        input='\n'.join(commands) + '\n',
        capture_output=True,
        text=True,
        check=False,
     encoding='utf-8', errors='replace')
    if proc.returncode != 0:
        raise RuntimeError(
            f'visual script verification failed (exit {proc.returncode}):\n'
            f'{proc.stdout[-800:]}\n{proc.stderr[-800:]}'
        )

    poses_by_frame: dict[int, dict[str, list[float]]] = {}
    for line in proc.stdout.splitlines():
        line = line.strip()
        if not line.startswith('{'):
            continue
        try:
            payload = json.loads(line)
        except ValueError:
            continue
        if 'frame' not in payload or 'entities' not in payload:
            continue
        frame = int(payload['frame'])
        poses_by_frame[frame] = {
            str(ent['name']): list(ent['matrix']) for ent in payload['entities']
        }

    if 0 not in poses_by_frame:
        raise RuntimeError('controlled behavior run produced no frame 0 pose snapshot')

    failures: list[dict[str, Any]] = []
    per_script: list[dict[str, Any]] = []
    checked = 0
    global_max_pos_err = 0.0
    global_max_ang_err = 0.0

    for sched in visual:
        sid = str(sched['id'])
        kind = str(sched['kind'])
        target = str(sched['target'])
        r0 = _mat_rot3(poses_by_frame[0][target])
        max_pos_err = 0.0
        max_ang_err = 0.0
        max_axis_drift = 0.0
        script_samples = 0

        for frame in sample_frames_by_script[sid]:
            if frame == 0:
                continue
            mat = poses_by_frame.get(frame, {}).get(target)
            if mat is None:
                failures.append({'script': sid, 'frame': frame, 'reason': 'missing entity pose'})
                continue
            t_ms = frame * delta_ms
            script_samples += 1
            checked += 1

            verifier = VISUAL_SAMPLE_VERIFIERS.get(kind)
            pos_err, ang_err, axis_drift, failure = verifier(
                sched,
                frame,
                t_ms,
                mat,
                r0,
                delta_ms=delta_ms,
                pos_tolerance=pos_tolerance,
                angle_tolerance_deg=angle_tolerance_deg,
                axis_drift_tolerance=axis_drift_tolerance,
            )
            max_pos_err = max(max_pos_err, pos_err)
            global_max_pos_err = max(global_max_pos_err, pos_err)
            max_ang_err = max(max_ang_err, ang_err)
            global_max_ang_err = max(global_max_ang_err, ang_err)
            max_axis_drift = max(max_axis_drift, axis_drift)
            if failure is not None:
                failures.append(failure)

        per_script.append(
            {
                'id': sid,
                'kind': kind,
                'target': target,
                'samples': script_samples,
                'max_position_error': round(max_pos_err, 4),
                'max_angle_error_deg': round(max_ang_err, 4),
                'max_axis_drift': round(max_axis_drift, 5),
            }
        )

    return {
        'status': 'failed' if failures else 'passed',
        'checked_samples': checked,
        'max_position_error': round(global_max_pos_err, 4),
        'max_angle_error_deg': round(global_max_ang_err, 4),
        'per_script': per_script,
        'failures': failures,
    }


def read_physics_entity_trace(
    physics_csv: Path, entity_names: set[str] | list[str]
) -> dict[str, list[dict[str, Any]]]:
    """Read frame-indexed world poses for named entities from a `physics.csv` trace."""
    wanted = set(entity_names)
    series: dict[str, list[dict[str, Any]]] = {name: [] for name in wanted}
    with physics_csv.open(encoding='utf-8', newline='') as stream:
        reader = csv.DictReader(stream)
        for row in reader:
            name = row.get('name', '')
            if name not in wanted:
                continue
            series[name].append(
                {
                    'frame': int(row['frame']),
                    'position': (float(row['m12']), float(row['m13']), float(row['m14'])),
                    'up_y': float(row['m5']),
                }
            )
    return series


def summarize_elevator_trace(
    rows: list[dict[str, Any]],
    rest_position: Vec3 | list[float],
    rise: float,
    *,
    frame_range: tuple[int, int] | None = None,
) -> dict[str, Any]:
    """Summarize stroke, XZ drift, tilt, and bottom/top reach of a physics elevator trace."""
    if frame_range is not None:
        lo, hi = frame_range
        rows = [r for r in rows if lo <= r['frame'] <= hi]
    if not rows:
        return {
            'samples': 0,
            'min_y': None,
            'max_y': None,
            'max_xz_drift': None,
            'min_up_y': None,
            'reached_bottom': False,
            'reached_top': False,
        }
    rx, ry, rz = float(rest_position[0]), float(rest_position[1]), float(rest_position[2])
    ys = [r['position'][1] for r in rows]
    xz_drifts = [math.hypot(r['position'][0] - rx, r['position'][2] - rz) for r in rows]
    min_up = min(r['up_y'] for r in rows)
    min_y, max_y = min(ys), max(ys)
    return {
        'samples': len(rows),
        'min_y': round(min_y, 4),
        'max_y': round(max_y, 4),
        'expected_bottom_y': round(ry, 4),
        'expected_top_y': round(ry + rise, 4),
        'max_xz_drift': round(max(xz_drifts), 4),
        'min_up_y': round(min_up, 5),
        'reached_bottom': abs(min_y - ry) <= 0.25,
        'reached_top': abs(max_y - (ry + rise)) <= 0.35,
    }
