"""Offline replay inspection. Consecutive samples only, no extrapolated input or success rates."""

import csv
import json
from math import dist, hypot, isfinite
from pathlib import Path
from typing import NamedTuple

from ..core.geometry import number
from ..core.project import digest
from ..game.measures import BALL_RADIUS
from ..runtime.control import FRAME_MS
from .camera_occlusion import CameraSample, analyze_camera_occlusion


class Sample(NamedTuple):
    frame: int
    xyz: tuple[float, float, float]
    keys: str
    ball: str


def _samples(source):
    path = source / 'steer.csv' if source.is_dir() else source
    rows = []
    with path.open(encoding='utf-8-sig', newline='') as stream:
        for r in csv.DictReader(stream):
            try:
                frame = int(r['frame'])
                p = tuple(float(r[k]) for k in 'xyz')
                keys = [int(r[k]) for k in ('up', 'down', 'left', 'right')]
                if (
                    frame < 0
                    or (rows and rows[-1].frame >= frame)
                    or not all(map(isfinite, p))
                    or not set(keys) <= {0, 1}
                ):
                    raise ValueError
            except (KeyError, ValueError, TypeError) as error:
                raise ValueError(
                    f'Invalid or unordered steer sample at line {len(rows) + 2}'
                ) from error
            rows.append(
                Sample(
                    frame,
                    p,
                    ''.join(k for k, on in zip('↑↓←→', keys) if on),
                    r.get('object_name') or '',
                )
            )
    if not rows:
        raise ValueError('Empty steer trace')
    return rows


def camera_samples(source, level, step, *, rows=None):
    """Use measured ball centres, splitting chains at gaps, respawns and ball changes."""
    if not isfinite(step) or step <= 0:
        raise ValueError('Camera sampling step must be positive')
    result = source / 'result.json'
    if source.is_dir() and result.is_file() and level.is_file():
        identity = json.loads(result.read_text(encoding='utf-8')).get('map_sha256')
        if identity and identity != digest(level):
            raise ValueError('Trace and level SHA-256 differ')
    if rows is None:
        rows = _samples(source)
    samples = []
    chain = 0
    distance = 0
    for i, row in enumerate(rows):
        prev = rows[i - 1] if i else None
        if (
            not prev
            or prev.ball != row.ball
            or row.frame != prev.frame + 1
            or dist(row.xyz, prev.xyz) > 10
        ):
            chain += 1
            distance = 0
        else:
            distance += dist(row.xyz, prev.xyz)
            if distance < step and i + 1 < len(rows) and rows[i + 1].frame == row.frame + 1:
                continue
        distance = 0
        heading = None
        slope = 0
        x, y, z = row.xyz
        if i + 1 < len(rows):
            nxt = rows[i + 1]
            if nxt.frame == row.frame + 1 and row.ball == nxt.ball and dist(nxt.xyz, row.xyz) <= 10:
                dx, dy, dz = nxt.xyz[0] - x, nxt.xyz[1] - y, nxt.xyz[2] - z
                horizontal = hypot(dx, dz)
                if horizontal > 1e-6:
                    heading = (dx / horizontal, dz / horizontal)
                    slope = dy / horizontal
        samples.append(
            CameraSample(
                (x, y - BALL_RADIUS, z), f'frame {row.frame}', f'trace-{chain}', heading, slope
            )
        )
    return samples


def _events(source):
    if not source.is_dir():
        return []
    path = source / 'result.json'
    if not path.is_file():
        return []
    return sorted(
        (int(f), str(s)) for f, s in json.loads(path.read_text(encoding='utf-8')).get('signals', [])
    )


def _spans(rows, events, dt, threshold):
    spans = []
    start = None
    kind = None
    length = 0

    def finish(i):
        if kind and (i - start) * dt >= threshold:
            a, b = rows[start], rows[i]
            spans.append(
                dict(
                    kind=kind,
                    start=a.frame,
                    end=b.frame,
                    seconds=round((i - start) * dt, 3),
                    distance=round(length, 3),
                    at=a.xyz,
                    keys=b.keys,
                )
            )

    for i in range(1, len(rows)):
        a, b = rows[i - 1], rows[i]
        step = dist(a.xyz, b.xyz)
        current = None
        if b.frame == a.frame + 1 and b.frame not in events and a.ball == b.ball:
            if step / dt < 0.5:
                current = 'stationary'
            elif a.keys == b.keys:
                current = 'held' if b.keys else 'coasting'
        if current != kind:
            finish(i - 1)
            start = i - 1
            kind = current
            length = 0
        length += step
    finish(len(rows) - 1)
    return sorted(spans, key=lambda s: -s['seconds'])


def _comparison(rows, other, tolerance):
    reference = {r.frame: r.xyz for r in other}
    shared = 0
    first = None
    peak = None
    for r in rows:
        if r.frame not in reference:
            continue
        shared += 1
        d = dist(reference[r.frame], r.xyz)
        if peak is None or d > peak['distance']:
            peak = dict(frame=r.frame, distance=d)
        if d > tolerance and first is None:
            first = dict(frame=r.frame, distance=d, at=r.xyz, other=reference[r.frame])
    if not shared:
        raise ValueError('Traces have no common frames')
    return dict(shared_frames=shared, first_divergence=first, peak=peak, tolerance=tolerance)


def inspect_trace(
    source,
    *,
    compare=None,
    frame_ms=float(FRAME_MS),
    minimum=4,
    tolerance=0.1,
    html=None,
    bodies=(),
    camera_scene=None,
    camera_level=None,
    step=2.5,
):
    dt = number(frame_ms, 'frame_ms') / 1000
    threshold = number(minimum, 'minimum')
    tolerance = number(tolerance, 'tolerance')
    if dt <= 0 or threshold <= 0 or tolerance < 0:
        raise ValueError('Positive time parameters and a nonnegative tolerance are required')
    rows = _samples(source)
    events = _events(source)
    event_frames = {f for f, _ in events}
    spans = _spans(rows, event_frames, dt, threshold)
    gaps = changes = 0
    distance = 0
    for i in range(1, len(rows)):
        a, b = rows[i - 1], rows[i]
        if b.frame != a.frame + 1:
            gaps += 1
            continue
        changes += a.keys != b.keys
        if a.ball == b.ball and b.frame not in event_frames:
            distance += dist(a.xyz, b.xyz)
    report = dict(
        samples=len(rows),
        start=rows[0].frame,
        end=rows[-1].frame,
        seconds=round((len(rows) - 1 - gaps) * dt, 3),
        frame_ms=dt * 1000,
        trace_gaps=gaps,
        continuous_distance=round(distance, 3),
        input_changes=changes,
        events=len(events),
        spans=spans,
        scope='Adjacent samples only. Events and ball changes break spans.',
    )
    if camera_scene is not None:
        samples = camera_samples(source, camera_level, step, rows=rows)
        check = analyze_camera_occlusion(camera_scene, sample_points=samples)
        report['camera'] = {
            k: check[k] for k in ('status', 'samples_tested', 'blind_spots', 'forced_switches')
        }
        report['camera']['scope'] = (
            'Four stock directions against static geometry at recorded positions'
        )
        report['camera']['findings'] = [
            dict(
                frame=int(item['label'].split()[-1]),
                kind=item['kind'],
                blocked=item['occluded_directions'],
                objects=sorted(
                    {v['primary_occluder'] for v in item['details'].values()}
                    | set(item.get('lookahead_occluders', {}).values())
                ),
            )
            for item in check['findings']
        ]
    other = _samples(compare) if compare else []
    if other:
        report['comparison'] = _comparison(rows, other, tolerance)
    if bodies and (not html or not source.is_dir()):
        raise ValueError('Body tracks need a run directory, motion.csv and --html')
    if html:
        tracks = {name: [] for name in bodies}
        if tracks:
            with (source / 'motion.csv').open(encoding='utf-8', newline='') as stream:
                for row in csv.DictReader(stream):
                    if row['name'] in tracks:
                        tracks[row['name']].append(
                            (int(row['frame']), tuple(float(row[f'm{k}']) for k in (12, 13, 14)))
                        )
            missing = [name for name, track in tracks.items() if not track]
            if missing:
                raise ValueError(f'Bodies missing from motion.csv: {missing}')
        data = json.dumps(
            dict(rows=rows, other=other, events=events, report=report, tracks=tracks),
            allow_nan=False,
            separators=(',', ':'),
        ).replace('<', r'\u003c')
        template = Path(__file__).with_name('timeline.html').read_text(encoding='utf-8')
        with html.open('x', encoding='utf-8') as f:
            f.write(template.replace('/*DATA*/', data))
    return report
