"""Positive-control differential shadow regression using `nmo behavior run --headless --shot`.

Verifies real Virtools 2.1 `TT Simple Shadow` rendering against three hard gates:
  1. Active-shadow positive control: disabling the shadow system (or missing
     floor shadow receivers) MUST fail (`shadow_system_inactive`).
  2. Upper-deck bleed regression: unfixed/merged or dipping upper `Shadow`
     meshes that bleed ball shadows onto overhead decks MUST fail
     (`shadow_bleed_detected`, pixel diff > threshold).
  3. Isolated/fixed confirmation: split upper decks keep the active lower-floor
     shadow (> threshold) with zero upper-deck bleed (< threshold).
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import shutil
import subprocess
import tempfile
from typing import Any, Sequence

import numpy as np
from PIL import Image, ImageDraw

from ..core import evidence
from ..core.nmo import Nmo
from ..game.catalog import CAMERA_RULES, SHADOW_REGRESSION_RULES
from ..game.measures import BALL_RADIUS
from ..extract.scene import load_level
from ..runtime import harness
from .play import BALLS, steer_from, steer_text

__all__ = [
    'compare_shadow_regression',
    'evaluate_shadow_differential',
    'project_world_disc_mask',
    'project_world_point',
    'render_headless_shot',
    'strip_shadow_group',
    'verify_shadow_render',
]

_DEFAULT_FOV_RAD = float(CAMERA_RULES['fov_rad'])  # type: ignore[arg-type]
_FRAME_MS = str(int(SHADOW_REGRESSION_RULES['frame_ms']))  # type: ignore[arg-type]
_DEFAULT_SHOT_FRAME = int(SHADOW_REGRESSION_RULES['default_shot_frame'])  # type: ignore[arg-type]
_SHADOW_MAX_HEIGHT = float(SHADOW_REGRESSION_RULES['shadow_max_height'])  # type: ignore[arg-type]
_UPPER_MIN_GAP = float(SHADOW_REGRESSION_RULES['upper_deck_min_gap'])  # type: ignore[arg-type]
_LOWER_ROI_RADIUS = float(SHADOW_REGRESSION_RULES['lower_roi_world_radius'])  # type: ignore[arg-type]
_UPPER_ROI_RADIUS = float(SHADOW_REGRESSION_RULES['upper_roi_world_radius'])  # type: ignore[arg-type]


def project_world_point(
    world_point: Sequence[float],
    cam_matrix: Sequence[float],
    width: int,
    height: int,
    *,
    fov_rad: float = _DEFAULT_FOV_RAD,
) -> tuple[float, float, float] | None:
    """Project a 3D world point to 2D pixel `(x, y, depth)` matching `eng_camera_view_projection`.

    `cam_matrix` is Virtools row-major 16 floats: rows 0..2 are camera right, up,
    and forward; row 3 is camera world position. Virtools FOV is horizontal.
    """
    if len(cam_matrix) != 16 or width <= 0 or height <= 0:
        return None
    dx = float(world_point[0]) - float(cam_matrix[12])
    dy = float(world_point[1]) - float(cam_matrix[13])
    dz = float(world_point[2]) - float(cam_matrix[14])

    cx = dx * float(cam_matrix[0]) + dy * float(cam_matrix[1]) + dz * float(cam_matrix[2])
    cy = dx * float(cam_matrix[4]) + dy * float(cam_matrix[5]) + dz * float(cam_matrix[6])
    cz = dx * float(cam_matrix[8]) + dy * float(cam_matrix[9]) + dz * float(cam_matrix[10])
    if cz <= 1e-4:
        return None

    half_fov = fov_rad * 0.5
    scale = math.cos(half_fov) / math.sin(half_fov)
    aspect = float(width) / float(height)
    ndc_x = (cx / cz) * scale
    ndc_y = (cy / cz) * scale * aspect
    sx = (1.0 + ndc_x) * 0.5 * float(width)
    sy = (1.0 - ndc_y) * 0.5 * float(height)
    return sx, sy, cz


def project_world_disc_mask(
    center: Sequence[float],
    radius: float,
    cam_matrix: Sequence[float],
    width: int,
    height: int,
    *,
    fov_rad: float = _DEFAULT_FOV_RAD,
    pad_px: int = 4,
) -> tuple[np.ndarray, tuple[int, int, int, int] | None]:
    """Build a `(height, width)` boolean mask covering a horizontal world-space disc."""
    mask = np.zeros((height, width), dtype=bool)
    cx, cy, cz = float(center[0]), float(center[1]), float(center[2])
    pts: list[tuple[float, float]] = []
    ring = [(cx, cy, cz)] + [
        (cx + radius * math.cos(a), cy, cz + radius * math.sin(a))
        for a in (k * math.pi / 4.0 for k in range(8))
    ]
    for pt in ring:
        proj = project_world_point(pt, cam_matrix, width, height, fov_rad=fov_rad)
        if proj is not None:
            pts.append((proj[0], proj[1]))
    if not pts:
        return mask, None

    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    x0 = max(0, int(math.floor(min(xs))) - pad_px)
    x1 = min(width, int(math.ceil(max(xs))) + pad_px)
    y0 = max(0, int(math.floor(min(ys))) - pad_px)
    y1 = min(height, int(math.ceil(max(ys))) + pad_px)
    if x1 <= x0 or y1 <= y0:
        return mask, None
    mask[y0:y1, x0:x1] = True
    return mask, (x0, y0, x1, y1)


def _matrix_from_observed(entry: dict[str, Any]) -> list[float]:
    return [float(entry[f'm{i}']) for i in range(16)]


def _select_active_ball(
    observed: dict[str, list[float]],
    cam_matrix: list[float] | None,
) -> tuple[str, tuple[float, float, float]]:
    """Choose the live ball entity from `observed_entities` (closest to `InGameCam` look ray)."""
    candidates: list[tuple[str, tuple[float, float, float]]] = []
    for name in ('Ball_Wood', 'Ball_Stone', 'Ball_Paper'):
        mat = observed.get(name)
        if mat is not None:
            candidates.append((name, (mat[12], mat[13], mat[14])))
    if not candidates:
        raise RuntimeError('No Ball_Wood/Ball_Stone/Ball_Paper entity observed in headless run')

    # Prefer the ball aligned with InGameCam's forward sightline (dist ~41.3u).
    if cam_matrix is not None:
        ex, ey, ez = cam_matrix[12], cam_matrix[13], cam_matrix[14]
        fx, fy, fz = cam_matrix[8], cam_matrix[9], cam_matrix[10]
        best_name, best_pos, best_score = candidates[0][0], candidates[0][1], float('inf')
        for name, pos in candidates:
            dx, dy, dz = pos[0] - ex, pos[1] - ey, pos[2] - ez
            along = dx * fx + dy * fy + dz * fz
            if along <= 1.0:
                score = 1e9 + abs(along)
            else:
                px = dx - along * fx
                py = dy - along * fy
                pz = dz - along * fz
                perp = math.sqrt(px * px + py * py + pz * pz)
                score = perp + 0.05 * abs(along - 41.34)
            if score < best_score:
                best_name, best_pos, best_score = name, pos, score
        return best_name, best_pos

    for name, pos in candidates:
        if abs(pos[0]) > 1e-4 or abs(pos[1]) > 1e-4 or abs(pos[2]) > 1e-4:
            return name, pos
    return candidates[0]


def strip_shadow_group(src_nmo: Path, dst_nmo: Path, nmo: Nmo) -> int:
    """Write a copy of `src_nmo` with all members removed from the `Shadow` CKGroup."""
    src_nmo = Path(src_nmo).resolve()
    dst_nmo = Path(dst_nmo).resolve()
    dst_nmo.parent.mkdir(parents=True, exist_ok=True)
    groups = nmo.groups(src_nmo)
    members = groups.get('Shadow') or []
    member_ids = [str(m['id']) for m in members if m.get('id') is not None]
    if not member_ids:
        shutil.copyfile(src_nmo, dst_nmo)
        return 0
    nmo.run('group', 'remove', '--name', 'Shadow', *member_ids, str(src_nmo), '-o', str(dst_nmo))
    return len(member_ids)


def render_headless_shot(
    level_nmo: Path,
    nmo: Nmo,
    game: Path,
    shot_path: Path,
    *,
    frame: int = _DEFAULT_SHOT_FRAME,
    steer_points: Sequence[Sequence[float]] | None = None,
    steer_start_frame: int | None = None,
    sector: int = 1,
    seed: int = 1,
    extra_observe: Sequence[str] = (),
) -> dict[str, Any]:
    """Run `nmo behavior run --headless --shot` and return image metadata + observed matrices."""
    if frame < 1:
        raise ValueError(f'shot frame must be >= 1, got {frame}')
    level_nmo = Path(level_nmo).resolve()
    game = Path(game).resolve()
    shot_path = Path(shot_path).resolve()
    shot_path.parent.mkdir(parents=True, exist_ok=True)
    base = harness.ensure(nmo)

    observe_names = ['InGameCam', 'Ball_Wood', 'Ball_Stone', 'Ball_Paper', *extra_observe]
    with tempfile.TemporaryDirectory(prefix='.nmo-shadow-run-') as tmp:
        work = Path(tmp)
        shutil.copyfile(level_nmo, work / 'Level_01.NMO')
        cmd = [
            nmo.executable,
            '-f',
            'json',
            'behavior',
            'run',
            '--headless',
            '--physics',
            'ivp',
            '--delta',
            _FRAME_MS,
            '--frames',
            str(frame),
            '--seed',
            str(seed),
            '--write',
            str(work),
            '--path',
            str(game),
            '--observe',
            ','.join(observe_names),
            '--shot',
            f'{shot_path}@{frame}',
        ]
        if steer_points:
            start_f = steer_start_frame if steer_start_frame is not None else steer_from(sector)
            cmd += [
                '--steer',
                f'{steer_text(list(steer_points))}@{start_f}',
                '--steer-object',
                BALLS,
            ]
        cmd.append(str(base))
        res = subprocess.run(
            cmd,
            cwd=game,
            capture_output=True,
            text=True,
            check=False,
            encoding='utf-8',
            errors='replace',
        )
        if res.returncode != 0:
            raise RuntimeError(
                f'headless render failed (rc={res.returncode}): {res.stderr.strip()}'
            )
        if not shot_path.is_file():
            raise RuntimeError(f'headless render did not write screenshot {shot_path}')

    payload = json.loads(res.stdout)['data']
    observed: dict[str, list[float]] = {}
    for ent in payload.get('observed_entities') or ():
        if ent.get('found'):
            observed[str(ent['name'])] = _matrix_from_observed(ent)
    cam_matrix = observed.get('InGameCam')
    ball_name, ball_pos = _select_active_ball(observed, cam_matrix)
    with Image.open(shot_path) as img:
        width, height = img.size
    return {
        'shot': str(shot_path),
        'frame': frame,
        'width': width,
        'height': height,
        'camera_matrix': cam_matrix,
        'ball_name': ball_name,
        'ball_position': list(ball_pos),
        'observed': observed,
    }


def _detect_upper_deck_heights(
    level_nmo: Path,
    nmo: Nmo,
    ball_pos: Sequence[float],
    *,
    search_radius: float = _UPPER_ROI_RADIUS,
    min_gap: float = _UPPER_MIN_GAP,
    max_height: float = _SHADOW_MAX_HEIGHT,
) -> list[float]:
    """Find visible upward `Shadow` surface elevations directly above `ball_pos`."""
    bx, by, bz = float(ball_pos[0]), float(ball_pos[1]), float(ball_pos[2])
    y_lo = by + min_gap
    y_hi = by + max_height
    x0, x1 = bx - search_radius, bx + search_radius
    z0, z1 = bz - search_radius, bz + search_radius

    buckets: dict[int, list[float]] = {}
    for obj in load_level(level_nmo, nmo, hidden=False):
        if 'Shadow' not in obj.groups:
            continue
        for tri in obj.triangles:
            if len(tri.points) != 3:
                continue
            pa, pb, pc = tri.points
            if max(pa[0], pb[0], pc[0]) < x0 or min(pa[0], pb[0], pc[0]) > x1:
                continue
            if max(pa[2], pb[2], pc[2]) < z0 or min(pa[2], pb[2], pc[2]) > z1:
                continue
            ty_max = max(pa[1], pb[1], pc[1])
            ty_min = min(pa[1], pb[1], pc[1])
            if ty_max < y_lo or ty_min > y_hi:
                continue
            ux, uy, uz = pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]
            vx, vy, vz = pc[0] - pa[0], pc[1] - pa[1], pc[2] - pa[2]
            nx = uy * vz - uz * vy
            ny = uz * vx - ux * vz
            nz = ux * vy - uy * vx
            ln = math.sqrt(nx * nx + ny * ny + nz * nz)
            if ln > 1e-6 and ny / ln > 0.5:
                cy = (pa[1] + pb[1] + pc[1]) / 3.0
                if y_lo <= cy <= y_hi:
                    key = int(round(cy * 2.0))
                    buckets.setdefault(key, []).append(cy)
    return sorted(sum(vals) / len(vals) for vals in buckets.values())


def _region_metrics(delta: np.ndarray, mask: np.ndarray, pixel_threshold: float) -> dict[str, Any]:
    roi_pixels = int(mask.sum())
    if roi_pixels == 0:
        return {
            'roi_pixels': 0,
            'peak_delta': 0.0,
            'mean_delta': 0.0,
            'changed_pixels': 0,
            'changed_ratio': 0.0,
        }
    vals = delta[mask]
    changed = int((vals > pixel_threshold).sum())
    return {
        'roi_pixels': roi_pixels,
        'peak_delta': round(float(vals.max()), 3),
        'mean_delta': round(float(vals.mean()), 4),
        'changed_pixels': changed,
        'changed_ratio': round(changed / roi_pixels, 4),
    }


def evaluate_shadow_differential(
    subject_rgb: np.ndarray,
    shadow_off_rgb: np.ndarray,
    lower_mask: np.ndarray,
    upper_mask: np.ndarray,
    *,
    rules: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Evaluate active-shadow positive control and upper-deck bleed on two RGB arrays."""
    cfg = dict(SHADOW_REGRESSION_RULES)
    if rules:
        cfg.update(rules)
    px_thresh = float(cfg['pixel_delta_threshold'])
    active_min_peak = float(cfg['active_shadow_min_peak_delta'])
    active_min_px = int(cfg['active_shadow_min_changed_pixels'])
    bleed_max_peak = float(cfg['bleed_max_peak_delta'])
    bleed_max_px = int(cfg['bleed_max_changed_pixels'])

    subj = np.asarray(subject_rgb, dtype=np.float32)
    ref = np.asarray(shadow_off_rgb, dtype=np.float32)
    if subj.shape != ref.shape or subj.ndim != 3 or subj.shape[2] < 3:
        raise ValueError(
            f'Expected matching (H, W, 3+) RGB arrays, got {subj.shape} vs {ref.shape}'
        )

    delta = np.abs(subj[:, :, :3] - ref[:, :, :3]).max(axis=2)
    disjoint_upper = upper_mask & (~lower_mask)
    active = _region_metrics(delta, lower_mask, px_thresh)
    bleed = _region_metrics(delta, disjoint_upper, px_thresh)
    full = _region_metrics(delta, np.ones(delta.shape, dtype=bool), px_thresh)

    active_ok = (
        active['changed_pixels'] >= active_min_px and active['peak_delta'] >= active_min_peak
    )
    bleed_checked = bleed['roi_pixels'] > 0
    bleed_detected = bleed_checked and (
        bleed['changed_pixels'] > bleed_max_px or bleed['peak_delta'] > bleed_max_peak
    )

    codes: list[str] = []
    messages: list[str] = []
    if not active_ok:
        codes.append('shadow_system_inactive')
        messages.append(
            f'Active floor shadow missing in ball footprint ROI: '
            f'changed_pixels={active["changed_pixels"]} (min {active_min_px}), '
            f'peak_delta={active["peak_delta"]} (min {active_min_peak})'
        )
    if bleed_detected:
        codes.append('shadow_bleed_detected')
        messages.append(
            f'Upper-deck shadow bleed detected: '
            f'changed_pixels={bleed["changed_pixels"]} (max {bleed_max_px}), '
            f'peak_delta={bleed["peak_delta"]} (max {bleed_max_peak})'
        )

    return {
        'status': 'failed' if codes else 'passed',
        'codes': codes,
        'messages': messages,
        'active_shadow_ok': active_ok,
        'bleed_checked': bleed_checked,
        'bleed_detected': bleed_detected,
        'active_shadow': active,
        'upper_bleed': bleed,
        'full_frame': full,
        'thresholds': {
            'pixel_delta_threshold': px_thresh,
            'active_shadow_min_peak_delta': active_min_peak,
            'active_shadow_min_changed_pixels': active_min_px,
            'bleed_max_peak_delta': bleed_max_peak,
            'bleed_max_changed_pixels': bleed_max_px,
        },
    }


def _save_diff_sheet(
    subject_rgb: np.ndarray,
    shadow_off_rgb: np.ndarray,
    lower_box: tuple[int, int, int, int] | None,
    upper_boxes: Sequence[tuple[int, int, int, int]],
    out_path: Path,
) -> None:
    h, w, _ = subject_rgb.shape
    delta = np.abs(subject_rgb - shadow_off_rgb).max(axis=2)
    heat = np.zeros((h, w, 3), dtype=np.uint8)
    scaled = np.clip(delta * 4.0, 0, 255).astype(np.uint8)
    heat[:, :, 0] = scaled
    heat[:, :, 1] = np.clip(delta * 1.5, 0, 255).astype(np.uint8)
    heat[:, :, 2] = np.where(delta > 15.0, 64, 0).astype(np.uint8)

    panel_a = Image.fromarray(np.clip(subject_rgb, 0, 255).astype(np.uint8))
    panel_b = Image.fromarray(np.clip(shadow_off_rgb, 0, 255).astype(np.uint8))
    panel_c = Image.fromarray(heat)
    sheet = Image.new('RGB', (w * 3 + 16, h + 24), (16, 16, 20))
    draw = ImageDraw.Draw(sheet)
    for idx, (title, panel) in enumerate(
        (
            ('Subject (Shadow On)', panel_a),
            ('Reference (Shadow Off)', panel_b),
            ('Diff x4 + ROIs', panel_c),
        )
    ):
        ox = idx * (w + 8)
        draw.text((ox + 6, 4), title, fill=(230, 230, 230))
        sheet.paste(panel, (ox, 20))
        if idx in (0, 2):
            if lower_box is not None:
                x0, y0, x1, y1 = lower_box
                draw.rectangle([ox + x0, 20 + y0, ox + x1, 20 + y1], outline=(0, 220, 90), width=2)
            for ubox in upper_boxes:
                x0, y0, x1, y1 = ubox
                draw.rectangle([ox + x0, 20 + y0, ox + x1, 20 + y1], outline=(255, 64, 64), width=2)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    sheet.save(out_path)


def verify_shadow_render(
    level_nmo: Path,
    nmo: Nmo,
    game: Path,
    *,
    frame: int = _DEFAULT_SHOT_FRAME,
    steer_points: Sequence[Sequence[float]] | None = None,
    steer_start_frame: int | None = None,
    sector: int = 1,
    upper_deck_y: float | Sequence[float] | None = None,
    disable_shadow_system: bool = False,
    diff_out: Path | None = None,
    rules: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Run headless positive-control shadow differential regression on `level_nmo`."""
    level_nmo = Path(level_nmo).resolve()
    game = Path(game).resolve()
    with tempfile.TemporaryDirectory(prefix='.nmo-shadow-verify-') as tmp:
        stage = Path(tmp)
        off_nmo = stage / 'shadow_off.nmo'
        removed = strip_shadow_group(level_nmo, off_nmo, nmo)
        subject_nmo = off_nmo if disable_shadow_system else level_nmo

        subj_shot = stage / 'subject.png'
        off_shot = stage / 'shadow_off.png'
        subj_meta = render_headless_shot(
            subject_nmo,
            nmo,
            game,
            subj_shot,
            frame=frame,
            steer_points=steer_points,
            steer_start_frame=steer_start_frame,
            sector=sector,
        )
        off_meta = render_headless_shot(
            off_nmo,
            nmo,
            game,
            off_shot,
            frame=frame,
            steer_points=steer_points,
            steer_start_frame=steer_start_frame,
            sector=sector,
        )

        subj_rgb = np.asarray(Image.open(subj_shot).convert('RGB'), dtype=np.float32)
        off_rgb = np.asarray(Image.open(off_shot).convert('RGB'), dtype=np.float32)

    cam_matrix = subj_meta['camera_matrix']
    if cam_matrix is None:
        raise RuntimeError('InGameCam matrix unavailable from headless run')
    ball_pos = subj_meta['ball_position']
    width, height = int(subj_meta['width']), int(subj_meta['height'])

    lower_center = (ball_pos[0], ball_pos[1] - BALL_RADIUS, ball_pos[2])
    lower_mask, lower_box = project_world_disc_mask(
        lower_center, _LOWER_ROI_RADIUS, cam_matrix, width, height
    )

    if upper_deck_y is None:
        upper_ys = _detect_upper_deck_heights(level_nmo, nmo, ball_pos)
    elif isinstance(upper_deck_y, (int, float)):
        upper_ys = [float(upper_deck_y)]
    else:
        upper_ys = [float(y) for y in upper_deck_y]

    upper_mask = np.zeros((height, width), dtype=bool)
    upper_boxes: list[tuple[int, int, int, int]] = []
    for uy in upper_ys:
        umask, ubox = project_world_disc_mask(
            (ball_pos[0], uy, ball_pos[2]), _UPPER_ROI_RADIUS, cam_matrix, width, height
        )
        upper_mask |= umask
        if ubox is not None:
            upper_boxes.append(ubox)

    verdict = evaluate_shadow_differential(subj_rgb, off_rgb, lower_mask, upper_mask, rules=rules)
    if diff_out is not None:
        diff_path = Path(diff_out).resolve()
        _save_diff_sheet(subj_rgb, off_rgb, lower_box, upper_boxes, diff_path)
        prov = evidence.capture(
            level_nmo,
            'shadow-render-diff',
            {
                'frame': frame,
                'disable_shadow_system': disable_shadow_system,
                'upper_deck_ys': upper_ys,
                'status': verdict['status'],
            },
            [p for p in (level_nmo, Path(nmo.executable)) if p.is_file()],
        )
        evidence.attach(diff_path, prov)

    return {
        **verdict,
        'level': str(level_nmo),
        'frame': frame,
        'shadow_receivers_in_level': removed,
        'disable_shadow_system': disable_shadow_system,
        'ball_name': subj_meta['ball_name'],
        'ball_position': [round(v, 3) for v in ball_pos],
        'upper_deck_ys': [round(v, 3) for v in upper_ys],
        'lower_roi_box': list(lower_box) if lower_box else None,
        'upper_roi_boxes': [list(b) for b in upper_boxes],
        'diff_image': str(Path(diff_out).resolve()) if diff_out is not None else None,
        'reference_ball_position': [round(v, 3) for v in off_meta['ball_position']],
    }


def compare_shadow_regression(
    old_nmo: Path,
    new_nmo: Path,
    nmo: Nmo,
    game: Path,
    *,
    frame: int = _DEFAULT_SHOT_FRAME,
    steer_points: Sequence[Sequence[float]] | None = None,
    upper_deck_y: float | Sequence[float] | None = None,
    diff_dir: Path | None = None,
) -> dict[str, Any]:
    """Run full 3-way positive-control shadow regression (old > thresh, new < thresh, shadow-off FAIL)."""
    old_res = verify_shadow_render(
        old_nmo,
        nmo,
        game,
        frame=frame,
        steer_points=steer_points,
        upper_deck_y=upper_deck_y,
        diff_out=(diff_dir / 'shadow_old_diff.png') if diff_dir else None,
    )
    new_res = verify_shadow_render(
        new_nmo,
        nmo,
        game,
        frame=frame,
        steer_points=steer_points,
        upper_deck_y=upper_deck_y,
        diff_out=(diff_dir / 'shadow_new_diff.png') if diff_dir else None,
    )
    off_res = verify_shadow_render(
        new_nmo,
        nmo,
        game,
        frame=frame,
        steer_points=steer_points,
        upper_deck_y=upper_deck_y,
        disable_shadow_system=True,
        diff_out=(diff_dir / 'shadow_disabled_diff.png') if diff_dir else None,
    )
    old_caught = old_res['status'] == 'failed' and 'shadow_bleed_detected' in old_res['codes']
    new_passed = new_res['status'] == 'passed'
    off_caught = off_res['status'] == 'failed' and 'shadow_system_inactive' in off_res['codes']
    return {
        'status': 'passed' if (old_caught and new_passed and off_caught) else 'failed',
        'old_bleed_caught': old_caught,
        'new_clean_passed': new_passed,
        'shadow_off_caught': off_caught,
        'old': old_res,
        'new': new_res,
        'shadow_disabled': off_res,
    }
