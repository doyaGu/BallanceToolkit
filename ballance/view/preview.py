"""Automated preview sheet generation for Ballance levels and project folders.

Produces reproducible textured panorama (`panorama.png`), mechanism-annotated
overview (`overview.png`), optional 4-way isometric review sheet (`iso_4way.png`),
and a structured `preview_manifest.json` summary. Uses in-process `libnmo`
geometry loading via `extract.scene.load`.
"""

from __future__ import annotations

import csv
import json
from pathlib import Path
from typing import Any, Sequence

from PIL import Image, ImageDraw

from ..core.nmo import Nmo
from ..game.catalog import CAMERA_DIRECTIONS
from ..game.measures import BALL_RADIUS
from .overlays import mechanism_labels, occlusion_overlays, route_overlays, trace_overlays
from .render import Camera, PerspectiveCamera, Textures, render_perspective
from ..extract.scene import SceneObject, load as load_scene
from .sheet import Frame, frame as frame_scene, panels, sheet

__all__ = ['auto_scale', 'render_camera_pov_sheet', 'render_preview_bundle']


def auto_scale(
    bounds: tuple[float, float, float, float, float, float],
    yaw: float,
    pitch: float,
    *,
    max_width: int = 1280,
    min_scale: float = 1.5,
    max_scale: float = 8.0,
) -> float:
    """Pick a clean pixel-per-unit scale that fits `bounds` within `max_width`."""
    probe = Camera(yaw, pitch, bounds, 1.0)
    raw_width = max(probe.width, 1)
    scale = float(max_width) / float(raw_width)
    return max(min_scale, min(max_scale, round(scale, 2)))


def _resolve_textures(game: Path | None) -> tuple[Textures, bool]:
    if game is not None:
        tex_dir = Path(game).resolve() / 'Textures'
        if tex_dir.is_dir():
            return Textures(tex_dir), True
    return Textures(None), False


def _load_route_points(source: Path) -> list[list]:
    if source.is_dir():
        rp = source / 'route_points.json'
        if rp.is_file():
            data = json.loads(rp.read_text(encoding='utf-8'))
            if isinstance(data, list):
                return data
    return []


def _load_trace_csv_rows(trace_csv: Path) -> list[dict[str, str]]:
    path = Path(trace_csv).resolve()
    if not path.is_file():
        raise ValueError(f'trace CSV not found: {path}')
    if path.suffix.lower() == '.json':
        raise ValueError(
            f'preview --trace expects a verified per-frame trajectory CSV, not a command route JSON: {path}'
        )
    with path.open(encoding='utf-8', newline='') as stream:
        reader = csv.DictReader(stream)
        fields = {c.strip().lower() for c in (reader.fieldnames or ()) if c}
        if not {'frame', 'x', 'y', 'z'}.issubset(fields):
            raise ValueError(
                f'trace CSV {path} must contain (frame, x, y, z) columns (got {sorted(fields)})'
            )
        return [row for row in reader if row.get('x') and row.get('y') and row.get('z')]


def render_preview_bundle(
    source: Path,
    out_dir: Path,
    nmo: Nmo,
    *,
    game: Path | None = None,
    yaw: float = 35.0,
    pitch: float = 38.0,
    scale: float | None = None,
    max_width: int = 1280,
    include_overview: bool = True,
    include_iso_4way: bool = False,
    route_points: Sequence[Sequence[Any]] | None = None,
    partial_occlusion_points: Sequence[Sequence[float]] = (),
    blind_spot_points: Sequence[Sequence[float]] = (),
    trace_csv: Path | None = None,
    scene: list[SceneObject] | None = None,
) -> dict[str, Any]:
    """Render standardized review PNG previews and `preview_manifest.json` into `out_dir`."""
    source = Path(source).resolve()
    out_dir = Path(out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    loaded_scene = list(scene) if scene is not None else load_scene(source, nmo, hidden=False)
    route = list(route_points) if route_points is not None else _load_route_points(source)
    framed: Frame = frame_scene(loaded_scene, route, None, None)
    textures, textured = _resolve_textures(game)
    resolved_scale = (
        float(scale)
        if scale is not None
        else auto_scale(framed.bounds, yaw, pitch, max_width=max_width)
    )

    files: dict[str, str] = {}
    # 1. Clean panorama (no overlays)
    pano_path = out_dir / 'panorama.png'
    pano_rows = panels(loaded_scene, textures, framed, ['view'], yaw, pitch, resolved_scale, [])
    sheet(pano_rows, {}).save(pano_path)
    files['panorama'] = str(pano_path)

    labels, present = mechanism_labels(loaded_scene, framed.box)
    extra_overlays: list = list(labels)
    if route:
        extra_overlays = route_overlays(route, framed.floor_y) + extra_overlays
    if partial_occlusion_points or blind_spot_points:
        extra_overlays.extend(
            occlusion_overlays(
                list(partial_occlusion_points),  # type: ignore[arg-type]
                list(blind_spot_points),  # type: ignore[arg-type]
            )
        )
    trace_rows: list[dict[str, str]] = []
    if trace_csv is not None:
        trace_rows = _load_trace_csv_rows(trace_csv)
        if trace_rows:
            extra_overlays.extend(trace_overlays(trace_rows))

    # 2. Annotated overview with mechanism labels, legend, optional route & camera markers
    if include_overview:
        overview_path = out_dir / 'overview.png'
        over_rows = panels(
            loaded_scene, textures, framed, ['view'], yaw, pitch, resolved_scale, extra_overlays
        )
        sheet(over_rows, present).save(overview_path)
        files['overview'] = str(overview_path)

    # 3. Optional 4-way isometric sheet (45 / 135 / 225 / 315 deg)
    if include_iso_4way:
        iso_scale = max(1.0, round(resolved_scale * 0.55, 2))
        iso_path = out_dir / 'iso_4way.png'
        iso_rows = panels(loaded_scene, textures, framed, ['iso'], yaw, pitch, iso_scale, extra_overlays)
        sheet(iso_rows, present).save(iso_path)
        files['iso_4way'] = str(iso_path)

    manifest = {
        'schema_version': 1,
        'source': str(source),
        'out_dir': str(out_dir),
        'textured': textured,
        'yaw': yaw,
        'pitch': pitch,
        'scale': resolved_scale,
        'bounds': [round(v, 3) for v in framed.bounds],
        'scene_objects': len(loaded_scene),
        'mechanisms_present': {m.name: count for m, count in present.items()},
        'occlusion_markers': {
            'partial': len(partial_occlusion_points),
            'blind_spots': len(blind_spot_points),
        },
        'trace_csv': str(Path(trace_csv).resolve()) if trace_csv is not None else None,
        'trace_frames': len(trace_rows),
        'files': files,
    }
    manifest_path = out_dir / 'preview_manifest.json'
    manifest_path.write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')
    manifest['manifest'] = str(manifest_path)
    return manifest


def render_camera_pov_sheet(
    scene: Sequence[SceneObject],
    target_position: Sequence[float],
    out_path: Path,
    *,
    label: str = '',
    kind: str = 'hotspot',
    details: dict[str, dict[str, Any]] | None = None,
    heading: Sequence[float] | None = None,
    lookahead_distance: float = 5.0,
    panel_size: tuple[int, int] = (320, 240),
    game: Path | None = None,
) -> Path:
    """Render a 2x2 retail-FOV (`InGameCam` 58 deg) player-POV diagnostic sheet
    for `+X`, `+Z`, `-X`, and `-Z` centered on `target_position`.
    """
    out_path = Path(out_path).resolve()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    pw, ph = int(panel_size[0]), int(panel_size[1])
    banner_h = 28
    header_h = 22
    gap = 4
    canvas_w = pw * 2 + gap
    canvas_h = banner_h + (ph + header_h) * 2 + gap
    canvas = Image.new('RGB', (canvas_w, canvas_h), (18, 20, 26))
    draw = ImageDraw.Draw(canvas)

    tx, ty, tz = float(target_position[0]), float(target_position[1]), float(target_position[2])
    ball_pos = (tx, ty + BALL_RADIUS, tz)
    la_pos: tuple[float, float, float] | None = None
    if heading is not None and len(heading) >= 2:
        la_pos = (
            tx + float(heading[0]) * lookahead_distance,
            ty + BALL_RADIUS,
            tz + float(heading[1]) * lookahead_distance,
        )

    textures, _ = _resolve_textures(game)
    detail_map = details or {}
    dir_order = tuple(CAMERA_DIRECTIONS.keys())[:4]

    title_col = (255, 95, 95) if kind in ('blind_spot', 'forced_switch') else (255, 200, 80)
    draw.text(
        (8, 7),
        f'{kind.upper()} | {label or "sample"} @ ({tx:.1f}, {ty:.1f}, {tz:.1f}) | InGameCam 58deg (+22/+35)',
        fill=title_col,
    )

    scene_list = list(scene)
    for idx, dname in enumerate(dir_order):
        off = CAMERA_DIRECTIONS[dname]
        eye = (ball_pos[0] + off[0], ball_pos[1] + off[1], ball_pos[2] + off[2])
        cam = PerspectiveCamera(eye, ball_pos, width=pw, height=ph)
        panel = render_perspective(
            scene_list,
            textures,
            cam,
            target_marker=ball_pos,
            lookahead_marker=la_pos,
        )
        col_i = idx % 2
        row_i = idx // 2
        x0 = col_i * (pw + gap)
        y0 = banner_h + row_i * (ph + header_h + gap)
        det = detail_map.get(dname)
        if det is not None:
            pct = int(round(float(det.get('occluded_fraction', 1.0)) * 100.0))
            occ_name = str(det.get('primary_occluder', '?'))
            bar_col = (110, 28, 28) if pct >= 80 else (120, 80, 20)
            bar_txt = f'{dname}: BLOCKED {pct}% ({occ_name})'
            txt_col = (255, 220, 220)
        else:
            bar_col = (24, 78, 42)
            bar_txt = f'{dname}: CLEAR'
            txt_col = (210, 255, 220)
        draw.rectangle((x0, y0, x0 + pw - 1, y0 + header_h - 1), fill=bar_col)
        draw.text((x0 + 6, y0 + 5), bar_txt[:46], fill=txt_col)
        canvas.paste(panel, (x0, y0 + header_h))

    canvas.save(out_path)
    return out_path
