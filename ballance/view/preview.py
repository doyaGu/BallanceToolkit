"""Automated preview sheet generation for Ballance levels and project folders.

Produces reproducible textured panorama (`panorama.png`), mechanism-annotated
overview (`overview.png`), optional 4-way isometric review sheet (`iso_4way.png`),
and a structured `preview_manifest.json` summary. Uses in-process `libnmo`
geometry loading via `view.scene.load`.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Sequence

from ..core.nmo import Nmo
from .overlays import mechanism_labels, occlusion_overlays, route_overlays
from .render import Camera, Textures
from .scene import SceneObject, load as load_scene
from .sheet import Frame, frame as frame_scene, panels, sheet

__all__ = ['auto_scale', 'render_preview_bundle']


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
        'files': files,
    }
    manifest_path = out_dir / 'preview_manifest.json'
    manifest_path.write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')
    manifest['manifest'] = str(manifest_path)
    return manifest
