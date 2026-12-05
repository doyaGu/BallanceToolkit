"""Multi-layer diagnostic scene exporter built directly on `nmo scene export`.

Reuses `nmo scene export` for authoritative `.nmo -> .glb` level geometry and
appends toggleable diagnostic overlay layers (`DIAG_DeathZones`, `DIAG_Passages`,
`DIAG_Markers`, `DIAG_Anchors`, `DIAG_ShadowChunks`, and opt-in `DIAG_Trace`).

Hard invariant:
  When `trace` is NOT explicitly provided (`trace=None`), ZERO trajectory nodes,
  meshes, materials, or accessors are emitted — even if `steer.csv` exists in
  the level project directory.
"""

from __future__ import annotations

import csv
import json
import math
import shutil
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Iterable

from ..core.gltf import DiagnosticMeshSpec, Vec3, Vec4, append_meshes_to_glb
from ..core.nmo import Nmo
from ..core.obj import Box
from ..core.registry import Registry, load_spec
from ..core.space import bounds
from ..game.catalog import mechanism_of
from ..extract.scene import SceneObject, load as load_scene

DIAGNOSTIC_CONFIG: dict[str, Any] = load_spec('gltf_rules')['diagnostic_layers']
LAYER_SPECS: dict[str, dict[str, Any]] = {
    name: dict(cfg) for name, cfg in DIAGNOSTIC_CONFIG['layers'].items()
}
DEFAULT_DIAGNOSTIC_LAYERS: tuple[str, ...] = tuple(DIAGNOSTIC_CONFIG['default_layers'])
ALL_DIAGNOSTIC_LAYERS: tuple[str, ...] = tuple(LAYER_SPECS.keys())

_PASSAGE_OCCUPANCY_KINDS = frozenset({'floor passage', 'landing clearance'})


def _as_box(raw: Any) -> Box | None:
    if not isinstance(raw, (list, tuple)) or len(raw) != 6:
        return None
    vals = [float(v) for v in raw]
    if not all(math.isfinite(v) for v in vals):
        return None
    x0, x1, y0, y1, z0, z1 = vals
    return (min(x0, x1), max(x0, x1), min(y0, y1), max(y0, y1), min(z0, z1), max(z0, z1))


def _append_box(
    positions: list[Vec3],
    normals: list[Vec3],
    indices: list[int],
    box: Box,
    *,
    min_thickness: float = 0.12,
) -> None:
    x0, x1, y0, y1, z0, z1 = box
    if x1 - x0 < min_thickness:
        mx = 0.5 * (x0 + x1)
        x0, x1 = mx - 0.5 * min_thickness, mx + 0.5 * min_thickness
    if y1 - y0 < min_thickness:
        my = 0.5 * (y0 + y1)
        y0, y1 = my - 0.5 * min_thickness, my + 0.5 * min_thickness
    if z1 - z0 < min_thickness:
        mz = 0.5 * (z0 + z1)
        z0, z1 = mz - 0.5 * min_thickness, mz + 0.5 * min_thickness

    # Virtools left-handed Y-up: outward normals match (b - a) x (c - a).
    faces = (
        ((0.0, 1.0, 0.0), ((x0, y1, z0), (x1, y1, z0), (x1, y1, z1), (x0, y1, z1))),
        ((0.0, -1.0, 0.0), ((x0, y0, z0), (x0, y0, z1), (x1, y0, z1), (x1, y0, z0))),
        ((1.0, 0.0, 0.0), ((x1, y0, z0), (x1, y0, z1), (x1, y1, z1), (x1, y1, z0))),
        ((-1.0, 0.0, 0.0), ((x0, y0, z0), (x0, y1, z0), (x0, y1, z1), (x0, y0, z1))),
        ((0.0, 0.0, 1.0), ((x0, y0, z1), (x0, y1, z1), (x1, y1, z1), (x1, y0, z1))),
        ((0.0, 0.0, -1.0), ((x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0))),
    )
    for nrm, corners in faces:
        base = len(positions)
        positions.extend(corners)
        normals.extend((nrm, nrm, nrm, nrm))
        indices.extend((base, base + 1, base + 2, base, base + 2, base + 3))


def _append_octahedron(
    positions: list[Vec3],
    normals: list[Vec3],
    indices: list[int],
    center: Vec3,
    *,
    radius: float = 1.4,
    height: float = 2.8,
) -> None:
    cx, cy, cz = center
    top = (cx, cy + height, cz)
    bot = (cx, cy, cz)
    mid_y = cy + 0.5 * height
    ring = (
        (cx + radius, mid_y, cz),
        (cx, mid_y, cz + radius),
        (cx - radius, mid_y, cz),
        (cx, mid_y, cz - radius),
    )

    def _emit_tri(a: Vec3, b: Vec3, c: Vec3) -> None:
        ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
        vx, vy, vz = c[0] - a[0], c[1] - a[1], c[2] - a[2]
        nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
        ln = math.sqrt(nx * nx + ny * ny + nz * nz)
        nrm = (nx / ln, ny / ln, nz / ln) if ln > 1e-12 else (0.0, 1.0, 0.0)
        base = len(positions)
        positions.extend((a, b, c))
        normals.extend((nrm, nrm, nrm))
        indices.extend((base, base + 1, base + 2))

    for i in range(4):
        p0 = ring[i]
        p1 = ring[(i + 1) % 4]
        _emit_tri(top, p1, p0)
        _emit_tri(bot, p0, p1)


def _append_trace_ribbon(
    positions: list[Vec3],
    normals: list[Vec3],
    indices: list[int],
    points: list[Vec3],
    *,
    half_width: float = 0.45,
    y_offset: float = 0.35,
) -> None:
    if len(points) < 2:
        return
    up = (0.0, 1.0, 0.0)
    for i in range(len(points) - 1):
        ax, ay, az = points[i]
        bx, by, bz = points[i + 1]
        dx, dz = bx - ax, bz - az
        horiz = math.hypot(dx, dz)
        if horiz > 1e-6:
            # Perpendicular vector in XZ plane.
            sx = (-dz / horiz) * half_width
            sz = (dx / horiz) * half_width
        else:
            sx, sz = half_width, 0.0
        a0 = (ax - sx, ay + y_offset, az - sz)
        a1 = (ax + sx, ay + y_offset, az + sz)
        b1 = (bx + sx, by + y_offset, bz + sz)
        b0 = (bx - sx, by + y_offset, bz - sz)
        base = len(positions)
        positions.extend((a0, a1, b1, b0))
        normals.extend((up, up, up, up))
        indices.extend((base, base + 1, base + 2, base, base + 2, base + 3))


def load_trace_points(path: Path, *, min_step: float = 0.05) -> list[Vec3]:
    """Load ball trajectory `(x, y, z)` samples from an explicitly supplied CSV file."""
    path = Path(path)
    if not path.is_file():
        raise ValueError(f'trace CSV not found: {path}')
    with path.open(encoding='utf-8', newline='') as stream:
        reader = csv.DictReader(stream)
        if not reader.fieldnames:
            raise ValueError(f'trace CSV has no header row: {path}')
        lookup = {col.strip().lower(): col for col in reader.fieldnames if col}
        col_triplet: tuple[str, str, str] | None = None
        for cand in (('x', 'y', 'z'), ('ball_x', 'ball_y', 'ball_z'), ('px', 'py', 'pz')):
            if all(c in lookup for c in cand):
                col_triplet = (lookup[cand[0]], lookup[cand[1]], lookup[cand[2]])
                break
        if col_triplet is None:
            raise ValueError(
                f'trace CSV {path} must contain (x, y, z) or (ball_x, ball_y, ball_z) columns'
            )
        cx, cy, cz = col_triplet
        points: list[Vec3] = []
        for row in reader:
            try:
                pt = (float(row[cx]), float(row[cy]), float(row[cz]))
            except (TypeError, ValueError, KeyError):
                continue
            if not all(math.isfinite(v) for v in pt):
                continue
            if not points or math.dist(points[-1], pt) >= min_step:
                points.append(pt)
    return points


@dataclass
class DiagnosticContext:
    source: Path
    project_dir: Path | None
    scene_objects: list[SceneObject]
    trace_path: Path | None

    def read_sidecar(self, filename: str) -> dict[str, Any] | None:
        if self.project_dir is None:
            return None
        path = self.project_dir / filename
        if not path.is_file():
            return None
        data = json.loads(path.read_text(encoding='utf-8'))
        return data if isinstance(data, dict) else None


LayerBuilder = Callable[[DiagnosticContext, dict[str, Any]], DiagnosticMeshSpec | None]
DIAGNOSTIC_LAYER_BUILDERS: Registry[LayerBuilder] = Registry('diagnostic_layer_builder')


def _spec_from_buffers(
    cfg: dict[str, Any],
    layer_key: str,
    positions: list[Vec3],
    normals: list[Vec3],
    indices: list[int],
    extras: dict[str, Any] | None = None,
) -> DiagnosticMeshSpec | None:
    if not positions or not indices:
        return None
    raw_color = cfg['color']
    color: Vec4 = (float(raw_color[0]), float(raw_color[1]), float(raw_color[2]), float(raw_color[3]))
    node_name = str(cfg['node_name'])
    return DiagnosticMeshSpec(
        node_name=node_name,
        material_name=f'{node_name}_Mat',
        color=color,
        positions=positions,
        normals=normals,
        indices=indices,
        double_sided=bool(cfg.get('double_sided', True)),
        virtools_coords=True,
        extras={'ballance_diagnostic_layer': layer_key, **(extras or {})},
    )


@DIAGNOSTIC_LAYER_BUILDERS.decorator('death_zones')
def _build_death_zones(ctx: DiagnosticContext, cfg: dict[str, Any]) -> DiagnosticMeshSpec | None:
    boxes: list[Box] = []
    dz = ctx.read_sidecar('death_zones.json')
    if dz and isinstance(dz.get('boxes'), list):
        for raw in dz['boxes']:
            box = _as_box(raw)
            if box is not None:
                boxes.append(box)
    if not boxes:
        for obj in ctx.scene_objects:
            if 'DepthTestCubes' in obj.groups and obj.triangles:
                pts = [p for t in obj.triangles for p in t.points]
                if pts:
                    boxes.append(bounds(pts))
    positions: list[Vec3] = []
    normals: list[Vec3] = []
    indices: list[int] = []
    for box in boxes:
        _append_box(positions, normals, indices, box)
    return _spec_from_buffers(cfg, 'death_zones', positions, normals, indices, {'count': len(boxes)})


@DIAGNOSTIC_LAYER_BUILDERS.decorator('passages')
def _build_passages(ctx: DiagnosticContext, cfg: dict[str, Any]) -> DiagnosticMeshSpec | None:
    sc = ctx.read_sidecar('spatial_constraints.json')
    if not sc:
        return None
    boxes: list[Box] = []
    for occ in sc.get('occupancy') or ():
        if isinstance(occ, dict) and occ.get('kind') in _PASSAGE_OCCUPANCY_KINDS:
            box = _as_box(occ.get('box'))
            if box is not None:
                boxes.append(box)
    if not boxes:
        for item in sc.get('passages') or ():
            if isinstance(item, dict):
                box = _as_box(item.get('box'))
                if box is not None:
                    boxes.append(box)
    positions: list[Vec3] = []
    normals: list[Vec3] = []
    indices: list[int] = []
    for box in boxes:
        _append_box(positions, normals, indices, box)
    return _spec_from_buffers(cfg, 'passages', positions, normals, indices, {'count': len(boxes)})


@DIAGNOSTIC_LAYER_BUILDERS.decorator('markers')
def _build_markers(ctx: DiagnosticContext, cfg: dict[str, Any]) -> DiagnosticMeshSpec | None:
    positions: list[Vec3] = []
    normals: list[Vec3] = []
    indices: list[int] = []
    marker_names: list[str] = []
    for obj in ctx.scene_objects:
        is_marker = obj.name.startswith(('PS_', 'PC_', 'PR_', 'PE_')) or (
            mechanism_of(obj.name, obj.groups) is not None
        )
        if not is_marker:
            continue
        marker_names.append(obj.name)
        _append_octahedron(positions, normals, indices, obj.at)
    return _spec_from_buffers(
        cfg, 'markers', positions, normals, indices, {'count': len(marker_names), 'items': marker_names}
    )


@DIAGNOSTIC_LAYER_BUILDERS.decorator('anchors')
def _build_anchors(ctx: DiagnosticContext, cfg: dict[str, Any]) -> DiagnosticMeshSpec | None:
    data = ctx.read_sidecar('gltf_anchors.json')
    if not data or not isinstance(data.get('anchors'), list):
        return None
    positions: list[Vec3] = []
    normals: list[Vec3] = []
    indices: list[int] = []
    anchor_items: list[dict[str, Any]] = []
    for anchor in data['anchors']:
        if not isinstance(anchor, dict):
            continue
        pos = anchor.get('position')
        if not isinstance(pos, (list, tuple)) or len(pos) != 3:
            continue
        pt = (float(pos[0]), float(pos[1]), float(pos[2]))
        if not all(math.isfinite(v) for v in pt):
            continue
        _append_octahedron(positions, normals, indices, pt, radius=1.2, height=2.4)
        anchor_items.append({'node': anchor.get('node'), 'kind': anchor.get('kind')})
    return _spec_from_buffers(
        cfg, 'anchors', positions, normals, indices, {'count': len(anchor_items), 'items': anchor_items}
    )


@DIAGNOSTIC_LAYER_BUILDERS.decorator('shadow_chunks')
def _build_shadow_chunks(ctx: DiagnosticContext, cfg: dict[str, Any]) -> DiagnosticMeshSpec | None:
    positions: list[Vec3] = []
    normals: list[Vec3] = []
    indices: list[int] = []
    chunks: list[str] = []
    for obj in ctx.scene_objects:
        if 'Shadow' not in obj.groups or not obj.triangles:
            continue
        pts = [p for t in obj.triangles for p in t.points]
        if not pts:
            continue
        x0, x1, y0, y1, z0, z1 = bounds(pts)
        _append_box(positions, normals, indices, (x0, x1, y0, y1 + 0.08, z0, z1))
        chunks.append(obj.name)
    return _spec_from_buffers(
        cfg, 'shadow_chunks', positions, normals, indices, {'count': len(chunks), 'chunks': chunks}
    )


@DIAGNOSTIC_LAYER_BUILDERS.decorator('trace')
def _build_trace(ctx: DiagnosticContext, cfg: dict[str, Any]) -> DiagnosticMeshSpec | None:
    # Hard invariant: never emit a trajectory mesh unless trace_path was explicitly supplied.
    if ctx.trace_path is None:
        return None
    points = load_trace_points(ctx.trace_path)
    if len(points) < 2:
        return None
    positions: list[Vec3] = []
    normals: list[Vec3] = []
    indices: list[int] = []
    _append_trace_ribbon(
        positions,
        normals,
        indices,
        points,
        half_width=float(cfg.get('ribbon_half_width', 0.45)),
        y_offset=float(cfg.get('y_offset', 0.35)),
    )
    return _spec_from_buffers(
        cfg,
        'trace',
        positions,
        normals,
        indices,
        {'samples': len(points), 'source': ctx.trace_path.name},
    )


def resolve_diagnostic_layers(
    layers: Iterable[str] | None, *, trace: Path | None
) -> list[str]:
    """Validate and resolve diagnostic layers while enforcing the opt-in trace invariant."""
    if layers is None:
        selected = list(DEFAULT_DIAGNOSTIC_LAYERS)
    else:
        selected = []
        for raw in layers:
            key = str(raw).strip()
            if not key:
                continue
            if key not in LAYER_SPECS:
                raise ValueError(
                    f'unknown diagnostic layer {key!r} (valid: {sorted(LAYER_SPECS)})'
                )
            if key not in selected:
                selected.append(key)

    if trace is None:
        # Hard invariant: zero trajectory nodes when --trace is omitted.
        selected = [k for k in selected if k != 'trace']
    elif 'trace' not in selected:
        selected.append('trace')
    return selected


def build_diagnostic_specs(
    ctx: DiagnosticContext, *, layers: Iterable[str] | None = None
) -> list[tuple[str, DiagnosticMeshSpec]]:
    """Build diagnostic layer specs for a parsed scene context."""
    resolved = resolve_diagnostic_layers(layers, trace=ctx.trace_path)
    out: list[tuple[str, DiagnosticMeshSpec]] = []
    for key in resolved:
        builder = DIAGNOSTIC_LAYER_BUILDERS.get(key)
        spec = builder(ctx, LAYER_SPECS[key])
        if spec is not None:
            out.append((key, spec))
    return out


def export_diagnostic_glb(
    source: Path,
    output_glb: Path,
    nmo: Nmo,
    *,
    layers: Iterable[str] | None = None,
    trace: Path | None = None,
) -> dict[str, Any]:
    """Export a `.nmo` or built project folder to GLB via `nmo scene export` plus diagnostic layers."""
    source = Path(source).resolve()
    output_glb = Path(output_glb).resolve()
    trace_path = Path(trace).resolve() if trace is not None else None
    if trace_path is not None and not trace_path.is_file():
        raise ValueError(f'trace CSV not found: {trace_path}')

    resolved_layers = resolve_diagnostic_layers(layers, trace=trace_path)
    is_dir = source.is_dir()
    if not is_dir and not source.is_file():
        raise ValueError(f'scene export source not found: {source}')
    if is_dir and not (source / 'manifest.json').is_file():
        raise ValueError(f'project folder missing manifest.json: {source}')

    output_glb.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='.nmo-scene-export-', dir=output_glb.parent) as tmp:
        stage = Path(tmp)
        if is_dir:
            level_nmo = stage / 'level.nmo'
            nmo.run('patch', 'apply', '--project', str(source / 'manifest.json'), '-o', str(level_nmo))
        else:
            level_nmo = source

        base_glb = stage / 'base.glb'
        if hasattr(nmo, 'export_gltf'):
            nmo.export_gltf(level_nmo, base_glb)
        else:
            nmo.run('scene', 'export', str(level_nmo), '-o', str(base_glb))

        scene_objects = load_scene(source, nmo, hidden=True) if resolved_layers else []
        ctx = DiagnosticContext(
            source=source,
            project_dir=source if is_dir else None,
            scene_objects=scene_objects,
            trace_path=trace_path,
        )
        built = build_diagnostic_specs(ctx, layers=resolved_layers)
        layer_keys = [key for key, _ in built]
        specs = [spec for _, spec in built]

        if specs:
            meta = append_meshes_to_glb(base_glb, specs, output_glb)
        else:
            shutil.copyfile(base_glb, output_glb)
            meta = {
                'output': str(output_glb),
                'size_bytes': output_glb.stat().st_size,
                'appended_nodes': [],
            }

    return {
        'output': str(output_glb),
        'size_bytes': int(meta['size_bytes']),
        'source': str(source),
        'requested_layers': resolved_layers,
        'layers_emitted': layer_keys,
        'appended_nodes': list(meta['appended_nodes']),
        'trace_included': 'trace' in layer_keys,
    }


__all__ = [
    'ALL_DIAGNOSTIC_LAYERS',
    'DEFAULT_DIAGNOSTIC_LAYERS',
    'DIAGNOSTIC_CONFIG',
    'DIAGNOSTIC_LAYER_BUILDERS',
    'DiagnosticContext',
    'LAYER_SPECS',
    'build_diagnostic_specs',
    'export_diagnostic_glb',
    'load_trace_points',
    'resolve_diagnostic_layers',
]
