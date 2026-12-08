"""Unpack a Ballance `.nmo` level file into a human-readable, repackable project folder.

Produces `manifest.json`, Wavefront OBJ meshes under `meshes/`, extracted
embedded textures under `textures/`, optional `script_graphs.json` (for
`CKBehavior` script hierarchies) and `data_arrays.json` (for `CKDataArray`
tables), plus an `unpack_info.json` summary — with zero binary `.nmo` sidecars.
Repacking with `ballance pack` reconstructs a structurally equivalent `.nmo`
verified by `ballance compare`.
"""

from __future__ import annotations

import collections
import math
import re
import shutil
import tempfile
from pathlib import Path
from typing import Any

from ..core.nmo import NativeMeshView, Nmo, compose_matrix, field_values, matrix_of, parse_floats
from ..core.nmo_native import parse_bool_field
from ..core.obj import decimal
from ..core.project import digest, write_json
from ..core.script_graphs import DATA_ARRAYS_FILE, SCRIPT_GRAPHS_FILE, ObjectAnchorTable
from .materials import export as export_class, is_embedded_texture, unpack_material_entry
from .unpack_scripts import extract_data_array, extract_script_graphs, field_u32

MANIFEST_3D_ENTITY_CLASSES: tuple[str, ...] = (
    'CK3dObject',
    'CK3dEntity',
    'CKCamera',
    'CKTargetCamera',
    'CKLight',
    'CKTargetLight',
)
MANIFEST_NON_ENTITY_CLASSES: tuple[str, ...] = (
    'CKBeObject',
    'CKDataArray',
)
MANIFEST_OBJECT_CLASSES: tuple[str, ...] = (
    MANIFEST_3D_ENTITY_CLASSES + MANIFEST_NON_ENTITY_CLASSES
)
SCRIPT_GRAPH_CLASSES: frozenset[str] = frozenset(
    {
        'CKBehavior',
        'CKBehaviorIO',
        'CKBehaviorLink',
        'CKParameterIn',
        'CKParameterOut',
        'CKParameterLocal',
        'CKParameter',
        'CKParameterOperation',
    }
)
SUPPORTED_CLASSES: frozenset[str] = (
    frozenset({'CKMesh', 'CKMaterial', 'CKTexture', 'CKGroup'})
    | frozenset(MANIFEST_OBJECT_CLASSES)
    | SCRIPT_GRAPH_CLASSES
)
_MANIFEST_3D_ENTITY_SET: frozenset[str] = frozenset(MANIFEST_3D_ENTITY_CLASSES)
_MANIFEST_OBJECT_SET: frozenset[str] = frozenset(MANIFEST_OBJECT_CLASSES)
_LIGHT_TYPE_MAP: dict[Any, str] = {
    'VX_LIGHTPOINT': 'point',
    'VX_LIGHTSPOT': 'spot',
    'VX_LIGHTDIREC': 'directional',
    1: 'point',
    2: 'spot',
    3: 'directional',
}
_IDENTITY_MATRIX: tuple[float, ...] = (
    1.0, 0.0, 0.0, 0.0,
    0.0, 1.0, 0.0, 0.0,
    0.0, 0.0, 1.0, 0.0,
    0.0, 0.0, 0.0, 1.0,
)
_SAFE_NAME_RE = re.compile(r'[^A-Za-z0-9._-]+')


def _clean_float(value: float) -> float:
    if abs(value) < 1e-12:
        return 0.0
    return float(f'{value:.9g}')


def _sanitize_stem(name: str, fallback: str) -> str:
    cleaned = _SAFE_NAME_RE.sub('_', name.strip()).strip('._')
    return cleaned or fallback


def _unique_relpath(
    folder_prefix: str,
    base: str,
    suffix: str,
    obj_id: int,
    used: set[str],
) -> str:
    candidate = f'{folder_prefix}/{base}{suffix}'
    if candidate.lower() not in used:
        used.add(candidate.lower())
        return candidate
    candidate = f'{folder_prefix}/{base}_{obj_id}{suffix}'
    idx = 2
    while candidate.lower() in used:
        candidate = f'{folder_prefix}/{base}_{obj_id}_{idx}{suffix}'
        idx += 1
    used.add(candidate.lower())
    return candidate


def _format_transform(matrix: list[float]) -> dict[str, Any] | None:
    """Format a 4x4 world matrix into concise TRS when exact, else raw 16-float matrix.

    Always emits a transform (even `[0, 0, 0]` for identity) so libnmo calls
    `nmo_entity_edit_set_world_matrix` and clears `VX_MOVEABLE_WORLDALIGNED`.
    """
    if len(matrix) != 16 or not all(math.isfinite(v) for v in matrix):
        return None
    if max(abs(a - b) for a, b in zip(matrix, _IDENTITY_MATRIX)) <= 1e-6:
        return {'position': [0.0, 0.0, 0.0]}

    pos = [_clean_float(matrix[12]), _clean_float(matrix[13]), _clean_float(matrix[14])]
    upper_ident = (
        matrix[0], matrix[1], matrix[2], matrix[3],
        matrix[4], matrix[5], matrix[6], matrix[7],
        matrix[8], matrix[9], matrix[10], matrix[11],
        matrix[15],
    )
    target_ident = (1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 1.0)
    if max(abs(a - b) for a, b in zip(upper_ident, target_ident)) <= 1e-6:
        return {'position': pos}

    # Check exact pure Y-axis rotation (common for Ballance markers and elements).
    if (
        abs(matrix[3]) <= 1e-6
        and abs(matrix[7]) <= 1e-6
        and abs(matrix[11]) <= 1e-6
        and abs(matrix[15] - 1.0) <= 1e-6
        and abs(matrix[1]) <= 1e-6
        and abs(matrix[4]) <= 1e-6
        and abs(matrix[5] - 1.0) <= 1e-6
        and abs(matrix[6]) <= 1e-6
        and abs(matrix[9]) <= 1e-6
    ):
        deg = math.degrees(math.atan2(-matrix[2], matrix[0])) % 360.0
        deg_clean = _clean_float(deg)
        rebuilt = compose_matrix(pos, (0.0, deg_clean, 0.0), (1.0, 1.0, 1.0))
        if max(abs(a - b) for a, b in zip(matrix, rebuilt)) <= 1e-6:
            return {'position': pos, 'rotation_euler_deg': [0.0, deg_clean, 0.0]}

    return {'matrix': [_clean_float(v) for v in matrix]}


def _read_exported_obj_streams(
    obj_path: Path,
) -> tuple[
    list[tuple[float, float, float]],
    list[tuple[float, float, float]],
    list[tuple[float, float]],
]:
    positions: list[tuple[float, float, float]] = []
    normals: list[tuple[float, float, float]] = []
    uvs: list[tuple[float, float]] = []
    for line in obj_path.read_text(encoding='utf-8', errors='replace').splitlines():
        parts = line.split()
        if not parts:
            continue
        if parts[0] == 'v' and len(parts) >= 4:
            positions.append((float(parts[1]), float(parts[2]), float(parts[3])))
        elif parts[0] == 'vt' and len(parts) >= 3:
            uvs.append((float(parts[1]), float(parts[2])))
        elif parts[0] == 'vn' and len(parts) >= 4:
            normals.append((float(parts[1]), float(parts[2]), float(parts[3])))
    return positions, normals, uvs


def _parse_vertex_rgb(
    vcolors_raw: list[Any],
    expected_count: int,
) -> list[tuple[float, float, float]] | None:
    if len(vcolors_raw) != expected_count or not expected_count:
        return None
    parsed_rgb: list[tuple[float, float, float]] = []
    has_non_white = False
    for item in vcolors_raw:
        if isinstance(item, int):
            r = ((item >> 16) & 0xFF) / 255.0
            g = ((item >> 8) & 0xFF) / 255.0
            b = (item & 0xFF) / 255.0
        elif isinstance(item, str):
            parts = parse_floats(item, 4) or parse_floats(item, 3)
            if parts is None:
                r = g = b = 1.0
            elif max(parts[:3]) > 1.0:
                r, g, b = parts[0] / 255.0, parts[1] / 255.0, parts[2] / 255.0
            else:
                r, g, b = parts[0], parts[1], parts[2]
        else:
            r = g = b = 1.0
        if abs(r - 1.0) > 1e-3 or abs(g - 1.0) > 1e-3 or abs(b - 1.0) > 1e-3:
            has_non_white = True
        parsed_rgb.append((r, g, b))
    return parsed_rgb if has_non_white else None


def _extract_mesh_payload(
    mesh: NativeMeshView | dict[str, Any],
    exported_obj: Path | None = None,
    vertex_colors_override: list[Any] | None = None,
) -> tuple[
    list[tuple[float, float, float]],
    list[tuple[float, float, float]],
    list[tuple[float, float]],
    list[int],
    list[int],
    list[int],
    list[tuple[float, float, float]] | None,
    bool,
]:
    """Return (positions, normals, uvs, indices, face_mat_indices, mat_slot_ids, vertex_rgb_or_none, zero_normals_stored)."""
    if isinstance(mesh, NativeMeshView):
        positions: list[tuple[float, float, float]] = []
        normals: list[tuple[float, float, float]] = []
        uvs: list[tuple[float, float]] = []
        for px, py, pz, nx, ny, nz, u, v in mesh.iter_vertices():
            positions.append((px, py, pz))
            normals.append((nx, ny, nz))
            uvs.append((u, v))
        indices = list(mesh.unpack_indices())
        face_mats = list(mesh.face_materials or ())
        mat_ids = [int(mid) for mid in (mesh.material_ids or ())]
        vertex_rgb = (
            _parse_vertex_rgb(vertex_colors_override, len(positions))
            if vertex_colors_override is not None
            else None
        )
        return (
            positions,
            normals,
            uvs,
            indices,
            face_mats,
            mat_ids,
            vertex_rgb,
            bool(mesh.zero_normals_stored),
        )

    fields = {f['name']: f for f in mesh.get('fields', [])}
    verts_raw = fields.get('vertices', {}).get('items') or []
    faces_raw = fields.get('faces', {}).get('items') or []
    indices = [int(idx) for idx in (fields.get('face_vertex_indices', {}).get('items') or [])]
    mat_groups_raw = fields.get('material_groups', {}).get('items') or []

    mat_ids = []
    for mg in mat_groups_raw:
        mfields = {f['name']: f.get('value') for f in mg.get('fields', [])}
        mat_ids.append(int(mfields.get('material') or 0))

    positions = []
    normals = []
    uvs = []
    for vert in verts_raw:
        vf = {f['name']: f.get('value', '') for f in vert.get('fields', [])}
        positions.append(parse_floats(str(vf.get('position', '')), 3) or (0.0, 0.0, 0.0))
        normals.append(parse_floats(str(vf.get('normal', '')), 3) or (0.0, 0.0, 0.0))
        uvs.append(parse_floats(str(vf.get('uv', '')), 2) or (0.0, 0.0))

    # `nmo object export` prints floats with %.6g, whereas `nmo mesh export`
    # writes %.6f. Prefer the higher-precision exported streams while keeping
    # the raw all-zero-normal check from the CKMesh fields.
    if exported_obj is not None and exported_obj.is_file():
        all_zero_raw = all(nx == 0.0 and ny == 0.0 and nz == 0.0 for nx, ny, nz in normals)
        exp_pos, exp_nrm, exp_uv = _read_exported_obj_streams(exported_obj)
        if len(exp_pos) == len(positions):
            positions = exp_pos
        if len(exp_uv) == len(uvs):
            uvs = exp_uv
        if not all_zero_raw and len(exp_nrm) == len(normals):
            normals = exp_nrm

    face_mats = [
        int({f['name']: f.get('value') for f in face.get('fields', [])}.get('material_group_idx') or 0)
        for face in faces_raw
    ]

    vcolors_raw = fields.get('vertex_colors', {}).get('items') or []
    vertex_rgb = _parse_vertex_rgb(vcolors_raw, len(positions))
    zero_normals_stored = parse_bool_field(fields.get('zero_normals_stored', {}).get('value'))
    return positions, normals, uvs, indices, face_mats, mat_ids, vertex_rgb, zero_normals_stored


def _write_mesh_obj(
    mesh: NativeMeshView | dict[str, Any],
    obj_path: Path,
    material_name_by_id: dict[int, str],
    *,
    exported_obj: Path | None = None,
    vertex_colors_override: list[Any] | None = None,
) -> bool:
    """Write a CKMesh to Wavefront OBJ preserving exact vertices, UVs, normals, and materials.

    Returns False if the mesh has no valid triangles.
    """
    (
        positions,
        normals,
        uvs,
        indices,
        face_mats,
        mat_slot_ids,
        vertex_rgb,
        zero_normals_stored,
    ) = _extract_mesh_payload(
        mesh,
        exported_obj=exported_obj,
        vertex_colors_override=vertex_colors_override,
    )
    n_verts = len(positions)
    tri_count = len(indices) // 3
    if n_verts == 0 or tri_count == 0:
        return False

    all_zero_normals = all(nx == 0.0 and ny == 0.0 and nz == 0.0 for nx, ny, nz in normals)
    omit_normals = all_zero_normals and not zero_normals_stored
    slot_names: list[str | None] = [
        material_name_by_id.get(mid) if mid else None for mid in mat_slot_ids
    ]
    n_slots = len(slot_names)
    n_face_mats = len(face_mats)
    default_mat = slot_names[0] if n_slots else None

    unassigned_faces: list[tuple[int, int, int]] = []
    material_order: list[str] = []
    faces_by_material: dict[str, list[tuple[int, int, int]]] = {}
    for fi in range(tri_count):
        base = 3 * fi
        ia, ib, ic = indices[base], indices[base + 1], indices[base + 2]
        if ia < 0 or ib < 0 or ic < 0 or ia >= n_verts or ib >= n_verts or ic >= n_verts:
            continue
        if fi < n_face_mats:
            mg = face_mats[fi]
            mat_name = slot_names[mg] if 0 <= mg < n_slots else None
        else:
            mat_name = default_mat
        if mat_name is None:
            unassigned_faces.append((ia + 1, ib + 1, ic + 1))
        else:
            if mat_name not in faces_by_material:
                material_order.append(mat_name)
                faces_by_material[mat_name] = []
            faces_by_material[mat_name].append((ia + 1, ib + 1, ic + 1))

    if not unassigned_faces and not faces_by_material:
        return False

    lines: list[str] = ['# Unpacked by BallanceToolkit']
    if vertex_rgb is not None:
        for (px, py, pz), (r, g, b) in zip(positions, vertex_rgb):
            lines.append(
                f'v {decimal(px)} {decimal(py)} {decimal(pz)} '
                f'{decimal(r)} {decimal(g)} {decimal(b)}'
            )
    else:
        for px, py, pz in positions:
            lines.append(f'v {decimal(px)} {decimal(py)} {decimal(pz)}')

    for u, v in uvs:
        lines.append(f'vt {decimal(u)} {decimal(v)}')

    if not omit_normals:
        for nx, ny, nz in normals:
            lines.append(f'vn {decimal(nx)} {decimal(ny)} {decimal(nz)}')

    def _emit_faces(tris: list[tuple[int, int, int]]) -> None:
        if omit_normals:
            for a, b, c in tris:
                lines.append(f'f {a}/{a} {b}/{b} {c}/{c}')
        else:
            for a, b, c in tris:
                lines.append(f'f {a}/{a}/{a} {b}/{b}/{b} {c}/{c}/{c}')

    # Emit unassigned (material_id == 0) faces before any `usemtl` so libnmo
    # imports them with NMO_OBJ_NO_MATERIAL (material_id == 0).
    if unassigned_faces:
        _emit_faces(unassigned_faces)
    for mat_name in material_order:
        lines.append(f'usemtl {mat_name}')
        _emit_faces(faces_by_material[mat_name])

    obj_path.parent.mkdir(parents=True, exist_ok=True)
    obj_path.write_text('\n'.join(lines) + '\n', encoding='utf-8')
    return True


def _extract_embedded_textures(
    source: Path,
    textures: dict[int, dict],
    stage: Path,
    nmo: Nmo,
    warnings: list[str],
) -> dict[int, str]:
    """Extract all embedded CKTexture bitmaps as lossless PNGs under `textures/`."""
    embedded_ids = [tid for tid, tex in textures.items() if is_embedded_texture(tex)]
    if not embedded_ids:
        return {}

    tex_dir = stage / 'textures'
    tex_dir.mkdir(parents=True, exist_ok=True)
    used_files: set[str] = set()
    embedded_paths: dict[int, str] = {}

    with tempfile.TemporaryDirectory(prefix='.nmo-tex-', dir=stage) as tmp:
        tmp_dir = Path(tmp)
        for tid in embedded_ids:
            tex = textures[tid]
            tname = str(tex.get('name') or '')
            per_id_dir = tmp_dir / f't_{tid}'
            per_id_dir.mkdir()
            nmo.run(
                'texture',
                'extract',
                '--id',
                str(tid),
                '--format',
                'png',
                '--out-dir',
                str(per_id_dir),
                str(source),
            )
            extracted = sorted(per_id_dir.glob('*.png'))
            if not extracted:
                warnings.append(f'embedded texture #{tid} ({tname!r}) produced no PNG file')
                continue
            rel = _unique_relpath(
                'textures',
                _sanitize_stem(tname, f'texture_{tid}'),
                '.png',
                tid,
                used_files,
            )
            shutil.move(str(extracted[0]), str(stage / rel))
            embedded_paths[tid] = rel

    return embedded_paths


def _publish_staged_dir(stage: Path, out_dir: Path, *, overwrite: bool) -> None:
    if out_dir.exists():
        if not out_dir.is_dir():
            raise ValueError(f'output path exists and is not a directory: {out_dir}')
        if any(out_dir.iterdir()):
            if not overwrite:
                raise FileExistsError(
                    f'output directory already exists and is not empty: {out_dir} '
                    '(pass --overwrite to replace)'
                )
            backup = Path(
                tempfile.mkdtemp(prefix=f'.{out_dir.name}.old-', dir=out_dir.parent)
            )
            backup.rmdir()
            out_dir.rename(backup)
            try:
                stage.rename(out_dir)
            except BaseException:
                backup.rename(out_dir)
                raise
            shutil.rmtree(backup, ignore_errors=True)
            return
        out_dir.rmdir()
    stage.rename(out_dir)


def _extract_camera_dict(
    cls_name: str,
    ef: dict[str, Any],
    obj_ref_by_id: dict[int, str],
) -> dict[str, Any] | None:
    fov = float(ef.get('fov') or 0.0)
    near_plane = float(ef.get('near_plane') or 0.0)
    far_plane = float(ef.get('far_plane') or 0.0)
    if not (math.isfinite(fov) and 0.0 < fov < math.pi):
        return None
    if not (math.isfinite(near_plane) and math.isfinite(far_plane)):
        return None
    out: dict[str, Any] = {
        'fov': _clean_float(fov),
        'near': _clean_float(near_plane),
        'far': _clean_float(far_plane),
    }
    if cls_name == 'CKTargetCamera':
        target_id = int(ef.get('target') or 0)
        if target_id and target_id in obj_ref_by_id:
            out['target'] = obj_ref_by_id[target_id]
    return out


def _extract_light_dict(
    cls_name: str,
    ef: dict[str, Any],
    obj_ref_by_id: dict[int, str],
) -> dict[str, Any] | None:
    light_data = ef.get('light_data')
    if not isinstance(light_data, list):
        return None
    ld = {
        entry['name']: entry.get('value')
        for entry in light_data
        if isinstance(entry, dict) and 'name' in entry
    }
    ltype = _LIGHT_TYPE_MAP.get(ld.get('type'))
    if ltype is None:
        return None
    diff_raw = ld.get('diffuse')
    if not isinstance(diff_raw, list):
        return None
    diff_map = {
        entry['name']: entry.get('value')
        for entry in diff_raw
        if isinstance(entry, dict) and 'name' in entry
    }
    try:
        diffuse = [
            _clean_float(float(diff_map[ch]))
            for ch in ('r', 'g', 'b', 'a')
        ]
    except (KeyError, TypeError, ValueError):
        return None
    lrange = float(ld.get('range') if ld.get('range') is not None else 5000.0)
    if not math.isfinite(lrange):
        lrange = 5000.0
    out: dict[str, Any] = {
        'type': ltype,
        'diffuse': diffuse,
        'range': _clean_float(lrange),
    }
    if cls_name == 'CKTargetLight':
        target_id = int(ef.get('target') or 0)
        if target_id and target_id in obj_ref_by_id:
            out['target'] = obj_ref_by_id[target_id]
    return out


def unpack_level(
    source: Path,
    out_dir: Path,
    nmo: Nmo,
    *,
    overwrite: bool = False,
    allow_unsupported: bool = False,
) -> dict[str, Any]:
    """Unpack a Ballance `.nmo` file into a human-readable, repackable project folder.

    Supports 3D entities (`CK3dObject`, `CK3dEntity`, `CKCamera`, `CKTargetCamera`,
    `CKLight`, `CKTargetLight`), `CKMesh`, `CKMaterial`, `CKTexture`, `CKGroup`,
    `CKBeObject`, `CKDataArray`, and arbitrary `CKBehavior` script graphs.
    """
    source = Path(source).resolve()
    if not source.is_file():
        raise FileNotFoundError(f'level file not found: {source}')
    if out_dir.is_symlink():
        raise ValueError('unpack output must not be a symlink')
    out_dir = Path(out_dir).absolute()
    cwd = Path.cwd().resolve()
    if out_dir.resolve() == cwd or out_dir.resolve() in cwd.parents:
        raise ValueError('unpack output must be a dedicated directory')
    if out_dir.exists() and not overwrite and (not out_dir.is_dir() or any(out_dir.iterdir())):
        raise FileExistsError(
            f'output directory already exists and is not empty: {out_dir} '
            '(pass --overwrite to replace)'
        )

    obj_list = nmo.data('object', 'list', str(source))['objects']
    class_counts = collections.Counter(str(o.get('class_name') or '') for o in obj_list)
    unsupported = sorted(c for c in class_counts if c not in SUPPORTED_CLASSES)
    warnings: list[str] = []
    skipped_classes: dict[str, int] = {}
    if unsupported:
        skipped_classes = {c: class_counts[c] for c in unsupported}
        if not allow_unsupported:
            detail = ', '.join(f'{c} ({class_counts[c]})' for c in unsupported)
            raise ValueError(
                f'unsupported object classes in {source.name}: {detail}. '
                'Pass --allow-unsupported to unpack supported objects, scripts, and data arrays only.'
            )
        warnings.append(
            'skipped unsupported classes: '
            + ', '.join(f'{c} ({class_counts[c]})' for c in unsupported)
        )

    out_dir.parent.mkdir(parents=True, exist_ok=True)
    stage = Path(tempfile.mkdtemp(prefix=f'.{out_dir.name}.unpack-', dir=out_dir.parent))
    try:
        # 1. Textures (embedded extracted to textures/*.png, external kept by filename)
        raw_textures = export_class(nmo, source, 'CKTexture')
        textures_by_id = {int(t['id']): t for t in raw_textures}
        embedded_paths = _extract_embedded_textures(source, textures_by_id, stage, nmo, warnings)

        # 2. Materials (preserving order, handling duplicate names cleanly)
        raw_materials = export_class(nmo, source, 'CKMaterial')
        material_name_by_id: dict[int, str] = {}
        canonical_id_by_mat_name: dict[str, int] = {}
        alias_by_id: dict[int, int] = {}
        manifest_materials: list[dict[str, Any]] = []
        seen_materials: dict[str, dict[str, Any]] = {}
        for mat in raw_materials:
            mid = int(mat['id'])
            raw_name = str(mat.get('name') or '')
            if not raw_name:
                raw_name = f'Material_{mid}'
                warnings.append(f'unnamed CKMaterial #{mid} renamed to {raw_name!r}')
            entry = unpack_material_entry(
                mat,
                textures_by_id,
                embedded_paths,
                name_override=raw_name,
                warnings=warnings,
            )
            if raw_name not in seen_materials:
                seen_materials[raw_name] = entry
                canonical_id_by_mat_name[raw_name] = mid
                manifest_materials.append(entry)
                material_name_by_id[mid] = raw_name
            elif seen_materials[raw_name] == entry:
                material_name_by_id[mid] = raw_name
                alias_by_id[mid] = canonical_id_by_mat_name[raw_name]
            else:
                disambig = f'{raw_name}__{mid}'
                idx = 2
                while disambig in seen_materials:
                    disambig = f'{raw_name}__{mid}_{idx}'
                    idx += 1
                entry = unpack_material_entry(
                    mat,
                    textures_by_id,
                    embedded_paths,
                    name_override=disambig,
                    warnings=warnings,
                )
                seen_materials[disambig] = entry
                canonical_id_by_mat_name[disambig] = mid
                manifest_materials.append(entry)
                material_name_by_id[mid] = disambig
                warnings.append(
                    f'duplicate conflicting CKMaterial {raw_name!r} (#{mid}) '
                    f'disambiguated to {disambig!r}'
                )

        # 3. Groups (preserving exact group order & empty groups)
        raw_groups = nmo.objects(source, 'CKGroup')
        group_names_ordered: list[str] = []
        canonical_id_by_group_name: dict[str, int] = {}
        groups_by_member_id: dict[int, list[str]] = collections.defaultdict(list)
        for grp in raw_groups:
            gid = int(grp['id'])
            gname = str(grp.get('name') or '')
            if not gname:
                gname = f'Group_{gid}'
                warnings.append(f'unnamed CKGroup #{gid} renamed to {gname!r}')
            if gname not in canonical_id_by_group_name:
                canonical_id_by_group_name[gname] = gid
                group_names_ordered.append(gname)
            else:
                alias_by_id[gid] = canonical_id_by_group_name[gname]
            gfields = {f['name']: f for f in grp.get('fields', [])}
            for member_id in gfields.get('object_ids', {}).get('items') or ():
                mid_int = int(member_id)
                if gname not in groups_by_member_id[mid_int]:
                    groups_by_member_id[mid_int].append(gname)

        # 4. All manifest objects (3D entities, CKBeObject, CKDataArray) in original ID order
        raw_manifest_objects: list[tuple[str, dict[str, Any]]] = []
        if any(class_counts.get(c, 0) > 0 for c in MANIFEST_OBJECT_CLASSES):
            for obj in nmo.objects(source, 'CKBeObject'):
                cls_name = str(obj.get('class_name') or '')
                if cls_name in _MANIFEST_OBJECT_SET:
                    raw_manifest_objects.append((cls_name, obj))
        raw_manifest_objects.sort(key=lambda pair: int(pair[1]['id']))

        obj_name_counts = collections.Counter(
            str(obj.get('name') or '') for _, obj in raw_manifest_objects
        )
        reserved_refs: set[str] = {
            str(obj.get('name') or '')
            for _, obj in raw_manifest_objects
            if str(obj.get('name') or '')
        }
        obj_ref_by_id: dict[int, str] = {}
        needs_explicit_id: set[int] = set()
        for _, obj in raw_manifest_objects:
            eid = int(obj['id'])
            ename = str(obj.get('name') or '')
            if not ename or obj_name_counts[ename] > 1:
                needs_explicit_id.add(eid)
                cand = f'obj_{eid}'
                suffix = 2
                while cand in reserved_refs:
                    cand = f'obj_{eid}_{suffix}'
                    suffix += 1
                reserved_refs.add(cand)
                obj_ref_by_id[eid] = cand
            else:
                obj_ref_by_id[eid] = ename

        # Map each CKMesh ID to its first owning 3D entity so semantic anchors for CKMesh
        # resolve via `of_entity` even when packed mesh names differ from original mesh names.
        # Also reflect any empty-name renames (`Material_<id>`, `Group_<id>`, `Object_<id>`)
        # so semantic anchors match the names written into `manifest.json`.
        renamed_names: dict[int, str] = dict(material_name_by_id)
        for grp in raw_groups:
            gid = int(grp['id'])
            if not str(grp.get('name') or ''):
                renamed_names[gid] = f'Group_{gid}'
        for _, obj in raw_manifest_objects:
            oid = int(obj['id'])
            if not str(obj.get('name') or ''):
                renamed_names[oid] = f'Object_{oid}'
        anchor_obj_list = [
            {**o, 'name': renamed_names[int(o['id'])]} if int(o['id']) in renamed_names else o
            for o in obj_list
        ]
        entity_by_mesh_id: dict[int, int] = {}
        for cls_name, obj in raw_manifest_objects:
            if cls_name in _MANIFEST_3D_ENTITY_SET:
                mid = int(field_values(obj).get('current_mesh') or 0)
                if mid and mid not in entity_by_mesh_id:
                    entity_by_mesh_id[mid] = int(obj['id'])
        anchors = ObjectAnchorTable(
            anchor_obj_list,
            entity_by_mesh_id=entity_by_mesh_id,
            alias_by_id=alias_by_id,
        )

        # 5. Meshes (in-process NativeMeshView fast path with CLI fallback)
        mesh_views_fn = getattr(nmo, 'mesh_views', None)
        native_meshes = (
            mesh_views_fn(source, include_materials=True) if callable(mesh_views_fn) else None
        )
        exported_objs_by_id: dict[int, Path] = {}
        tmp_cli_meshes: tempfile.TemporaryDirectory[str] | None = None
        if native_meshes is not None:
            meshes_by_id: dict[int, NativeMeshView | dict[str, Any]] = dict(native_meshes)
        elif class_counts.get('CKMesh', 0) > 0:
            meshes_by_id = {int(m['id']): m for m in nmo.objects(source, 'CKMesh')}
            tmp_cli_meshes = tempfile.TemporaryDirectory(prefix='.nmo-meshes-', dir=stage)
            cli_mesh_dir = Path(tmp_cli_meshes.name)
            nmo.export_meshes(source, cli_mesh_dir)
            for obj_file in cli_mesh_dir.glob('*.obj'):
                match = re.search(r'_(\d+)\.obj$', obj_file.name)
                if match:
                    exported_objs_by_id[int(match.group(1))] = obj_file
        else:
            meshes_by_id = {}

        mesh_owner_by_id: dict[int, str] = {}
        used_mesh_files: set[str] = set()
        exported_mesh_count = 0
        shared_mesh_objects = 0
        manifest_objects: list[dict[str, Any]] = []
        attached_scripts: list[tuple[int, int]] = []
        data_arrays: list[dict[str, Any]] = []

        try:
            for cls_name, ent in raw_manifest_objects:
                eid = int(ent['id'])
                ename = str(ent.get('name') or '')
                if not ename:
                    ename = f'Object_{eid}'
                    warnings.append(f'unnamed {cls_name} #{eid} renamed to {ename!r}')
                ef_map = {f['name']: f for f in ent.get('fields', [])}
                ef = field_values(ent)

                for sid in ef_map.get('scripts', {}).get('items') or ():
                    sid_int = int(sid)
                    if sid_int:
                        attached_scripts.append((eid, sid_int))

                obj_entry: dict[str, Any] = {}
                if eid in needs_explicit_id:
                    obj_entry['id'] = obj_ref_by_id[eid]
                obj_entry['name'] = ename
                obj_entry['class'] = cls_name

                obj_fields: dict[str, str] = {}
                if bool(ef.get('has_single_activity')):
                    obj_fields['has_single_activity'] = 'true'
                    obj_fields['single_activity_flags'] = str(
                        field_u32(ef_map.get('single_activity_flags'))
                    )
                priority = int(ef.get('priority') or 0)
                if priority:
                    obj_fields['priority'] = str(priority)

                if cls_name in _MANIFEST_3D_ENTITY_SET:
                    visible = 'CK_OBJECT_INTERFACEOBJ' in str(ef.get('visibility_flags', ''))
                    mat = matrix_of(str(ef.get('world_matrix', '')))
                    parent_id = int(ef.get('parent') or 0)
                    mesh_id = int(ef.get('current_mesh') or 0)

                    if parent_id and parent_id in obj_ref_by_id:
                        obj_entry['parent'] = obj_ref_by_id[parent_id]
                    elif parent_id:
                        warnings.append(
                            f'object {ename!r} (#{eid}) references non-unpacked parent #{parent_id}'
                        )

                    if mesh_id:
                        if mesh_id in mesh_owner_by_id:
                            obj_entry['mesh'] = {'of': mesh_owner_by_id[mesh_id]}
                            shared_mesh_objects += 1
                        elif mesh_id in meshes_by_id:
                            rel_mesh = _unique_relpath(
                                'meshes',
                                _sanitize_stem(ename, f'mesh_{mesh_id}'),
                                '.obj',
                                mesh_id,
                                used_mesh_files,
                            )
                            mesh_obj = meshes_by_id[mesh_id]
                            vcolors_override: list[Any] | None = None
                            if isinstance(mesh_obj, NativeMeshView) and mesh_obj.prelit:
                                exported_mesh = nmo.data(
                                    'object', 'export', '--id', str(mesh_id), str(source)
                                )['objects'][0]
                                mfields = {f['name']: f for f in exported_mesh.get('fields', [])}
                                vcolors_override = mfields.get('vertex_colors', {}).get('items') or []
                            wrote = _write_mesh_obj(
                                mesh_obj,
                                stage / rel_mesh,
                                material_name_by_id,
                                exported_obj=exported_objs_by_id.get(mesh_id),
                                vertex_colors_override=vcolors_override,
                            )
                            if wrote:
                                mesh_owner_by_id[mesh_id] = obj_ref_by_id[eid]
                                obj_entry['mesh'] = {'obj': rel_mesh}
                                exported_mesh_count += 1
                            else:
                                warnings.append(
                                    f'object {ename!r} (#{eid}) mesh #{mesh_id} has no triangles; omitted'
                                )
                        else:
                            warnings.append(
                                f'object {ename!r} (#{eid}) references missing CKMesh #{mesh_id}'
                            )

                    transform = _format_transform(mat)
                    if transform is not None:
                        obj_entry['transform'] = transform

                    if not visible:
                        obj_entry['visible'] = False

                    if cls_name in ('CKCamera', 'CKTargetCamera'):
                        cam_dict = _extract_camera_dict(cls_name, ef, obj_ref_by_id)
                        if cam_dict is not None:
                            obj_entry['camera'] = cam_dict
                    elif cls_name in ('CKLight', 'CKTargetLight'):
                        light_dict = _extract_light_dict(cls_name, ef, obj_ref_by_id)
                        if light_dict is not None:
                            obj_entry['light'] = light_dict
                elif cls_name == 'CKDataArray':
                    order = int(ef.get('order') or 0)
                    col_idx = int(ef.get('column_index') or 0)
                    key_col = int(ef.get('key_column') if ef.get('key_column') is not None else -1)
                    if order:
                        obj_fields['order'] = str(order)
                    if col_idx:
                        obj_fields['column_index'] = str(col_idx)
                    if key_col != -1:
                        obj_fields['key_column'] = str(key_col)
                    da_entry = extract_data_array(source, ent, anchors, nmo)
                    if da_entry is not None:
                        data_arrays.append(da_entry)

                if obj_fields:
                    obj_entry['fields'] = obj_fields

                obj_groups = groups_by_member_id.get(eid, [])
                if obj_groups:
                    obj_entry['groups'] = obj_groups

                manifest_objects.append(obj_entry)
        finally:
            if tmp_cli_meshes is not None:
                tmp_cli_meshes.cleanup()

        # 6. Optional CKDataArray tables (`data_arrays.json`)
        if data_arrays:
            write_json(stage / DATA_ARRAYS_FILE, {'schema_version': 1, 'arrays': data_arrays})

        # 7. Optional CKBehavior script graphs (`script_graphs.json`)
        graphs_doc, behavior_count = extract_script_graphs(
            source, attached_scripts, dict(class_counts), anchors, nmo
        )
        if graphs_doc['scripts']:
            write_json(stage / SCRIPT_GRAPHS_FILE, graphs_doc)

        doc_name = source.stem or 'Level'
        manifest: dict[str, Any] = {
            'version': 1,
            'document': {'name': doc_name, 'kind': 'objects'},
            'materials': manifest_materials,
            'groups': [{'name': gname} for gname in group_names_ordered],
            'scenes': [{'name': doc_name, 'objects': manifest_objects}],
        }
        write_json(stage / 'manifest.json', manifest)

        summary: dict[str, Any] = {
            'schema_version': 1,
            'source': str(source),
            'source_name': source.name,
            'source_sha256': digest(source),
            'document_name': doc_name,
            'counts': {
                'objects': len(manifest_objects),
                'meshes': exported_mesh_count,
                'shared_mesh_objects': shared_mesh_objects,
                'materials': len(manifest_materials),
                'textures_external': len(textures_by_id) - len(embedded_paths),
                'textures_embedded': len(embedded_paths),
                'groups': len(group_names_ordered),
                'scripts': len(graphs_doc['scripts']),
                'behaviors': behavior_count,
                'data_arrays': len(data_arrays),
            },
            'warnings': warnings,
            'skipped_classes': skipped_classes,
        }
        write_json(stage / 'unpack_info.json', summary)
        _publish_staged_dir(stage, out_dir, overwrite=overwrite)
    except BaseException:
        shutil.rmtree(stage, ignore_errors=True)
        raise

    return {
        **summary,
        'out_dir': str(out_dir),
        'manifest': str(out_dir / 'manifest.json'),
    }
