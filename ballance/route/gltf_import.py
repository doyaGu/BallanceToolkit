"""glTF 2.0 (.glb / .gltf) asset importer, semantic anchor extractor, and custom embedded materials.

Design redlines:
  - Python/JSON (`level_graph.json` -> `route.json`) remains the sole primary authoring entry.
  - glTF supplements complex visual or explicitly annotated geometry only.
  - NEVER reverse-infer gameplay rules or physics groups from unannotated triangle meshes:
    * Semantic anchors come strictly from explicit node prefixes (`PORT_`, `PC_`, `CHECKPOINT_`,
      `PS_`, `START_`, `PR_`, `RESET_`, `PE_`, `BALLOON_`, `ELEM_`, `P_`, `STOPPER_`, `PASSAGE_`,
      `ANCHOR_`) or explicit `extras.ballance` metadata declared in `specs/gltf_rules.json`.
    * Unannotated mesh nodes inherit the prop's declared role (default: visual-only, no physics).
  - Automatic 65,535-vertex CKMesh splitting and Shadow-safe vertical partitioning.
  - Custom textures are staged cleanly as bare filenames and embedded (`texture_save: "embedded"`)
    so single-file `.nmo` releases carry zero author-machine paths or external dependencies.
"""

from __future__ import annotations

import hashlib
import math
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from ..core.gltf import GltfImage, GltfMaterial, GltfNode, GltfScene, load_gltf
from ..core.obj import MAX_MESH_VERTICES, Box, Mesh, Triangle, read_obj, unit
from ..core.registry import load_spec
from ..game.catalog import RETAIL_TEXTURES, resolve_collision_groups
from .shadow_split import split_shadow_mesh

GLTF_RULES: dict[str, Any] = load_spec('gltf_rules')
ANCHOR_PREFIXES: tuple[tuple[str, str], ...] = tuple(
    (str(item['prefix']), str(item['kind'])) for item in GLTF_RULES['anchor_prefixes']
)
ROLE_PREFIXES: tuple[dict[str, Any], ...] = tuple(dict(item) for item in GLTF_RULES['role_prefixes'])
TEXTURE_POLICY: dict[str, Any] = dict(GLTF_RULES['texture_policy'])

_ALLOWED_MATERIAL_KEYS = frozenset(
    {
        'name',
        'color',
        'diffuse',
        'ambient',
        'specular',
        'emissive',
        'specular_power',
        'texture',
        'textures',
        'texture_save',
        'texture_format',
        'blend',
        'filter',
        'wrap',
        'alpha',
        'two_sided',
        'z_write',
    }
)
_DRIVE_RE = re.compile(r'^[A-Za-z]:')
_VALID_FORMATS = frozenset(TEXTURE_POLICY['valid_formats'])
_VALID_SAVE_MODES = frozenset(TEXTURE_POLICY['valid_save_modes'])
_ALLOWED_EXTS = frozenset(ext.lower() for ext in TEXTURE_POLICY['allowed_extensions'])
_MIME_TO_EXT: dict[str, str] = {
    k.lower(): v.lower() for k, v in TEXTURE_POLICY['mime_to_extension'].items()
}


def has_path_leak(filename: str) -> bool:
    """True if a texture filename contains directory separators or drive prefixes."""
    return '/' in filename or '\\' in filename or bool(_DRIVE_RE.match(filename))


def _sanitize_token(name: str, fallback: str = 'Asset') -> str:
    cleaned = re.sub(r'[^A-Za-z0-9_.-]+', '_', name).strip('._')
    return cleaned or fallback


def sniff_image_extension(
    data: bytes, mime_type: str | None = None, uri: str | None = None
) -> str:
    """Determine a supported image extension from magic bytes, MIME type, or URI suffix."""
    if data.startswith(b'\x89PNG\r\n\x1a\n'):
        return '.png'
    if data.startswith(b'\xff\xd8\xff'):
        return '.jpg'
    if data.startswith(b'BM'):
        return '.bmp'
    if mime_type:
        mapped = _MIME_TO_EXT.get(mime_type.strip().lower())
        if mapped:
            return mapped
    if uri:
        suffix = Path(uri).suffix.lower()
        if suffix in _ALLOWED_EXTS:
            return suffix
    return '.png'


def _stage_image_bytes(
    data: bytes,
    stem: str,
    ext: str,
    out_dir: Path,
    used_files: set[str],
) -> str:
    if not data:
        raise ValueError(f'custom texture {stem!r} has empty image payload')
    if ext.lower() not in _ALLOWED_EXTS:
        raise ValueError(f'unsupported custom texture extension {ext!r} for {stem!r}')
    digest = hashlib.sha256(data).hexdigest()[:8]
    base = f'Tex_{_sanitize_token(stem, "Custom")}_{digest}'
    filename = f'{base}{ext.lower()}'
    dst = out_dir / filename
    if dst.is_file() and dst.read_bytes() == data:
        used_files.add(filename)
        return filename
    index = 2
    while filename in used_files or dst.exists():
        if dst.is_file() and dst.read_bytes() == data:
            used_files.add(filename)
            return filename
        filename = f'{base}_{index}{ext.lower()}'
        dst = out_dir / filename
        index += 1
    dst.write_bytes(data)
    used_files.add(filename)
    return filename


def _resolve_input_file(raw_path: str, route_dir: Path | None, label: str) -> Path:
    path = Path(raw_path)
    if not path.is_absolute() and route_dir is not None:
        candidate = route_dir / path
        if candidate.is_file():
            path = candidate
    if not path.is_file():
        raise ValueError(f'{label}: file not found: {raw_path}')
    return path.resolve()


def prepare_custom_materials(
    raw_materials: Any,
    out_dir: Path,
    presets: list[dict[str, Any]],
    *,
    route_dir: Path | None = None,
    used_files: set[str] | None = None,
) -> tuple[list[dict[str, Any]], set[str]]:
    """Validate top-level `route.json` custom materials and stage embedded textures cleanly."""
    valid_names = {m['name'] for m in presets}
    if not raw_materials:
        return [], valid_names
    if not isinstance(raw_materials, list):
        raise ValueError('route "materials" must be a JSON list')

    used = used_files if used_files is not None else set()
    seen_custom: set[str] = set()
    staged: list[dict[str, Any]] = []
    default_save = str(TEXTURE_POLICY['default_save'])
    default_fmt_opaque = str(TEXTURE_POLICY['default_format_opaque'])
    default_fmt_alpha = str(TEXTURE_POLICY['default_format_alpha'])

    for idx, raw in enumerate(raw_materials):
        if not isinstance(raw, dict):
            raise ValueError(f'materials[{idx}] must be an object')
        extra = set(raw) - _ALLOWED_MATERIAL_KEYS
        if extra:
            raise ValueError(f'materials[{idx}] has unknown keys: {sorted(extra)}')
        name = raw.get('name')
        if not isinstance(name, str) or not name.strip():
            raise ValueError(f'materials[{idx}] requires a non-empty string "name"')
        if name in seen_custom:
            raise ValueError(f'duplicate custom material name: {name!r}')
        seen_custom.add(name)

        entry = dict(raw)
        save_mode = str(entry.get('texture_save', default_save)).lower()
        if save_mode not in _VALID_SAVE_MODES:
            raise ValueError(
                f'material {name!r}: invalid texture_save {save_mode!r} '
                f'(expected one of {sorted(_VALID_SAVE_MODES)})'
            )

        has_tex = 'texture' in entry or 'textures' in entry
        if has_tex:
            entry['texture_save'] = save_mode
            tex_fmt = entry.get('texture_format')
            if tex_fmt is not None and str(tex_fmt).lower() not in _VALID_FORMATS:
                raise ValueError(
                    f'material {name!r}: invalid texture_format {tex_fmt!r} '
                    f'(expected one of {sorted(_VALID_FORMATS)})'
                )

            def _process_tex(raw_tex: Any) -> str:
                if not isinstance(raw_tex, str) or not raw_tex.strip():
                    raise ValueError(f'material {name!r}: texture path must be a non-empty string')
                if save_mode == 'external':
                    if has_path_leak(raw_tex):
                        raise ValueError(
                            f'material {name!r}: external texture {raw_tex!r} must be a bare retail '
                            'filename without directory separators'
                        )
                    if raw_tex.lower() not in RETAIL_TEXTURES:
                        raise ValueError(
                            f'material {name!r}: external texture {raw_tex!r} is not in retail '
                            'Ballance Textures/; use "texture_save": "embedded" for custom textures'
                        )
                    return raw_tex
                src = _resolve_input_file(raw_tex, route_dir, f'material {name!r}')
                ext = src.suffix.lower()
                if ext not in _ALLOWED_EXTS:
                    raise ValueError(
                        f'material {name!r}: unsupported texture file extension {ext!r}'
                    )
                data = src.read_bytes()
                return _stage_image_bytes(data, src.stem, ext, out_dir, used)

            if 'texture' in entry:
                staged_name = _process_tex(entry['texture'])
                entry['texture'] = staged_name
                if save_mode == 'embedded' and 'texture_format' not in entry:
                    needs_alpha = (
                        'blend' in entry
                        or 'alpha' in entry
                        or Path(staged_name).suffix.lower() in ('.png', '.tga')
                    )
                    entry['texture_format'] = default_fmt_alpha if needs_alpha else default_fmt_opaque
            if 'textures' in entry:
                raw_list = entry['textures']
                if not isinstance(raw_list, list) or not raw_list:
                    raise ValueError(f'material {name!r}: "textures" must be a non-empty list')
                staged_list = [_process_tex(item) for item in raw_list]
                entry['textures'] = staged_list
                if save_mode == 'embedded' and 'texture_format' not in entry:
                    needs_alpha = 'blend' in entry or 'alpha' in entry or any(
                        Path(item).suffix.lower() in ('.png', '.tga') for item in staged_list
                    )
                    entry['texture_format'] = default_fmt_alpha if needs_alpha else default_fmt_opaque

        staged.append(entry)
        valid_names.add(name)

    return staged, valid_names


def classify_anchor(node: GltfNode) -> dict[str, Any] | None:
    """Extract an explicit semantic anchor from a glTF node, or None for ordinary geometry."""
    ballance_meta = node.extras.get('ballance')
    if isinstance(ballance_meta, dict) and 'anchor' in ballance_meta:
        kind = str(ballance_meta['anchor']).strip().lower()
        if not kind:
            raise ValueError(f'glTF node {node.name!r}: extras.ballance.anchor must be non-empty')
        return {
            'kind': kind,
            'source': 'extras.ballance',
            'keep_mesh': bool(ballance_meta.get('keep_mesh', False)),
            'meta': {k: v for k, v in ballance_meta.items() if k not in ('anchor', 'keep_mesh')},
        }
    for prefix, kind in ANCHOR_PREFIXES:
        if node.name.startswith(prefix):
            meta = dict(ballance_meta) if isinstance(ballance_meta, dict) else {}
            keep_mesh = bool(meta.pop('keep_mesh', False))
            return {
                'kind': kind,
                'source': f'prefix:{prefix}',
                'keep_mesh': keep_mesh,
                'meta': meta,
            }
    return None


def resolve_node_role(
    node: GltfNode,
    default_collision: str,
    default_sound: str,
    default_shadow: str | bool,
    default_visible: bool,
) -> tuple[str, str, str | bool, bool]:
    """Resolve collision/sound/shadow/visibility from explicit metadata/prefix or prop defaults."""
    collision = default_collision
    sound = default_sound
    shadow = default_shadow
    visible = default_visible

    for spec in ROLE_PREFIXES:
        if node.name.startswith(spec['prefix']):
            collision = str(spec['collision'])
            sound = str(spec['sound'])
            shadow = spec['shadow']
            visible = bool(spec['visible'])
            break

    ballance_meta = node.extras.get('ballance')
    if isinstance(ballance_meta, dict):
        if 'collision' in ballance_meta:
            collision = str(ballance_meta['collision'])
        if 'sound' in ballance_meta:
            sound = str(ballance_meta['sound'])
        if 'shadow' in ballance_meta:
            shadow = ballance_meta['shadow']
        if 'visible' in ballance_meta:
            visible = bool(ballance_meta['visible'])

    return collision, sound, shadow, visible


def _transform_point_vt(
    p: tuple[float, float, float],
    scale: float,
    turn_deg: float,
    position: tuple[float, float, float],
) -> tuple[float, float, float]:
    sx, sy, sz = p[0] * scale, p[1] * scale, p[2] * scale
    rad = math.radians(turn_deg)
    c, s = math.cos(rad), math.sin(rad)
    # Match route/props.py and Virtools Y-turn (90 deg maps +X to -Z).
    rx = sx * c + sz * s
    rz = -sx * s + sz * c
    return (rx + position[0], sy + position[1], rz + position[2])


def _transform_dir_vt(
    d: tuple[float, float, float], turn_deg: float
) -> tuple[float, float, float]:
    rad = math.radians(turn_deg)
    c, s = math.cos(rad), math.sin(rad)
    return unit((d[0] * c + d[2] * s, d[1], -d[0] * s + d[2] * c), fallback=(0.0, 1.0, 0.0))


def _unique_obj_filename(out_dir: Path, stem: str, used_files: set[str], salt: str = '') -> str:
    base = f'Prop_{_sanitize_token(stem, "Gltf")}'
    candidate = f'{base}.obj'
    if candidate not in used_files and not (out_dir / candidate).exists():
        used_files.add(candidate)
        return candidate
    digest = hashlib.sha256((salt or stem).encode('utf-8')).hexdigest()[:8]
    candidate = f'{base}_{digest}.obj'
    idx = 2
    while candidate in used_files or (out_dir / candidate).exists():
        candidate = f'{base}_{digest}_{idx}.obj'
        idx += 1
    used_files.add(candidate)
    return candidate


def _materialize_gltf_materials(
    scene: GltfScene,
    out_dir: Path,
    valid_materials: set[str],
    used_files: set[str],
    *,
    name_prefix: str,
    import_materials: bool,
    material_map: dict[str, str] | None,
) -> tuple[dict[int | None, str], list[dict[str, Any]]]:
    fallback = 'Floor_Side' if 'Floor_Side' in valid_materials else (
        sorted(valid_materials)[0] if valid_materials else 'Floor_Side'
    )
    index_to_name: dict[int | None, str] = {None: fallback}
    custom_mats: list[dict[str, Any]] = []
    default_fmt_opaque = str(TEXTURE_POLICY['default_format_opaque'])
    default_fmt_alpha = str(TEXTURE_POLICY['default_format_alpha'])
    images_by_idx: dict[int, GltfImage] = {img.index: img for img in scene.images}

    for gmat in scene.materials:
        if material_map and gmat.name in material_map:
            mapped = material_map[gmat.name]
            if valid_materials and mapped not in valid_materials:
                raise ValueError(
                    f'glTF {scene.source.name}: material_map target {mapped!r} for '
                    f'{gmat.name!r} is not a known material'
                )
            index_to_name[gmat.index] = mapped
            continue
        if gmat.name in valid_materials:
            index_to_name[gmat.index] = gmat.name
            continue
        if not import_materials:
            raise ValueError(
                f'glTF {scene.source.name}: material {gmat.name!r} is not a known Ballance '
                'material (set import_materials=true or provide material_map)'
            )

        mat_name = _unique_material_name(name_prefix, gmat, valid_materials)
        mat_def: dict[str, Any] = {
            'name': mat_name,
            'ambient': [0.0, 0.0, 0.0, 1.0],
            'diffuse': [round(c, 6) for c in gmat.base_color],
            'emissive': [round(c, 6) for c in (*gmat.emissive, 1.0)],
            'specular': [0.0, 0.0, 0.0, 1.0],
            'specular_power': 0.0,
        }
        if gmat.double_sided:
            mat_def['two_sided'] = True
        if gmat.alpha_mode == 'BLEND':
            mat_def['blend'] = {'source': 'src_alpha', 'destination': 'inv_src_alpha'}
        elif gmat.alpha_mode == 'MASK':
            mat_def['alpha'] = {
                'func': 'greater',
                'ref': max(0, min(255, int(round(gmat.alpha_cutoff * 255.0)))),
            }
        if gmat.base_color_image is not None:
            img = images_by_idx.get(gmat.base_color_image)
            if img is None or not img.data:
                raise ValueError(
                    f'glTF {scene.source.name}: material {gmat.name!r} references empty image '
                    f'index {gmat.base_color_image}'
                )
            ext = sniff_image_extension(img.data, img.mime_type, img.uri)
            tex_file = _stage_image_bytes(img.data, f'{name_prefix}_{img.name}', ext, out_dir, used_files)
            mat_def['texture'] = tex_file
            mat_def['texture_save'] = 'embedded'
            needs_alpha = gmat.alpha_mode in ('BLEND', 'MASK') or ext in ('.png', '.tga')
            mat_def['texture_format'] = default_fmt_alpha if needs_alpha else default_fmt_opaque

        custom_mats.append(mat_def)
        valid_materials.add(mat_name)
        index_to_name[gmat.index] = mat_name

    return index_to_name, custom_mats


def _unique_material_name(prefix: str, gmat: GltfMaterial, existing: set[str]) -> str:
    base = f'{_sanitize_token(prefix, "Gltf")}_{_sanitize_token(gmat.name, f"Mat{gmat.index:02d}")}'
    candidate = base
    idx = 2
    while candidate in existing:
        candidate = f'{base}_{idx}'
        idx += 1
    return candidate


@dataclass(frozen=True)
class ImportedChunk:
    name: str
    obj: str
    position: list[float]
    turn: float
    visible: bool
    collision: str
    groups: list[str]
    materials: list[str]
    vertices: int
    triangles: int
    world_triangles: list[Triangle]


@dataclass(frozen=True)
class ImportedGltfResult:
    chunks: list[ImportedChunk]
    custom_materials: list[dict[str, Any]]
    anchors: list[dict[str, Any]]
    material_bindings: dict[str, str]


def import_gltf_asset(
    gltf_path: Path,
    out_dir: Path,
    *,
    name: str,
    valid_materials: set[str],
    used_files: set[str],
    position: tuple[float, float, float] = (0.0, 0.0, 0.0),
    turn: float = 0.0,
    scale: float = 1.0,
    visible: bool = True,
    collision: str = 'none',
    sound: str = 'auto',
    shadow: str | bool = 'auto',
    node_filter: str | None = None,
    import_materials: bool = True,
    material_map: dict[str, str] | None = None,
    material_prefix: str | None = None,
    max_vertices: int = MAX_MESH_VERTICES,
    external_shadow_receivers: list[Box] | None = None,
) -> ImportedGltfResult:
    """Import a `.glb`/`.gltf` asset into validated OBJ chunk(s), embedded materials, and anchors."""
    if isinstance(scale, bool) or not isinstance(scale, (int, float)) or not math.isfinite(scale) or scale <= 0.0:
        raise ValueError(f'prop {name!r}: glTF scale must be a finite positive number')
    if max_vertices < 3 or max_vertices > MAX_MESH_VERTICES:
        raise ValueError(
            f'prop {name!r}: max_vertices must be between 3 and {MAX_MESH_VERTICES}, got {max_vertices}'
        )

    scene = load_gltf(gltf_path)
    mat_index_map, custom_materials = _materialize_gltf_materials(
        scene,
        out_dir,
        valid_materials,
        used_files,
        name_prefix=material_prefix or name,
        import_materials=import_materials,
        material_map=material_map,
    )
    material_bindings = {
        gmat.name: mat_index_map[gmat.index]
        for gmat in scene.materials
        if gmat.index in mat_index_map
    }

    # Filter nodes if requested (matching node name or descendants of that node).
    selected_nodes: list[GltfNode]
    if node_filter is not None:
        by_idx = {n.index: n for n in scene.nodes}
        matching = {n.index for n in scene.nodes if n.name == node_filter}
        if not matching:
            raise ValueError(f'prop {name!r}: glTF node {node_filter!r} not found in {gltf_path.name}')

        def _in_subtree(n: GltfNode) -> bool:
            cur: GltfNode | None = n
            while cur is not None:
                if cur.index in matching:
                    return True
                cur = by_idx.get(cur.parent_index) if cur.parent_index is not None else None
            return False

        selected_nodes = [n for n in scene.nodes if _in_subtree(n)]
    else:
        selected_nodes = list(scene.nodes)

    anchors: list[dict[str, Any]] = []
    # Bucket primitives by resolved (collision, sound, shadow, visible) role.
    buckets: dict[tuple[str, str, str | bool, bool], list[tuple[GltfNode, Any]]] = {}

    for node in selected_nodes:
        anchor_info = classify_anchor(node)
        if anchor_info is not None:
            world_pos = _transform_point_vt(node.world_pos_vt, float(scale), float(turn), position)
            world_fwd = _transform_dir_vt(node.forward_vt, float(turn))
            world_yaw = (node.yaw_deg_vt + float(turn)) % 360.0
            anchors.append(
                {
                    'prop': name,
                    'source_file': gltf_path.name,
                    'node': node.name,
                    'kind': anchor_info['kind'],
                    'source': anchor_info['source'],
                    'position': [round(v, 6) for v in world_pos],
                    'forward': [round(v, 6) for v in world_fwd],
                    'yaw': round(world_yaw, 6),
                    'meta': anchor_info['meta'],
                }
            )
            if not anchor_info['keep_mesh']:
                continue

        if not node.primitives:
            continue
        role = resolve_node_role(node, collision, sound, shadow, visible)
        buckets.setdefault(role, []).extend((node, prim) for prim in node.primitives)

    if not buckets and not anchors:
        raise ValueError(f'prop {name!r}: glTF {gltf_path.name} contains no geometry or semantic anchors')

    chunks: list[ImportedChunk] = []
    role_count = len(buckets)
    for role_idx, ((r_col, r_snd, r_shd, r_vis), prim_entries) in enumerate(buckets.items(), start=1):
        groups = resolve_collision_groups(r_col, r_snd, r_shd)
        bake_world = 'Shadow' in groups
        mesh = Mesh()
        used_mats: set[str] = set()

        for _node, prim in prim_entries:
            mat_name = mat_index_map[prim.material_index]
            pts = prim.positions
            nrms = prim.normals
            uvs = prim.uvs
            for k in range(0, len(prim.indices) - 2, 3):
                i0, i1, i2 = prim.indices[k], prim.indices[k + 1], prim.indices[k + 2]
                if i0 >= len(pts) or i1 >= len(pts) or i2 >= len(pts):
                    continue
                if bake_world:
                    p0 = _transform_point_vt(pts[i0], float(scale), float(turn), position)
                    p1 = _transform_point_vt(pts[i1], float(scale), float(turn), position)
                    p2 = _transform_point_vt(pts[i2], float(scale), float(turn), position)
                else:
                    p0 = (pts[i0][0] * scale, pts[i0][1] * scale, pts[i0][2] * scale)
                    p1 = (pts[i1][0] * scale, pts[i1][1] * scale, pts[i1][2] * scale)
                    p2 = (pts[i2][0] * scale, pts[i2][1] * scale, pts[i2][2] * scale)

                if not all(math.isfinite(c) for pt in (p0, p1, p2) for c in pt):
                    raise ValueError(f'prop {name!r}: non-finite vertex position in {gltf_path.name}')
                ux, uy, uz = p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]
                vx, vy, vz = p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]
                cx, cy, cz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
                if cx * cx + cy * cy + cz * cz <= 1e-12:
                    continue
                face_nrm = unit((cx, cy, cz))

                uv0 = uvs[i0] if uvs is not None and i0 < len(uvs) else (0.0, 0.0)
                uv1 = uvs[i1] if uvs is not None and i1 < len(uvs) else (0.0, 0.0)
                uv2 = uvs[i2] if uvs is not None and i2 < len(uvs) else (0.0, 0.0)
                if not all(math.isfinite(c) for uv in (uv0, uv1, uv2) for c in uv):
                    raise ValueError(f'prop {name!r}: non-finite UV coordinate in {gltf_path.name}')

                if nrms is not None and i0 < len(nrms) and i1 < len(nrms) and i2 < len(nrms):
                    if bake_world:
                        n0 = _transform_dir_vt(nrms[i0], float(turn))
                        n1 = _transform_dir_vt(nrms[i1], float(turn))
                        n2 = _transform_dir_vt(nrms[i2], float(turn))
                    else:
                        n0 = unit(nrms[i0], fallback=face_nrm)
                        n1 = unit(nrms[i1], fallback=face_nrm)
                        n2 = unit(nrms[i2], fallback=face_nrm)
                else:
                    n0 = n1 = n2 = face_nrm

                mesh.triangle(mat_name, face_nrm, (p0, uv0, n0), (p1, uv1, n1), (p2, uv2, n2))
                used_mats.add(mat_name)

        if mesh.face_count == 0:
            continue

        if bake_world:
            sub_meshes = split_shadow_mesh(
                mesh,
                external_receivers=external_shadow_receivers,
                max_vertices=max_vertices,
            )
            emit_pos = [0.0, 0.0, 0.0]
            emit_turn = 0.0
        else:
            sub_meshes = mesh.split(max_vertices)
            emit_pos = [float(position[0]), float(position[1]), float(position[2])]
            emit_turn = float(turn)

        for chunk_idx, sub in enumerate(sub_meshes, start=1):
            suffix_parts: list[str] = []
            if role_count > 1:
                suffix_parts.append(f'{r_col}{role_idx:02d}')
            if len(sub_meshes) > 1:
                suffix_parts.append(f'C{chunk_idx:02d}')
            chunk_name = f'{name}_{"_".join(suffix_parts)}' if suffix_parts else name
            obj_filename = _unique_obj_filename(
                out_dir,
                chunk_name,
                used_files,
                salt=f'{gltf_path}:{chunk_name}:{chunk_idx}',
            )
            sub.write(out_dir / obj_filename)
            raw_tris = read_obj(out_dir / obj_filename)
            chunk_mats = sorted({t.material for t in raw_tris if t.material}) or sorted(used_mats)
            if bake_world:
                world_tris = raw_tris
            else:
                world_tris = [
                    Triangle(
                        t.material,
                        [
                            _transform_point_vt(pt, 1.0, emit_turn, (emit_pos[0], emit_pos[1], emit_pos[2]))
                            for pt in t.points
                        ],
                        t.uvs,
                        t.normals,
                    )
                    for t in raw_tris
                ]
            chunks.append(
                ImportedChunk(
                    name=chunk_name,
                    obj=obj_filename,
                    position=emit_pos,
                    turn=emit_turn,
                    visible=r_vis,
                    collision=r_col,
                    groups=list(groups),
                    materials=chunk_mats,
                    vertices=sub.count,
                    triangles=sub.face_count,
                    world_triangles=world_tris,
                )
            )

    return ImportedGltfResult(
        chunks=chunks,
        custom_materials=custom_materials,
        anchors=anchors,
        material_bindings=material_bindings,
    )


def copy_embedded_texture(src: Path, out_dir: Path, used_files: set[str], stem: str | None = None) -> str:
    """Copy a local image file into out_dir under a clean, path-leak-free filename."""
    data = Path(src).read_bytes()
    ext = Path(src).suffix.lower() or sniff_image_extension(data)
    return _stage_image_bytes(data, stem or Path(src).stem, ext, out_dir, used_files)


__all__ = [
    'ANCHOR_PREFIXES',
    'GLTF_RULES',
    'ImportedChunk',
    'ImportedGltfResult',
    'ROLE_PREFIXES',
    'TEXTURE_POLICY',
    'classify_anchor',
    'copy_embedded_texture',
    'has_path_leak',
    'import_gltf_asset',
    'prepare_custom_materials',
    'resolve_node_role',
    'sniff_image_extension',
]
