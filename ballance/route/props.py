"""First-class custom 3D props, glTF 2.0 assets, and embedded materials for route builds.

Authors declare reusable definitions under ``prop_defs``, placements under ``props``,
and custom embedded materials under ``materials`` in ``route.json``. Definitions can
be built procedurally with ``ballance.kit.sculpt`` parts, loaded from external Wavefront
OBJ files, or imported from glTF 2.0 (``.glb`` / ``.gltf``) assets with explicit semantic
anchors, automatic 65,535-vertex CKMesh splitting, and Shadow-safe vertical partitioning.
"""

from __future__ import annotations

import hashlib
import math
import re
import shutil
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from ..core.obj import MAX_MESH_VERTICES, Box, Triangle, read_obj
from ..core.space import Volume, bounds
from ..game.catalog import resolve_collision_groups
from ..kit.sculpt import build_from_spec
from .clashes import part_boxes
from .gltf_import import import_gltf_asset, prepare_custom_materials
from .receivers import receiver_flag
from .spaces import SCENERY_MARGIN, part_id, route_space

MAX_CKMESH_VERTICES = MAX_MESH_VERTICES

COLLISION_MODES = frozenset({'none', 'floor', 'wood', 'rail', 'railing', 'stopper'})
SOUND_MODES = frozenset({'auto', 'stone', 'wood', 'metal', 'none'})
CLEARANCE_MODES = frozenset({'auto', 'check', 'allow'})

_PROP_KEYS = frozenset(
    {
        'name',
        'def',
        'obj',
        'parts',
        'gltf',
        'node',
        'scale',
        'import_materials',
        'material_map',
        'max_vertices',
        'uv_scale',
        'position',
        'turn',
        'visible',
        'collision',
        'sound',
        'shadow',
        'shadow_materials',
        'clearance',
    }
)
_DEF_KEYS = frozenset(
    {
        'obj',
        'parts',
        'gltf',
        'node',
        'scale',
        'import_materials',
        'material_map',
        'max_vertices',
        'uv_scale',
    }
)

# Route space occupancy kinds that non-colliding decorative props must never enter.
_CLEARANCE_KINDS = frozenset(
    {
        'ball clearance',
        'floor headroom',
        'rail',
        'balloon departure',
        'floor passage',
        'landing clearance',
    }
)


@dataclass(frozen=True)
class PreparedAssets:
    """Custom props, embedded materials, and explicit glTF semantic anchors prepared for a build."""

    props: list[dict[str, Any]]
    custom_materials: list[dict[str, Any]]
    anchors: list[dict[str, Any]]


def _sanitize_stem(name: str) -> str:
    cleaned = re.sub(r'[^A-Za-z0-9_.-]+', '_', name).strip('._')
    return cleaned or 'Prop'


def _resolve_groups(collision: str, sound: str, shadow: str | bool) -> list[str]:
    return resolve_collision_groups(collision, sound, shadow)


def _raw_obj_vertex_count(path: Path) -> int:
    """Count distinct (v_idx, vt_idx, vn_idx) index tuples matching libnmo's C OBJ importer."""
    v_n = vt_n = vn_n = 0
    seen: set[tuple[int, int, int]] = set()
    for line in path.read_text(encoding='utf-8').splitlines():
        parts = line.split()
        if not parts:
            continue
        head = parts[0]
        if head == 'v':
            v_n += 1
        elif head == 'vt':
            vt_n += 1
        elif head == 'vn':
            vn_n += 1
        elif head == 'f':
            for tok in parts[1:]:
                segs = tok.split('/')
                vi = int(segs[0])
                vi = v_n + vi + 1 if vi < 0 else vi
                if not 1 <= vi <= v_n:
                    raise ValueError(f'OBJ {path.name}: vertex index {segs[0]} out of range 1..{v_n}')
                ti = int(segs[1]) if len(segs) > 1 and segs[1] else 0
                if ti < 0:
                    ti = vt_n + ti + 1
                if ti != 0 and not 1 <= ti <= vt_n:
                    raise ValueError(f'OBJ {path.name}: texcoord index {segs[1]} out of range 1..{vt_n}')
                ni = int(segs[2]) if len(segs) > 2 and segs[2] else 0
                if ni < 0:
                    ni = vn_n + ni + 1
                if ni != 0 and not 1 <= ni <= vn_n:
                    raise ValueError(f'OBJ {path.name}: normal index {segs[2]} out of range 1..{vn_n}')
                seen.add((vi, ti, ni))
    return len(seen)


def _validate_uv_scale(value, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f'prop {label!r}: uv_scale must be a finite positive number')
    val = float(value)
    if not math.isfinite(val) or val <= 0.0:
        raise ValueError(f'prop {label!r}: uv_scale must be a finite positive number')
    return val


def _validate_gltf_options(spec: dict, label: str) -> None:
    if not isinstance(spec['gltf'], str) or not spec['gltf'].strip():
        raise ValueError(f'prop {label!r}: "gltf" must be a non-empty path string')
    if 'node' in spec and (not isinstance(spec['node'], str) or not spec['node'].strip()):
        raise ValueError(f'prop {label!r}: "node" must be a non-empty string')
    if 'scale' in spec:
        scale = spec['scale']
        if isinstance(scale, bool) or not isinstance(scale, (int, float)) or not math.isfinite(scale) or scale <= 0.0:
            raise ValueError(f'prop {label!r}: "scale" must be a finite positive number')
    if 'import_materials' in spec and not isinstance(spec['import_materials'], bool):
        raise ValueError(f'prop {label!r}: "import_materials" must be boolean')
    if 'material_map' in spec:
        mmap = spec['material_map']
        if not isinstance(mmap, dict) or any(
            not isinstance(k, str) or not isinstance(v, str) or not k or not v
            for k, v in mmap.items()
        ):
            raise ValueError(f'prop {label!r}: "material_map" must map non-empty strings to material names')
    if 'max_vertices' in spec:
        mv = spec['max_vertices']
        if isinstance(mv, bool) or not isinstance(mv, int) or not 3 <= mv <= MAX_CKMESH_VERTICES:
            raise ValueError(
                f'prop {label!r}: "max_vertices" must be an int in 3..{MAX_CKMESH_VERTICES}'
            )


def _validate_def_schema(spec: dict, label: str) -> None:
    sources = sum(k in spec for k in ('obj', 'parts', 'gltf'))
    if sources != 1:
        raise ValueError(f'prop {label!r} must specify exactly one of "obj", "parts", or "gltf"')
    if 'obj' in spec:
        if not isinstance(spec['obj'], str) or not spec['obj']:
            raise ValueError(f'prop {label!r}: "obj" must be a non-empty path string')
    elif 'parts' in spec:
        if not isinstance(spec['parts'], list) or not spec['parts']:
            raise ValueError(f'prop {label!r}: "parts" must be a non-empty list')
    else:
        _validate_gltf_options(spec, label)
    if 'uv_scale' in spec:
        _validate_uv_scale(spec['uv_scale'], label)


def _validate_obj(
    path: Path, valid_materials: set[str], label: str
) -> tuple[list[Triangle], set[str], int]:
    """Reads and validates an OBJ prop against Ballance mesh invariants."""
    triangles = read_obj(path)
    if not triangles:
        raise ValueError(f'prop {label!r}: OBJ {path.name} contains no triangles')
    used_materials: set[str] = set()
    degen = 0
    bad_normals = 0
    for tri in triangles:
        if tri.material:
            if valid_materials and tri.material not in valid_materials:
                raise ValueError(
                    f'prop {label!r}: unknown Ballance material {tri.material!r} in {path.name}'
                )
            used_materials.add(tri.material)
        a, b, c = tri.points
        if not all(math.isfinite(coord) for pt in (a, b, c) for coord in pt):
            raise ValueError(f'prop {label!r}: non-finite vertex position in {path.name}')
        if tri.uvs is not None and not all(
            math.isfinite(coord) for uv in tri.uvs for coord in uv
        ):
            raise ValueError(f'prop {label!r}: non-finite texture coordinate in {path.name}')
        ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
        vx, vy, vz = c[0] - a[0], c[1] - a[1], c[2] - a[2]
        cx, cy, cz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
        if not (math.isfinite(cx) and math.isfinite(cy) and math.isfinite(cz)) or (
            cx * cx + cy * cy + cz * cz <= 1e-12
        ):
            degen += 1
        normals = tri.normals or (None, None, None)
        for nrm in normals:
            if nrm is not None:
                if not all(math.isfinite(coord) for coord in nrm):
                    bad_normals += 1
                    continue
                length = math.sqrt(nrm[0] * nrm[0] + nrm[1] * nrm[1] + nrm[2] * nrm[2])
                if not math.isfinite(length) or abs(length - 1.0) > 1e-3:
                    bad_normals += 1
    vertex_count = _raw_obj_vertex_count(path)
    if vertex_count > MAX_CKMESH_VERTICES:
        raise ValueError(
            f'prop {label!r}: {vertex_count} vertices exceed CKMesh limit ({MAX_CKMESH_VERTICES})'
        )
    if degen:
        raise ValueError(f'prop {label!r}: {degen} degenerate zero-area triangle(s) in {path.name}')
    if bad_normals:
        raise ValueError(
            f'prop {label!r}: {bad_normals} non-unit vertex normal(s) in {path.name}'
        )
    return triangles, used_materials, vertex_count


def _world_tri_boxes(
    triangles: list[Triangle], position: list[float], turn: float
) -> list[tuple[float, float, float, float, float, float]]:
    px, py, pz = position
    rad = math.radians(turn)
    c, s = math.cos(rad), math.sin(rad)
    boxes = []
    for tri in triangles:
        pts = [
            (p[0] * c + p[2] * s + px, p[1] + py, -p[0] * s + p[2] * c + pz)
            for p in tri.points
        ]
        boxes.append(bounds(pts))
    return boxes


def _check_clearance(
    name: str,
    triangles: list[Triangle],
    position: list[float],
    turn: float,
    space,
) -> None:
    tri_boxes = _world_tri_boxes(triangles, position, turn)
    for hit in space.query(tri_boxes, margin=SCENERY_MARGIN):
        kind = hit.get('kind', '')
        if kind in _CLEARANCE_KINDS or 'mechanism' in kind:
            where = hit.get('where') or position
            raise ValueError(
                f'prop {name!r} intrudes within {SCENERY_MARGIN}u of '
                f'{hit.get("owner")} ({kind}) near '
                f'({where[0]:.1f}, {where[1]:.1f}, {where[2]:.1f}); '
                'move it clear or set "clearance": "allow" for intentional contact'
            )


def _resolve_source_file(raw_path: str, route_dir: Path | None, label: str, kind: str) -> Path:
    path = Path(raw_path)
    if not path.is_absolute() and route_dir is not None:
        candidate = route_dir / path
        if candidate.is_file():
            path = candidate
    if not path.is_file():
        raise ValueError(f'prop {label!r}: {kind} file not found: {raw_path}')
    return path.resolve()


def _unique_filename(out: Path, stem: str, used: set[str], salt: str = '') -> str:
    base = f'Prop_{_sanitize_stem(stem)}'
    candidate = f'{base}.obj'
    if candidate not in used and not (out / candidate).exists():
        used.add(candidate)
        return candidate
    digest = hashlib.sha256((salt or stem).encode('utf-8')).hexdigest()[:8]
    candidate = f'{base}_{digest}.obj'
    index = 2
    while candidate in used or (out / candidate).exists():
        candidate = f'{base}_{digest}_{index}.obj'
        index += 1
    used.add(candidate)
    return candidate


def _materialize_def(
    spec: dict,
    stem: str,
    out: Path,
    valid_materials: set[str],
    used_files: set[str],
    route_dir: Path | None,
    external_cache: dict[Path, tuple[str, list[Triangle], set[str], int]],
    label: str,
) -> tuple[str, list[Triangle], set[str], int]:
    _validate_def_schema(spec, label)
    if 'obj' in spec:
        src = _resolve_source_file(spec['obj'], route_dir, label, 'OBJ')
        if src in external_cache:
            return external_cache[src]
        filename = _unique_filename(out, src.stem, used_files, salt=str(src))
        dst = out / filename
        shutil.copyfile(src, dst)
        tris, mats, verts = _validate_obj(dst, valid_materials, label)
        entry = (filename, tris, mats, verts)
        external_cache[src] = entry
        return entry
    uv_scale = _validate_uv_scale(spec.get('uv_scale', 0.2), label)
    sculpt = build_from_spec(spec['parts'], uv_scale=uv_scale)
    filename = _unique_filename(out, stem, used_files)
    dst = out / filename
    sculpt.write(dst)
    tris, mats, verts = _validate_obj(dst, valid_materials, label)
    return (filename, tris, mats, verts)


def _build_clearance_space(layout, assets):
    space = route_space(layout)
    if assets is not None:
        for part in layout.parts:
            _, room = part_boxes(part, assets)
            owner = part_id(part)
            for box in room:
                space.add(Volume(owner, 'floor headroom', box))
    return space


def _chunk_bbox(tris: list[Triangle]) -> Box | None:
    pts = [p for t in tris for p in t.points]
    if not pts:
        return None
    return bounds(pts)


def prepare_assets(
    route: dict,
    layout,
    out: Path,
    presets: list[dict],
    *,
    assets=None,
    route_dir: Path | None = None,
    external_shadow_receivers: list[Box] | None = None,
) -> PreparedAssets:
    """Prepare custom embedded materials, procedural/OBJ/glTF props, and explicit glTF anchors."""
    raw_materials = route.get('materials', [])
    raw_defs = route.get('prop_defs', {})
    raw_props = route.get('props', [])
    if not raw_materials and not raw_defs and not raw_props:
        return PreparedAssets(props=[], custom_materials=[], anchors=[])
    if not isinstance(raw_defs, dict):
        raise ValueError('prop_defs must be a JSON object')
    if not isinstance(raw_props, list):
        raise ValueError('props must be a JSON list')

    used_files: set[str] = set()
    custom_materials, valid_materials = prepare_custom_materials(
        raw_materials, out, presets, route_dir=route_dir, used_files=used_files
    )
    custom_mat_names = {m['name'] for m in custom_materials}

    external_cache: dict[Path, tuple[str, list[Triangle], set[str], int]] = {}
    compiled_defs: dict[str, tuple[str, list[Triangle], set[str], int]] = {}
    gltf_mat_cache: dict[tuple[Path, bool, tuple[tuple[str, str], ...]], dict[str, str]] = {}
    shadow_boxes: list[Box] = list(external_shadow_receivers) if external_shadow_receivers else []

    validated_defs: dict[str, dict] = {}
    for def_name, spec in raw_defs.items():
        if not isinstance(def_name, str) or not def_name:
            raise ValueError('prop_defs keys must be non-empty strings')
        if not isinstance(spec, dict):
            raise ValueError(f'prop_defs.{def_name} must be an object')
        extra = set(spec) - _DEF_KEYS
        if extra:
            raise ValueError(f'prop_defs.{def_name} has unknown keys: {sorted(extra)}')
        _validate_def_schema(spec, f'prop_defs.{def_name}')
        validated_defs[def_name] = spec

    space = None
    seen_names: set[str] = set()
    built: list[dict[str, Any]] = []
    anchors: list[dict[str, Any]] = []

    for index, item in enumerate(raw_props):
        if not isinstance(item, dict):
            raise ValueError(f'props[{index}] must be an object')
        extra = set(item) - _PROP_KEYS
        if extra:
            raise ValueError(f'props[{index}] has unknown keys: {sorted(extra)}')
        name = item.get('name')
        if not isinstance(name, str) or not name.strip():
            raise ValueError(f'props[{index}] requires a non-empty string "name"')
        if name in seen_names:
            raise ValueError(f'duplicate prop name: {name!r}')

        sources = sum(k in item for k in ('def', 'obj', 'parts', 'gltf'))
        if sources != 1:
            raise ValueError(
                f'prop {name!r} must specify exactly one of "def", "obj", "parts", or "gltf"'
            )

        raw_pos = item.get('position', [0.0, 0.0, 0.0])
        if (
            not isinstance(raw_pos, (list, tuple))
            or len(raw_pos) != 3
            or any(
                isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
                for v in raw_pos
            )
        ):
            raise ValueError(f'prop {name!r}: "position" must be finite [x, y, z]')
        position = [float(raw_pos[0]), float(raw_pos[1]), float(raw_pos[2])]
        raw_turn = item.get('turn', 0.0)
        if (
            isinstance(raw_turn, bool)
            or not isinstance(raw_turn, (int, float))
            or not math.isfinite(raw_turn)
        ):
            raise ValueError(f'prop {name!r}: "turn" must be a finite number')
        turn = float(raw_turn)
        visible = item.get('visible', True)
        if not isinstance(visible, bool):
            raise ValueError(f'prop {name!r}: "visible" must be boolean')
        collision = item.get('collision', 'none')
        sound = item.get('sound', 'auto')
        shadow = receiver_flag(item, collision, visible)
        if 'shadow_materials' in item:
            materials = item['shadow_materials']
            if (
                item.get('shadow') != 'layered'
                or not isinstance(materials, list)
                or not materials
                or not all(isinstance(m, str) and m for m in materials)
            ):
                raise ValueError('shadow_materials needs layered shadows and a list of materials')
        clearance = item.get('clearance', 'auto')
        if clearance not in CLEARANCE_MODES:
            raise ValueError(f'prop {name!r}: unknown clearance mode {clearance!r}')

        resolved_spec: dict[str, Any]
        if 'def' in item:
            def_name = item['def']
            if def_name not in validated_defs:
                raise ValueError(f'prop {name!r} references unknown prop_def: {def_name!r}')
            resolved_spec = dict(validated_defs[def_name])
            for override_key in ('node', 'scale', 'import_materials', 'material_map', 'max_vertices'):
                if override_key in item:
                    resolved_spec[override_key] = item[override_key]
        else:
            resolved_spec = {
                k: item[k]
                for k in (
                    'obj',
                    'parts',
                    'gltf',
                    'node',
                    'scale',
                    'import_materials',
                    'material_map',
                    'max_vertices',
                    'uv_scale',
                )
                if k in item
            }

        if 'gltf' in resolved_spec:
            if item.get('shadow') == 'layered':
                raise ValueError('glTF already partitions receivers; use shadow=true')
            _validate_gltf_options(resolved_spec, name)
            gltf_src = _resolve_source_file(resolved_spec['gltf'], route_dir, name, 'glTF')
            imp_mats = bool(resolved_spec.get('import_materials', True))
            explicit_map = dict(resolved_spec.get('material_map') or {})
            mat_cache_key = (gltf_src, imp_mats, tuple(sorted(explicit_map.items())))
            merged_map = dict(gltf_mat_cache.get(mat_cache_key, {}))
            merged_map.update(explicit_map)
            res = import_gltf_asset(
                gltf_src,
                out,
                name=name,
                valid_materials=valid_materials,
                used_files=used_files,
                position=(position[0], position[1], position[2]),
                turn=turn,
                scale=float(resolved_spec.get('scale', 1.0)),
                visible=visible,
                collision=collision,
                sound=sound,
                shadow=shadow,
                node_filter=resolved_spec.get('node'),
                import_materials=imp_mats,
                material_map=merged_map or None,
                material_prefix=item.get('def') or name,
                max_vertices=int(resolved_spec.get('max_vertices', MAX_CKMESH_VERTICES)),
                external_shadow_receivers=shadow_boxes,
            )
            gltf_mat_cache.setdefault(mat_cache_key, {}).update(res.material_bindings)
            for cm in res.custom_materials:
                if cm['name'] not in custom_mat_names:
                    custom_materials.append(cm)
                    custom_mat_names.add(cm['name'])
            anchors.extend(res.anchors)
            seen_names.add(name)

            for chunk in res.chunks:
                if chunk.name != name and chunk.name in seen_names:
                    raise ValueError(f'duplicate prop chunk name: {chunk.name!r}')
                seen_names.add(chunk.name)
                do_check = (chunk.collision == 'none') if clearance == 'auto' else (clearance == 'check')
                if do_check:
                    if space is None:
                        space = _build_clearance_space(layout, assets)
                    _check_clearance(chunk.name, chunk.world_triangles, [0.0, 0.0, 0.0], 0.0, space)
                if 'Shadow' in chunk.groups:
                    cbox = _chunk_bbox(chunk.world_triangles)
                    if cbox is not None:
                        shadow_boxes.append(cbox)
                record: dict[str, Any] = {
                    'name': chunk.name,
                    'obj': chunk.obj,
                    'position': chunk.position,
                    'turn': chunk.turn,
                    'visible': chunk.visible,
                    'collision': chunk.collision,
                    'groups': chunk.groups,
                    'clearance': 'check' if do_check else 'allow',
                    'materials': chunk.materials,
                    'vertices': chunk.vertices,
                    'triangles': chunk.triangles,
                    'source_gltf': gltf_src.name,
                }
                if chunk.name != name:
                    record['chunk_of'] = name
                built.append(record)
            continue

        seen_names.add(name)
        if 'def' in item:
            def_name = item['def']
            if def_name not in compiled_defs:
                compiled_defs[def_name] = _materialize_def(
                    validated_defs[def_name],
                    def_name,
                    out,
                    valid_materials,
                    used_files,
                    route_dir,
                    external_cache,
                    label=f'prop_defs.{def_name}',
                )
            filename, tris, mats, verts = compiled_defs[def_name]
        else:
            filename, tris, mats, verts = _materialize_def(
                resolved_spec,
                name,
                out,
                valid_materials,
                used_files,
                route_dir,
                external_cache,
                label=name,
            )

        groups = _resolve_groups(collision, sound, shadow)
        do_check = (collision == 'none') if clearance == 'auto' else (clearance == 'check')
        if do_check:
            if space is None:
                space = _build_clearance_space(layout, assets)
            _check_clearance(name, tris, position, turn, space)

        built.append(
            {
                'name': name,
                'obj': filename,
                'position': position,
                'turn': turn,
                'visible': visible,
                'collision': collision,
                'groups': groups,
                'clearance': 'check' if do_check else 'allow',
                'materials': sorted(mats),
                'vertices': verts,
                'triangles': len(tris),
            }
        )
    return PreparedAssets(props=built, custom_materials=custom_materials, anchors=anchors)


def prepare(
    route: dict,
    layout,
    out: Path,
    presets: list[dict],
    *,
    assets=None,
    route_dir: Path | None = None,
) -> list[dict]:
    """Builds/copies, validates, and clearance-checks custom props in route."""
    return prepare_assets(route, layout, out, presets, assets=assets, route_dir=route_dir).props
