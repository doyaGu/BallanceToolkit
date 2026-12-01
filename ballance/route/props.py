"""First-class custom 3D props and architectural structures for route builds.

Authors declare reusable definitions under ``prop_defs`` and placements under
``props`` in ``route.json``. Definitions can be built procedurally with
``ballance.kit.sculpt`` parts or loaded from external Wavefront OBJ files.
Each prop validates materials, normals, triangle area and vertex limits, checks
gameplay spatial clearance unless opted out, resolves optional physics/sound
groups, and shares identical meshes via ``mesh.of`` in the manifest.
"""

from __future__ import annotations

import hashlib
import math
import re
import shutil
from pathlib import Path

from ..core.obj import Triangle, read_obj
from ..core.space import Volume, bounds
from ..kit.sculpt import build_from_spec
from .clashes import part_boxes
from .spaces import SCENERY_MARGIN, part_id, route_space

MAX_CKMESH_VERTICES = 65535

COLLISION_MODES = frozenset({'none', 'floor', 'wood', 'rail', 'railing', 'stopper'})
SOUND_MODES = frozenset({'auto', 'stone', 'wood', 'metal', 'none'})
CLEARANCE_MODES = frozenset({'auto', 'check', 'allow'})

_PROP_KEYS = frozenset(
    {
        'name',
        'def',
        'obj',
        'parts',
        'uv_scale',
        'position',
        'turn',
        'visible',
        'collision',
        'sound',
        'shadow',
        'clearance',
    }
)
_DEF_KEYS = frozenset({'obj', 'parts', 'uv_scale'})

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


def _sanitize_stem(name: str) -> str:
    cleaned = re.sub(r'[^A-Za-z0-9_.-]+', '_', name).strip('._')
    return cleaned or 'Prop'


def _resolve_groups(collision: str, sound: str, shadow: str | bool) -> list[str]:
    if collision not in COLLISION_MODES:
        raise ValueError(f'unknown prop collision mode: {collision!r}')
    if sound not in SOUND_MODES:
        raise ValueError(f'unknown prop sound mode: {sound!r}')
    if shadow != 'auto' and not isinstance(shadow, bool):
        raise ValueError(f'prop shadow must be "auto" or boolean, got {shadow!r}')

    groups: list[str] = []
    if collision in ('floor', 'wood'):
        groups.append('Phys_Floors')
    elif collision in ('rail', 'railing'):
        groups.append('Phys_FloorRails')
    elif collision == 'stopper':
        groups.append('Phys_FloorStopper')

    resolved_sound = sound
    if resolved_sound == 'auto':
        resolved_sound = {
            'none': 'none',
            'stopper': 'none',
            'floor': 'stone',
            'wood': 'wood',
            'rail': 'metal',
            'railing': 'metal',
        }[collision]

    if resolved_sound == 'stone':
        if collision == 'railing':
            groups.append('Sound_HitID_01')
        else:
            groups.extend(['Sound_RollID_01', 'Sound_HitID_01'])
    elif resolved_sound == 'wood':
        if collision == 'railing':
            groups.append('Sound_HitID_02')
        else:
            groups.extend(['Sound_RollID_02', 'Sound_HitID_02'])
    elif resolved_sound == 'metal':
        if collision == 'railing':
            groups.append('Sound_HitID_03')
        else:
            groups.extend(['Sound_RollID_03', 'Sound_HitID_03'])

    want_shadow = collision in ('floor', 'wood') if shadow == 'auto' else shadow
    if want_shadow:
        groups.append('Shadow')
    return groups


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


def _validate_def_schema(spec: dict, label: str) -> None:
    has_obj = 'obj' in spec
    has_parts = 'parts' in spec
    if has_obj == has_parts:
        raise ValueError(f'prop {label!r} must specify exactly one of "obj" or "parts"')
    if has_obj:
        if not isinstance(spec['obj'], str) or not spec['obj']:
            raise ValueError(f'prop {label!r}: "obj" must be a non-empty path string')
    else:
        if not isinstance(spec['parts'], list) or not spec['parts']:
            raise ValueError(f'prop {label!r}: "parts" must be a non-empty list')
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


def _resolve_source_obj(raw_path: str, route_dir: Path | None, label: str) -> Path:
    path = Path(raw_path)
    if not path.is_absolute():
        if route_dir is not None:
            candidate = route_dir / path
            if candidate.is_file():
                path = candidate
    if not path.is_file():
        raise ValueError(f'prop {label!r}: OBJ file not found: {raw_path}')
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
        src = _resolve_source_obj(spec['obj'], route_dir, label)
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
    raw_defs = route.get('prop_defs', {})
    raw_props = route.get('props', [])
    if not raw_defs and not raw_props:
        return []
    if not isinstance(raw_defs, dict):
        raise ValueError('prop_defs must be a JSON object')
    if not isinstance(raw_props, list):
        raise ValueError('props must be a JSON list')

    valid_materials = {m['name'] for m in presets}
    used_files: set[str] = set()
    external_cache: dict[Path, tuple[str, list[Triangle], set[str], int]] = {}
    compiled_defs: dict[str, tuple[str, list[Triangle], set[str], int]] = {}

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
    built: list[dict] = []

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
        seen_names.add(name)

        sources = sum(k in item for k in ('def', 'obj', 'parts'))
        if sources != 1:
            raise ValueError(
                f'prop {name!r} must specify exactly one of "def", "obj", or "parts"'
            )
        if 'def' in item:
            def_name = item['def']
            if def_name not in validated_defs:
                raise ValueError(f'prop {name!r} references unknown prop_def: {def_name!r}')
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
            spec = {k: item[k] for k in ('obj', 'parts', 'uv_scale') if k in item}
            filename, tris, mats, verts = _materialize_def(
                spec,
                name,
                out,
                valid_materials,
                used_files,
                route_dir,
                external_cache,
                label=name,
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
        shadow = item.get('shadow', 'auto')
        clearance = item.get('clearance', 'auto')
        if clearance not in CLEARANCE_MODES:
            raise ValueError(f'prop {name!r}: unknown clearance mode {clearance!r}')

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
    return built
