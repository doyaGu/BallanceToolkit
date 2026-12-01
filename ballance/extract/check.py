"""Checks of a Ballance level file against the rules of
docs/ballance-level-format.md.

The level is read with the nmo CLI and the findings reported by severity:

  error    the level does not play: no start or end, reset points and
           checkpoints that do not add up, no floors, no fall zone group
  warning  it plays but something is off: falls never detected, an element
           in no sector, a visible fall zone, a start or checkpoint without
           its geometry, no sky
  info     what the game reports and gets over, such as a missing element
           group (one load-time error, like the original levels)
"""

from __future__ import annotations

import math
import re
from collections import defaultdict
from pathlib import Path

from ..core.nmo import Nmo, matrix_of, place
from ..game.catalog import ELEMENT_KINDS, LEVEL_CLASSES, NAMED_GROUPS, SOUND_GROUPS, element_kind

# A box: the 8 corners, or 24 vertices with a normal per face.
PLACEHOLDER_VERTICES = 24
# PR_Resetpoint_{N+1} stands where PC_TwoFlames_N does.
CHECKPOINT_TOLERANCE = 1.0
MAX_MESH_VERTICES = 65535
_IDENTITY_MATRIX = (
    1.0, 0.0, 0.0, 0.0,
    0.0, 1.0, 0.0, 0.0,
    0.0, 0.0, 1.0, 0.0,
    0.0, 0.0, 0.0, 1.0,
)
_VEC3_RE = re.compile(r'[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?')
_NON_FINITE_RE = re.compile(r'\b(?:nan|inf|infinity)\b', re.IGNORECASE)


class Report:
    def __init__(self) -> None:
        self.items: list[dict] = []

    def add(self, severity: str, code: str, message: str) -> None:
        self.items.append({'severity': severity, 'code': code, 'message': message})

    def count(self, severity: str) -> int:
        return sum(1 for item in self.items if item['severity'] == severity)


def numbered(names: list[str], prefix: str) -> list[int] | None:
    """The numbers of names prefix_NN (two-digit zero-padded), or None."""
    numbers = []
    for name in names:
        match = re.fullmatch(re.escape(prefix) + r'_(\d{2})', name)
        if match is None:
            return None
        numbers.append(int(match.group(1)))
    return sorted(numbers)


def position(matrix: str) -> tuple[float, float, float] | None:
    vals = matrix_of(matrix)
    if len(vals) < 15:
        return None
    return vals[12], vals[13], vals[14]


def _is_identity_matrix(matrix_text: str) -> bool:
    values = matrix_of(matrix_text)
    return len(values) == 16 and all(
        abs(a - b) <= 1e-5 for a, b in zip(values, _IDENTITY_MATRIX)
    )


def _parse_vec3(text: str) -> tuple[float, float, float] | None:
    raw = text or ''
    if _NON_FINITE_RE.search(raw):
        return None
    nums = [float(x) for x in _VEC3_RE.findall(raw)]
    if len(nums) != 3 or not all(math.isfinite(v) for v in nums):
        return None
    return (nums[0], nums[1], nums[2])


def _check_meshes(
    meshes: list[dict],
    visible_meshes: set[int],
    floor_meshes: set[int],
    report: Report,
) -> None:
    non_unit: list[str] = []
    welded_hard: list[str] = []
    for mesh in meshes:
        mesh_id = mesh['id']
        if mesh_id not in visible_meshes:
            continue
        fields = {f['name']: f for f in mesh['fields']}
        if 'VXMESH_PRELITMODE' in str(fields.get('flags', {}).get('value', '')):
            continue
        verts = fields.get('vertices', {}).get('items') or []
        if not verts:
            continue
        positions: list[tuple[float, float, float]] = []
        normals: list[tuple[float, float, float]] = []
        has_bad_unit = False
        has_zero_normal = False
        has_nonzero_normal = False
        for v in verts:
            vfields = {vf['name']: vf.get('value', '') for vf in v.get('fields', [])}
            pos = _parse_vec3(vfields.get('position', ''))
            n = _parse_vec3(vfields.get('normal', ''))
            positions.append(pos if pos is not None else (0.0, 0.0, 0.0))
            if n is None:
                normals.append((0.0, 0.0, 0.0))
                has_bad_unit = True
                continue
            normals.append(n)
            length = math.sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2])
            if length <= 1e-6:
                has_zero_normal = True
            else:
                has_nonzero_normal = True
                if abs(length - 1.0) > 0.05:
                    has_bad_unit = True
        # Mixed stored normals with stray (0,0,0) vertices on floor/rail meshes won't
        # trigger BuildNormals() on load and render black in Virtools (retail flame
        # markers PS_FourFlames/PC_TwoFlames intentionally keep (0,0,0) on unlit quads).
        if has_zero_normal and has_nonzero_normal and mesh_id in floor_meshes:
            has_bad_unit = True
        if has_bad_unit:
            non_unit.append(mesh['name'])
        if has_zero_normal and mesh_id in floor_meshes:
            indices = fields.get('face_vertex_indices', {}).get('items') or []
            vfaces: dict[int, list[tuple[float, float, float]]] = defaultdict(list)
            for k in range(0, len(indices) - 2, 3):
                a, b, c = indices[k], indices[k + 1], indices[k + 2]
                if a >= len(positions) or b >= len(positions) or c >= len(positions):
                    continue
                pa, pb, pc = positions[a], positions[b], positions[c]
                ux, uy, uz = pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]
                vx, vy, vz = pc[0] - pa[0], pc[1] - pa[1], pc[2] - pa[2]
                nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
                ln = math.sqrt(nx * nx + ny * ny + nz * nz)
                if ln > 1e-9:
                    fn = (nx / ln, ny / ln, nz / ln)
                    for vi in (a, b, c):
                        vfaces[vi].append(fn)
            for vi, fns in vfaces.items():
                n = normals[vi]
                if n[0] * n[0] + n[1] * n[1] + n[2] * n[2] <= 1e-12 and len(fns) > 1:
                    if any(
                        fa[0] * fb[0] + fa[1] * fb[1] + fa[2] * fb[2] < 0.2
                        for i, fa in enumerate(fns)
                        for fb in fns[i + 1 :]
                    ):
                        welded_hard.append(mesh['name'])
                        break
    if non_unit:
        report.add(
            'warning',
            'mesh_non_unit_normals',
            f'{len(non_unit)} visible mesh(es) have non-unit or non-finite vertex normals: '
            f'{", ".join(sorted(non_unit)[:10])}',
        )
    if welded_hard:
        report.add(
            'warning',
            'mesh_welded_hard_edges',
            f'{len(welded_hard)} visible floor mesh(es) have zero-normal vertices shared across '
            'sharp edges, which Virtools BuildNormals() will over-smooth and darken: '
            f'{", ".join(sorted(welded_hard)[:10])}',
        )


def _check_shadow_geometry(
    shadow_entities: list[tuple[str, dict]],
    meshes_by_id: dict[int, dict],
    report: Report,
) -> None:
    """Detect intra-mesh vertical floor overlaps and inter-mesh AABB upward shadow bleed."""
    intra_overlaps: list[str] = []
    # (name, full_bbox, upward_cells_dict[(ix,iz) -> (min_y, max_y)])
    entity_cells: list[
        tuple[str, tuple[float, float, float, float, float, float], dict[tuple[int, int], list[float]]]
    ] = []
    for name, fields in shadow_entities:
        mesh_id = fields.get('current_mesh')
        mesh = meshes_by_id.get(mesh_id) if mesh_id else None
        if mesh is None:
            continue
        mat = matrix_of(str(fields.get('world_matrix', '')))
        if len(mat) != 16:
            mat = list(_IDENTITY_MATRIX)
        mfields = {f['name']: f for f in mesh['fields']}
        verts = mfields.get('vertices', {}).get('items') or []
        indices = mfields.get('face_vertex_indices', {}).get('items') or []
        if not verts or not indices:
            continue
        pts: list[tuple[float, float, float]] = []
        for v in verts:
            vfields = {vf['name']: vf.get('value', '') for vf in v.get('fields', [])}
            p = _parse_vec3(vfields.get('position', ''))
            pts.append(place(mat, p if p is not None else (0.0, 0.0, 0.0)))
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        zs = [p[2] for p in pts]
        full_bb = (min(xs), max(xs), min(ys), max(ys), min(zs), max(zs))
        cells: dict[tuple[int, int], list[float]] = defaultdict(list)
        for k in range(0, len(indices) - 2, 3):
            a, b, c = indices[k], indices[k + 1], indices[k + 2]
            if a >= len(pts) or b >= len(pts) or c >= len(pts):
                continue
            pa, pb, pc = pts[a], pts[b], pts[c]
            ux, uy, uz = pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]
            vx, vy, vz = pc[0] - pa[0], pc[1] - pa[1], pc[2] - pa[2]
            nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
            ln = math.sqrt(nx * nx + ny * ny + nz * nz)
            if ln > 1e-6 and ny / ln > 0.5:
                cx = (pa[0] + pb[0] + pc[0]) / 3.0
                cy = (pa[1] + pb[1] + pc[1]) / 3.0
                cz = (pa[2] + pb[2] + pc[2]) / 3.0
                cells[(int(math.floor(cx / 2.0)), int(math.floor(cz / 2.0)))].append(cy)
        if any(max(cys) - min(cys) > 2.5 for cys in cells.values()):
            intra_overlaps.append(name)
        if cells:
            entity_cells.append((name, full_bb, cells))

    if intra_overlaps:
        report.add(
            'warning',
            'shadow_vertical_overlap',
            f'{len(intra_overlaps)} Shadow object(s) merge vertically overlapping upward surfaces '
            f'into one mesh (ball shadow bleeds between decks): '
            f'{", ".join(sorted(intra_overlaps)[:10])}',
        )

    bleeds: list[str] = []
    for i in range(len(entity_cells)):
        na, bba, ca = entity_cells[i]
        for j in range(i + 1, len(entity_cells)):
            nb, bbb, cb = entity_cells[j]
            if min(bba[1], bbb[1]) - max(bba[0], bbb[0]) <= 0.1 or min(bba[5], bbb[5]) - max(bba[4], bbb[4]) <= 0.1:
                continue
            shared_keys = ca.keys() & cb.keys()
            if not shared_keys:
                continue
            bleed_ab = False
            bleed_ba = False
            for k in shared_keys:
                ya_hi, yb_hi = max(ca[k]), max(cb[k])
                if ya_hi > yb_hi + 2.5 and bba[2] <= yb_hi + 4.0:
                    bleed_ab = True
                if yb_hi > ya_hi + 2.5 and bbb[2] <= ya_hi + 4.0:
                    bleed_ba = True
            if bleed_ab:
                bleeds.append(f'{na} over {nb}')
            if bleed_ba:
                bleeds.append(f'{nb} over {na}')
    if bleeds:
        report.add(
            'warning',
            'shadow_aabb_bleed',
            f'{len(bleeds)} Shadow pair(s) have an upper mesh whose fmin.y dips into a lower '
            f'overlapping surface (upward shadow bleed): {", ".join(sorted(bleeds)[:8])}',
        )


def check(level: Path, nmo: Nmo) -> Report:
    report = Report()
    version_info = nmo.data('convert', 'version', str(level))
    file_version = version_info.get('file_version', 0)
    if file_version < 2 or file_version > 8:
        report.add(
            'error',
            'unsupported_file_version',
            f'file version is {file_version}, outside Virtools 2.1 range (2..8); '
            'original Ballance refuses to load it',
        )

    objects = nmo.data('object', 'list', str(level))['objects']
    names_by_class = defaultdict(list)
    for obj in objects:
        names_by_class[obj['class_name']].append(obj.get('name') or '')

    groups: dict[str, list[dict]] = {}
    for group in nmo.data('group', 'list', str(level))['groups']:
        if group['name'] in groups:
            report.add('error', 'duplicate_group', f'two groups are named {group["name"]}')
        groups[group['name']] = nmo.data('group', 'show', '--id', str(group['id']), str(level))[
            'members'
        ]

    # Key entities by object ID so duplicate object names never collide or get overwritten;
    # keep name -> first entity fields for marker pair checks and legacy test mocks without IDs.
    entities_by_id: dict[int, tuple[str, dict]] = {}
    entities: dict[str, dict] = {}
    name_to_ids: dict[str, list[int]] = defaultdict(list)
    for obj in nmo.data('object', 'export', '--class', 'CK3dObject', str(level))['objects']:
        fields = {f['name']: f.get('value') for f in obj['fields']}
        oid = obj.get('id')
        if oid is not None:
            entities_by_id[oid] = (obj['name'], fields)
            name_to_ids[obj['name']].append(oid)
        entities[obj['name']] = fields
    mesh_list = nmo.data('mesh', 'list', str(level))['meshes']
    mesh_vertices = {m['id']: m['vertices'] for m in mesh_list}
    for m in mesh_list:
        if m['vertices'] > MAX_MESH_VERTICES:
            report.add(
                'error',
                'mesh_vertex_limit',
                f'mesh {m["name"]} has {m["vertices"]} vertices (CKMesh 16-bit limit is '
                f'{MAX_MESH_VERTICES})',
            )

    def members(name: str) -> list[str]:
        return [m['name'] for m in groups.get(name, [])]

    def member_ids(group_name: str) -> set[int]:
        ids: set[int] = set()
        for m in groups.get(group_name, []):
            mid = m.get('id')
            if mid is not None:
                if mid in entities_by_id:
                    ids.add(mid)
            else:
                ids.update(name_to_ids.get(m['name'], ()))
        return ids

    def fields_visible(fields: dict) -> bool:
        # The CKObject flag decides (CKObject::IsVisible; libnmo shows its bit
        # as CK_OBJECT_INTERFACEOBJ), whatever the moveable flag says.
        return 'CK_OBJECT_INTERFACEOBJ' in str(fields.get('visibility_flags', ''))

    def visible(name: str) -> bool:
        return fields_visible(entities.get(name, {}))

    # What the file holds
    wrapper_classes = sorted(c for c in names_by_class if c in ('CKLevel', 'CKScene'))
    if wrapper_classes:
        report.add(
            'warning',
            'level_wrapper_classes',
            f'level file contains {", ".join(wrapper_classes)}; Virtools 2.1 Object Load '
            'merges levels instead of loading plain level objects',
        )
    others = sorted(
        {c for c in names_by_class if c not in LEVEL_CLASSES and c not in ('CKLevel', 'CKScene')}
    )
    if others:
        report.add(
            'info',
            'extra_classes',
            'the original levels hold only 3D objects, meshes, materials, textures '
            f'and groups; this one also has {", ".join(others)}',
        )

    # Virtools 2.1 entity transform flag hygiene
    worldaligned_moved = []
    worldaligned_identity = []
    for _oid, (name, fields) in entities_by_id.items():
        if 'VX_MOVEABLE_WORLDALIGNED' in str(fields.get('moveable_flags', '')):
            if _is_identity_matrix(str(fields.get('world_matrix', ''))):
                worldaligned_identity.append(name)
            else:
                worldaligned_moved.append(name)
    if worldaligned_moved:
        report.add(
            'error',
            'worldaligned_transformed',
            f'{len(worldaligned_moved)} transformed 3D object(s) keep VX_MOVEABLE_WORLDALIGNED, '
            'which breaks transforms and culling in Virtools 2.1: '
            f'{", ".join(sorted(worldaligned_moved)[:10])}',
        )
    if worldaligned_identity:
        report.add(
            'warning',
            'worldaligned_entity',
            f'{len(worldaligned_identity)} 3D object(s) keep VX_MOVEABLE_WORLDALIGNED '
            '(original levels clear it on every object): '
            f'{", ".join(sorted(worldaligned_identity)[:10])}',
        )

    # Virtools 2.1 CKTexture OLDTEXONLY layout hygiene
    if names_by_class.get('CKTexture'):
        bad_textures = []
        texonly_textures = []
        missing_ext_filename = []
        for tex in nmo.data('object', 'export', '--class', 'CKTexture', str(level))['objects']:
            tfields = {f['name']: f.get('value') for f in tex['fields']}
            if tfields.get('has_desired_video_format') and not tfields.get('has_transparent_color'):
                bad_textures.append(tex['name'])
            if tfields.get('uses_texonly_identifier'):
                texonly_textures.append(tex['name'])
            if 'EXTERNAL' in str(tfields.get('save_options', '')).upper():
                slots = next(
                    (f.get('items') for f in tex['fields'] if f['name'] == 'slot_filenames'),
                    None,
                )
                if slots is not None and not any(slots):
                    missing_ext_filename.append(tex['name'])
        if bad_textures:
            report.add(
                'error',
                'texture_missing_transparent_color',
                f'{len(bad_textures)} texture(s) omit transparent_color before '
                'desired_video_format in OLDTEXONLY, which Virtools 2.1 misreads: '
                f'{", ".join(sorted(bad_textures)[:10])}',
            )
        if texonly_textures:
            report.add(
                'error',
                'texture_uses_texonly',
                f'{len(texonly_textures)} texture(s) use CK_STATESAVE_TEXONLY instead of '
                f'OLDTEXONLY, which Virtools 2.1 ignores: {", ".join(sorted(texonly_textures)[:10])}',
            )
        if missing_ext_filename:
            report.add(
                'warning',
                'texture_missing_filename',
                f'{len(missing_ext_filename)} external texture(s) have empty slot_filenames: '
                f'{", ".join(sorted(missing_ext_filename)[:10])}',
            )

    # Start, end
    for group, prefix in (('PS_Levelstart', 'PS_FourFlames'), ('PE_Levelende', 'PE_Balloon')):
        held = members(group)
        if group not in groups:
            report.add('error', 'missing_marker_group', f'no {group} group')
        elif len(held) != 1:
            report.add('error', 'marker_count', f'{group} must hold one object, holds {len(held)}')
        elif not held[0].startswith(prefix + '_'):
            report.add('warning', 'marker_name', f'{group} holds {held[0]}, expected {prefix}_01')

    # Sectors: reset points, checkpoints
    resets = members('PR_Resetpoints')
    checkpoints = members('PC_Checkpoints')
    if not resets:
        report.add('error', 'no_resetpoints', 'PR_Resetpoints is missing or empty: no ball spawns')
    reset_numbers = numbered(resets, 'PR_Resetpoint')
    checkpoint_numbers = numbered(checkpoints, 'PC_TwoFlames')
    sectors = len(resets)
    if resets and reset_numbers != list(range(1, sectors + 1)):
        report.add(
            'error',
            'resetpoint_numbers',
            f'reset points must be PR_Resetpoint_01..{sectors:02d}: {sorted(resets)}',
        )
    if len(checkpoints) != max(sectors - 1, 0):
        report.add(
            'error',
            'checkpoint_count',
            f'{sectors} reset points need {max(sectors - 1, 0)} checkpoints, '
            f'PC_Checkpoints holds {len(checkpoints)}',
        )
    elif checkpoints and checkpoint_numbers != list(range(1, len(checkpoints) + 1)):
        report.add(
            'error',
            'checkpoint_numbers',
            f'checkpoints must be PC_TwoFlames_01..{len(checkpoints):02d}: {sorted(checkpoints)}',
        )
    if not checkpoints:
        report.add(
            'warning',
            'no_checkpoints',
            'PC_Checkpoints is empty or missing; original Ballance requires at least '
            'one checkpoint for the ESC pause menu to work',
        )
    ps_name = members('PS_Levelstart')[0] if len(members('PS_Levelstart')) == 1 else 'PS_FourFlames_01'
    if ps_name in entities and 'PR_Resetpoint_01' in entities:
        p_ps = position(str(entities[ps_name].get('world_matrix', '')))
        p_pr1 = position(str(entities['PR_Resetpoint_01'].get('world_matrix', '')))
        if p_ps is not None and p_pr1 is not None:
            if abs(p_ps[0] - p_pr1[0]) > CHECKPOINT_TOLERANCE or abs(p_ps[2] - p_pr1[2]) > CHECKPOINT_TOLERANCE:
                report.add(
                    'warning',
                    'resetpoint_off_start',
                    f'PR_Resetpoint_01 is not at {ps_name}: sector 1 spawns away from start',
                )
            elif p_pr1[1] <= p_ps[1]:
                report.add(
                    'warning',
                    'resetpoint_below_start',
                    f'PR_Resetpoint_01 is not above {ps_name}',
                )
    for n in range(1, len(checkpoints) + 1):
        pc, pr = f'PC_TwoFlames_{n:02d}', f'PR_Resetpoint_{n + 1:02d}'
        if pc in entities and pr in entities:
            p_pc = position(str(entities[pc].get('world_matrix', '')))
            p_pr = position(str(entities[pr].get('world_matrix', '')))
            if p_pc is None or p_pr is None:
                continue
            (cx, cy, cz), (rx, ry, rz) = p_pc, p_pr
            if abs(cx - rx) > CHECKPOINT_TOLERANCE or abs(cz - rz) > CHECKPOINT_TOLERANCE:
                report.add(
                    'warning',
                    'resetpoint_off_checkpoint',
                    f'{pr} is not at {pc}: sector {n + 1} respawns away from its checkpoint',
                )
            elif ry <= cy:
                report.add(
                    'warning',
                    'resetpoint_below_checkpoint',
                    f'{pr} is not above {pc} (originals: 3.33 higher)',
                )

    # The start and the checkpoints are drawn with the level's own meshes.
    for name in members('PS_Levelstart') + checkpoints:
        mesh = entities.get(name, {}).get('current_mesh')
        if mesh_vertices.get(mesh, 0) <= PLACEHOLDER_VERTICES:
            report.add(
                'warning',
                'marker_without_geometry',
                f'{name} has a {mesh_vertices.get(mesh, 0)}-vertex mesh; the game draws '
                "the start platform and the checkpoints with the level's mesh, so it "
                'shows as that',
            )

    # Sector and element groups
    if sectors >= 1 and 'Sector_01' not in groups:
        report.add(
            'error',
            'missing_sector_01',
            'Sector_01 group is missing; without it Ballance never initializes the finish balloon',
        )
    sector_of = defaultdict(list)
    for group, held in groups.items():
        match = re.fullmatch(r'Sector_(\d+)', group)
        if match is None:
            continue
        raw_num = match.group(1)
        number = int(raw_num)
        if number < 1 or len(raw_num) != 2 or (sectors and number > sectors):
            report.add(
                'warning',
                'sector_out_of_range',
                f'{group} must be two-digit Sector_01..Sector_{max(sectors, 1):02d}',
            )
        for member in held:
            if element_kind(member['name']) is None:
                report.add(
                    'warning',
                    'sector_non_element',
                    f'{group} holds {member["name"]}; sector groups hold P_* elements only',
                )
            sector_of[member['name']].append(group)

    elements = [n for n in names_by_class['CK3dObject'] if n.startswith('P_')]
    variant_groups_by_kind: dict[str, list[str]] = defaultdict(list)
    for group in groups:
        for kind in ELEMENT_KINDS:
            if re.fullmatch(re.escape(kind) + r'_Edit_[0-9a-f]+', group):
                variant_groups_by_kind[kind].append(group)
                break
    for name in elements:
        kind = element_kind(name)
        if kind is None:
            report.add('warning', 'unknown_element', f'{name} is no element kind the game knows')
            continue
        if name not in members(kind):
            variants = [g for g in variant_groups_by_kind.get(kind, []) if name in members(g)]
            if variants:
                report.add(
                    'info',
                    'element_runtime_variant',
                    f'{name} is in runtime dynamics variant group {", ".join(variants)} '
                    f'instead of {kind}',
                )
            else:
                report.add(
                    'warning',
                    'element_not_in_kind',
                    f'{name} is not in {kind}, so the game does not make it',
                )
        if len(sector_of.get(name, [])) != 1:
            report.add(
                'warning',
                'element_sector',
                f'{name} must be in one Sector_NN group, is in '
                f'{", ".join(sector_of.get(name, [])) or "none"}',
            )
    for kind in sorted(ELEMENT_KINDS):
        for group in (kind, *sorted(variant_groups_by_kind.get(kind, []))):
            for member in members(group):
                if element_kind(member) != kind:
                    report.add('warning', 'element_group_member', f'{group} holds {member}')
    missing_kinds = sorted(set(ELEMENT_KINDS) - groups.keys())
    if missing_kinds:
        report.add(
            'info',
            'missing_element_groups',
            f'{len(missing_kinds)} element groups are missing (one load-time error each, '
            f'as in the original levels): {", ".join(missing_kinds)}',
        )

    # Floors, sounds, shadow
    if not members('Phys_Floors'):
        report.add('error', 'no_floors', 'Phys_Floors is missing or empty: the ball falls through')
    sounding = set()
    for group in SOUND_GROUPS:
        sounding.update(members(group))
    # The originals leave stoppers and hidden colliders silent on purpose.
    silent = [
        name
        for group in ('Phys_Floors', 'Phys_FloorRails')
        for name in members(group)
        if name not in sounding and visible(name)
    ]
    if silent:
        report.add(
            'info',
            'silent_floors',
            f'{len(silent)} visible floors or rails are in no Sound_*ID group, so the '
            f'ball makes no sound on them: {", ".join(silent)}',
        )
    missing_named = [g for g in NAMED_GROUPS if g not in groups]
    if missing_named:
        report.add(
            'info', 'missing_groups', f'no {", ".join(missing_named)} (one load-time error each)'
        )

    # Shadow-group objects must own their CKMesh exclusively: TT Simple Shadow
    # and TT RealShadowMapping mutate the CKMesh directly (adding the shadow
    # channel and rewriting planar XZ UVs on every vertex), so any other entity
    # sharing that mesh (even if initially hidden) risks ghost ball shadows.
    shadow_ids = member_ids('Shadow')
    if shadow_ids:
        entities_by_mesh: dict[int, list[tuple[int, str]]] = defaultdict(list)
        for oid, (name, fields) in entities_by_id.items():
            mesh_id = fields.get('current_mesh')
            if mesh_id:
                entities_by_mesh[mesh_id].append((oid, name))
        shared_shadow = [
            sorted(name for _, name in peers)
            for peers in entities_by_mesh.values()
            if len(peers) > 1 and any(oid in shadow_ids for oid, _ in peers)
        ]
        if shared_shadow:
            summary = '; '.join(', '.join(names) for names in sorted(shared_shadow)[:5])
            report.add(
                'warning',
                'shared_shadow_mesh',
                f'{len(shared_shadow)} Shadow mesh(es) are shared across multiple objects, '
                f'causing the ball shadow to bleed onto every instance: {summary}',
            )

    # The fall zone
    if 'DepthTestCubes' not in groups:
        report.add(
            'error',
            'no_depth_test_cubes',
            'no DepthTestCubes group: the depth test reports an error every frame',
        )
    elif not members('DepthTestCubes'):
        report.add(
            'warning',
            'empty_depth_test_cubes',
            'DepthTestCubes is empty: a ball off the track falls forever',
        )
    for name in members('DepthTestCubes'):
        if visible(name):
            report.add(
                'warning',
                'visible_depth_test_cube',
                f'{name} is visible; the original fall zones are hidden',
            )
        mesh_id = entities.get(name, {}).get('current_mesh')
        if name in entities and (not mesh_id or mesh_vertices.get(mesh_id, 0) < 3):
            report.add(
                'warning',
                'empty_depth_test_cube_mesh',
                f'{name} has no valid geometry; the fall zone will not catch the ball',
            )

    # Visible mesh normal quality + Shadow vertical overlap / AABB bleed checks
    if names_by_class.get('CKMesh'):
        phys_floor_ids = member_ids('Phys_Floors')
        visible_meshes = {
            fields['current_mesh']
            for _oid, (_name, fields) in entities_by_id.items()
            if fields_visible(fields) and fields.get('current_mesh')
        }
        floor_meshes = {
            fields['current_mesh']
            for oid, (_name, fields) in entities_by_id.items()
            if oid in phys_floor_ids and fields_visible(fields) and fields.get('current_mesh')
        }
        exported_meshes = nmo.data('object', 'export', '--class', 'CKMesh', str(level))['objects']
        _check_meshes(exported_meshes, visible_meshes, floor_meshes, report)
        if shadow_ids:
            meshes_by_id = {m['id']: m for m in exported_meshes}
            shadow_entities = [
                (name, fields)
                for oid, (name, fields) in entities_by_id.items()
                if oid in shadow_ids and fields_visible(fields)
            ]
            _check_shadow_geometry(shadow_entities, meshes_by_id, report)

    # The sky
    if 'SkyLayer' not in names_by_class['CK3dObject']:
        report.add('warning', 'no_sky_layer', 'no SkyLayer object; every original level has one')
    elif visible('SkyLayer'):
        report.add(
            'warning',
            'visible_sky_layer',
            'SkyLayer is visible; original levels save it hidden so the Clouds option controls it',
        )
    return report
