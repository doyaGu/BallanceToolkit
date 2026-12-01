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

from ..core.nmo import Nmo, matrix_of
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
_VEC3_RE = re.compile(r'-?[\d.]+(?:e-?\d+)?', re.IGNORECASE)


class Report:
    def __init__(self) -> None:
        self.items: list[dict] = []

    def add(self, severity: str, code: str, message: str) -> None:
        self.items.append({'severity': severity, 'code': code, 'message': message})

    def count(self, severity: str) -> int:
        return sum(1 for item in self.items if item['severity'] == severity)


def numbered(names: list[str], prefix: str) -> list[int] | None:
    """The numbers of names prefix_NN, or None when one does not follow it."""
    numbers = []
    for name in names:
        match = re.fullmatch(re.escape(prefix) + r'_(\d+)', name)
        if match is None:
            return None
        numbers.append(int(match.group(1)))
    return sorted(numbers)


def position(matrix: str) -> tuple[float, float, float]:
    row = matrix.strip('()').split(';')[3].split(',')
    return float(row[0]), float(row[1]), float(row[2])


def _is_identity_matrix(matrix_text: str) -> bool:
    values = matrix_of(matrix_text)
    return len(values) == 16 and all(
        abs(a - b) <= 1e-5 for a, b in zip(values, _IDENTITY_MATRIX)
    )


def _parse_vec3(text: str) -> tuple[float, float, float]:
    nums = [float(x) for x in _VEC3_RE.findall(text or '')]
    return (nums[0], nums[1], nums[2]) if len(nums) >= 3 else (0.0, 0.0, 0.0)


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
        for v in verts:
            vfields = {vf['name']: vf.get('value', '') for vf in v.get('fields', [])}
            positions.append(_parse_vec3(vfields.get('position', '')))
            n = _parse_vec3(vfields.get('normal', ''))
            normals.append(n)
            length = math.sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2])
            if length <= 1e-6:
                has_zero_normal = True
            elif abs(length - 1.0) > 0.05:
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
                if n[0] * n[0] + n[1] * n[1] + n[2] * n[2] <= 1e-6 and len(fns) > 1:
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
            f'{len(non_unit)} visible mesh(es) have non-unit vertex normals: '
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


def check(level: Path, nmo: Nmo) -> Report:
    report = Report()
    version_info = nmo.data('convert', 'version', str(level))
    file_version = version_info.get('file_version', 0)
    if file_version > 8:
        report.add(
            'error',
            'unsupported_file_version',
            f'file version is {file_version}, above Virtools 2.1 limit (8); '
            'original Ballance refuses to load it',
        )

    objects = nmo.data('object', 'list', str(level))['objects']
    names_by_class = defaultdict(list)
    for obj in objects:
        names_by_class[obj['class_name']].append(obj['name'])

    groups: dict[str, list[dict]] = {}
    for group in nmo.data('group', 'list', str(level))['groups']:
        if group['name'] in groups:
            report.add('error', 'duplicate_group', f'two groups are named {group["name"]}')
        groups[group['name']] = nmo.data('group', 'show', '--id', str(group['id']), str(level))[
            'members'
        ]

    entities = {}
    for obj in nmo.data('object', 'export', '--class', 'CK3dObject', str(level))['objects']:
        fields = {f['name']: f.get('value') for f in obj['fields']}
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

    def visible(name: str) -> bool:
        # The CKObject flag decides (CKObject::IsVisible; libnmo shows its bit
        # as CK_OBJECT_INTERFACEOBJ), whatever the moveable flag says.
        return 'CK_OBJECT_INTERFACEOBJ' in str(entities.get(name, {}).get('visibility_flags', ''))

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
    for name, fields in entities.items():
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
    elif worldaligned_identity:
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
        for tex in nmo.data('object', 'export', '--class', 'CKTexture', str(level))['objects']:
            tfields = {f['name']: f.get('value') for f in tex['fields']}
            if tfields.get('has_desired_video_format') and not tfields.get('has_transparent_color'):
                bad_textures.append(tex['name'])
        if bad_textures:
            report.add(
                'error',
                'texture_missing_transparent_color',
                f'{len(bad_textures)} texture(s) omit transparent_color before '
                'desired_video_format in OLDTEXONLY, which Virtools 2.1 misreads: '
                f'{", ".join(sorted(bad_textures)[:10])}',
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
    for n in range(1, len(checkpoints) + 1):
        pc, pr = f'PC_TwoFlames_{n:02d}', f'PR_Resetpoint_{n + 1:02d}'
        if pc in entities and pr in entities:
            (cx, cy, cz), (rx, ry, rz) = (
                position(entities[pc]['world_matrix']),
                position(entities[pr]['world_matrix']),
            )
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
    sector_of = defaultdict(list)
    for group, held in groups.items():
        match = re.fullmatch(r'Sector_(\d+)', group)
        if match is None:
            continue
        number = int(match.group(1))
        if sectors and number > sectors:
            report.add(
                'warning', 'sector_out_of_range', f'{group} is past the last sector ({sectors})'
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
    # channel and rewriting planar XZ UVs on every vertex), so any other visible
    # object sharing that mesh receives ghost ball shadows.
    shadow_members = set(members('Shadow'))
    if shadow_members:
        visible_by_mesh: dict[int, list[str]] = defaultdict(list)
        for name, fields in entities.items():
            mesh_id = fields.get('current_mesh')
            if mesh_id and visible(name):
                visible_by_mesh[mesh_id].append(name)
        shared_shadow = [
            sorted(names)
            for names in visible_by_mesh.values()
            if len(names) > 1 and any(n in shadow_members for n in names)
        ]
        if shared_shadow:
            summary = '; '.join(', '.join(names) for names in sorted(shared_shadow)[:5])
            report.add(
                'warning',
                'shared_shadow_mesh',
                f'{len(shared_shadow)} Shadow mesh(es) are shared across multiple visible objects, '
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

    # Visible mesh normal quality
    if names_by_class.get('CKMesh'):
        phys_floors = set(members('Phys_Floors'))
        visible_meshes = {
            fields['current_mesh']
            for name, fields in entities.items()
            if visible(name) and fields.get('current_mesh')
        }
        floor_meshes = {
            fields['current_mesh']
            for name, fields in entities.items()
            if name in phys_floors and visible(name) and fields.get('current_mesh')
        }
        exported_meshes = nmo.data('object', 'export', '--class', 'CKMesh', str(level))['objects']
        _check_meshes(exported_meshes, visible_meshes, floor_meshes, report)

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
