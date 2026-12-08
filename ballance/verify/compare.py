"""Structural comparator for Virtools 2.1 (.nmo) Ballance level artifacts.

Extracts an ID-independent structural snapshot of two .nmo files using the nmo
CLI and compares:
  - Virtools binary header (file_version, ck_version, compression)
  - Groups and exact member multisets (stock PH, Phys_*, Shadow, Sector_NN, ...)
  - Start, finish, checkpoints, and resetpoints (names, transforms, visibility, meshes)
  - All CK3dObject entities (presence, visibility, 4x4 world transforms, shadow sharing)
  - Attached CKMesh geometry (triangle count, materials, local/world AABB, and
    winding-preserving canonical triangle-soup SHA-256) and CKMaterial definitions
  - Script/behavior attachments, sub-behavior graphs, parameter values, target
    entity bindings, and execution/parameter flows
"""

from __future__ import annotations

import hashlib
import json
import math
import re
import struct
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from ..core.nmo import (
    NativeMeshView,
    Nmo,
    field_values,
    matrix_of,
    parse_floats as _parse_floats,
)
from ..core.nmo_native import parse_bool_field
from ..core.script_graphs import ObjectAnchorTable
from ..extract.unpack_scripts import extract_data_array

_EXTRA_3D_ENTITY_CLASSES: frozenset[str] = frozenset(
    {'CK3dEntity', 'CKCamera', 'CKTargetCamera', 'CKLight', 'CKTargetLight'}
)
_EXTRA_SCRIPT_HOST_CLASSES: frozenset[str] = _EXTRA_3D_ENTITY_CLASSES | frozenset(
    {'CKBeObject', 'CKDataArray'}
)

_DUMP_HEADER_ID_RE = re.compile(r'\[#\d+\]')
_DUMP_NAMED_REF_RE = re.compile(r'#\d+(\s*\([^)]+\))')
_DUMP_NODE_PIN_RE = re.compile(r'#\d+\.')
_DUMP_FLOW_HDR_RE = re.compile(r'^(Execution Flow|Data Flow):\s*(.+?)#\d+\s*$')
_TREE_PREFIX_RE = re.compile(r'^[\s│├└─]+')
_LOCAL_VAL_RE = re.compile(r'^(local|pOut|pIn)\s+\d+:\s*(.+)$')

CHECKPOINT_GROUPS = ('PC_Checkpoints', 'PR_Resetpoints')
MARKER_GROUPS = ('PS_Levelstart', 'PE_Levelende')


@dataclass
class DiffItem:
    category: str
    subject: str
    message: str
    reference: Any = None
    candidate: Any = None

    def to_dict(self) -> dict[str, Any]:
        return {
            'category': self.category,
            'subject': self.subject,
            'message': self.message,
            'reference': self.reference,
            'candidate': self.candidate,
        }


@dataclass
class ComparisonReport:
    reference: str
    candidate: str
    diffs: list[DiffItem] = field(default_factory=list)
    reference_summary: dict[str, Any] = field(default_factory=dict)
    candidate_summary: dict[str, Any] = field(default_factory=dict)

    @property
    def equal(self) -> bool:
        return len(self.diffs) == 0

    def counts_by_category(self) -> dict[str, int]:
        counts: dict[str, int] = {}
        for d in self.diffs:
            counts[d.category] = counts.get(d.category, 0) + 1
        return counts

    def to_dict(self) -> dict[str, Any]:
        return {
            'equal': self.equal,
            'reference': self.reference,
            'candidate': self.candidate,
            'diff_count': len(self.diffs),
            'counts_by_category': self.counts_by_category(),
            'reference_summary': self.reference_summary,
            'candidate_summary': self.candidate_summary,
            'diffs': [d.to_dict() for d in self.diffs],
        }

    def format_report(self, max_diffs: int = 40) -> str:
        if self.equal:
            return f'MATCH: {self.reference} == {self.candidate} (0 structural diffs)'
        lines = [
            f'DIFF: {self.reference} != {self.candidate} '
            f'({len(self.diffs)} diff(s): {self.counts_by_category()})'
        ]
        for d in self.diffs[:max_diffs]:
            lines.append(f'  [{d.category}] {d.subject}: {d.message}')
        if len(self.diffs) > max_diffs:
            lines.append(f'  ... and {len(self.diffs) - max_diffs} more diff(s)')
        return '\n'.join(lines)


def read_nmo_header(path: Path) -> dict[str, Any]:
    """Read Virtools NMO binary file header."""
    with path.open('rb') as fh:
        head = fh.read(40)
    if len(head) < 40 or head[:8] != b'Nemo Fi\x00':
        raise ValueError(f'Invalid Virtools NMO header: {path}')
    crc, ck_ver, file_ver, file_ver2, write_mode, hdr1_pack, data_pack, data_unpack = (
        struct.unpack('<8I', head[8:40])
    )
    return {
        'crc': crc,
        'ck_version': ck_ver,
        'file_version': file_ver,
        'file_version2': file_ver2,
        'file_write_mode': write_mode,
        'compressed': write_mode != 0 and data_pack < data_unpack,
        'hdr1_pack_size': hdr1_pack,
        'data_pack_size': data_pack,
        'data_unpack_size': data_unpack,
    }


def _q(val: float, digits: int) -> float:
    r = round(val, digits)
    return 0.0 if r == 0.0 else r


def _parse_rgba(field_value: Any) -> list[float] | None:
    if not isinstance(field_value, list):
        return None
    by_name = {
        entry['name']: entry.get('value')
        for entry in field_value
        if isinstance(entry, dict) and 'name' in entry
    }
    rgba: list[float] = []
    for key in ('r', 'g', 'b', 'a'):
        val = by_name.get(key)
        if not isinstance(val, (int, float)) or not math.isfinite(float(val)):
            return None
        rgba.append(_q(float(val), 4))
    return rgba


_TRI_PACK = struct.Struct('<24d').pack


def _bbox(pts: list[tuple[float, float, float]]) -> list[float] | None:
    if not pts:
        return None
    p0 = pts[0]
    minx = maxx = p0[0]
    miny = maxy = p0[1]
    minz = maxz = p0[2]
    for x, y, z in pts[1:]:
        if x < minx:
            minx = x
        elif x > maxx:
            maxx = x
        if y < miny:
            miny = y
        elif y > maxy:
            maxy = y
        if z < minz:
            minz = z
        elif z > maxz:
            maxz = z
    return [
        _q(minx, 4),
        _q(maxx, 4),
        _q(miny, 4),
        _q(maxy, 4),
        _q(minz, 4),
        _q(maxz, 4),
    ]


def _world_bbox(
    local_pos: list[tuple[float, float, float]], world_matrix: list[float]
) -> list[float] | None:
    if not local_pos or len(world_matrix) != 16:
        return None
    m0, m1, m2, _, m4, m5, m6, _, m8, m9, m10, _, m12, m13, m14, _ = world_matrix
    px0, py0, pz0 = local_pos[0]
    minx = maxx = px0 * m0 + py0 * m4 + pz0 * m8 + m12
    miny = maxy = px0 * m1 + py0 * m5 + pz0 * m9 + m13
    minz = maxz = px0 * m2 + py0 * m6 + pz0 * m10 + m14
    for px, py, pz in local_pos[1:]:
        wx = px * m0 + py * m4 + pz * m8 + m12
        wy = px * m1 + py * m5 + pz * m9 + m13
        wz = px * m2 + py * m6 + pz * m10 + m14
        if wx < minx:
            minx = wx
        elif wx > maxx:
            maxx = wx
        if wy < miny:
            miny = wy
        elif wy > maxy:
            maxy = wy
        if wz < minz:
            minz = wz
        elif wz > maxz:
            maxz = wz
    return [
        _q(minx, 4),
        _q(maxx, 4),
        _q(miny, 4),
        _q(maxy, 4),
        _q(minz, 4),
        _q(maxz, 4),
    ]


def _unpack_mesh_for_signature(
    mesh: dict[str, Any] | NativeMeshView,
    obj_by_id: dict[int, tuple[str, str]],
) -> tuple[
    list[tuple[float, float, float]],
    list[tuple[float, float, float, float, float, float, float, float]],
    Any,
    Any,
    list[str],
    int,
    bool,
]:
    """Unpack local positions, quantized corners, indices, face materials, slots, vertex count, and zero_normals_stored."""
    local_pos: list[tuple[float, float, float]] = []
    corners: list[tuple[float, float, float, float, float, float, float, float]] = []
    mat_slot_names: list[str] = []

    if isinstance(mesh, NativeMeshView):
        for mid in mesh.material_ids or ():
            mat_slot_names.append(
                '(none)' if mid == 0 else obj_by_id.get(mid, (f'#unknown:{mid}', ''))[0]
            )
        for px, py, pz, nx, ny, nz, u, v in mesh.iter_vertices():
            local_pos.append((px, py, pz))
            corners.append(
                (
                    _q(px, 4),
                    _q(py, 4),
                    _q(pz, 4),
                    _q(nx, 3),
                    _q(ny, 3),
                    _q(nz, 3),
                    _q(u, 4),
                    _q(v, 4),
                )
            )
        return (
            local_pos,
            corners,
            mesh.unpack_indices(),
            mesh.face_materials or (),
            mat_slot_names,
            mesh.vertex_count,
            bool(mesh.zero_normals_stored),
        )

    fields = {f['name']: f for f in mesh.get('fields', [])}
    verts_raw = fields.get('vertices', {}).get('items') or []
    faces_raw = fields.get('faces', {}).get('items') or []
    indices = fields.get('face_vertex_indices', {}).get('items') or []
    mat_groups_raw = fields.get('material_groups', {}).get('items') or []

    for mg in mat_groups_raw:
        mfields = {f['name']: f.get('value') for f in mg.get('fields', [])}
        mid = int(mfields.get('material') or 0)
        mat_slot_names.append(
            '(none)' if mid == 0 else obj_by_id.get(mid, (f'#unknown:{mid}', ''))[0]
        )

    for v in verts_raw:
        vf = {f['name']: f.get('value', '') for f in v.get('fields', [])}
        pos = _parse_floats(str(vf.get('position', '')), 3) or (0.0, 0.0, 0.0)
        nrm = _parse_floats(str(vf.get('normal', '')), 3) or (0.0, 0.0, 0.0)
        uv = _parse_floats(str(vf.get('uv', '')), 2) or (0.0, 0.0)
        local_pos.append(pos)
        corners.append(
            (
                _q(pos[0], 4),
                _q(pos[1], 4),
                _q(pos[2], 4),
                _q(nrm[0], 3),
                _q(nrm[1], 3),
                _q(nrm[2], 3),
                _q(uv[0], 4),
                _q(uv[1], 4),
            )
        )

    face_mat_indices = [
        int({f['name']: f.get('value') for f in face.get('fields', [])}.get('material_group_idx') or 0)
        for face in faces_raw
    ]
    zero_normals_stored = parse_bool_field(fields.get('zero_normals_stored', {}).get('value'))
    return (
        local_pos,
        corners,
        indices,
        face_mat_indices,
        mat_slot_names,
        len(verts_raw),
        zero_normals_stored,
    )


def _local_mesh_signature(
    mesh: dict[str, Any] | NativeMeshView,
    obj_by_id: dict[int, tuple[str, str]],
) -> tuple[dict[str, Any], list[tuple[float, float, float]]]:
    (
        local_pos,
        corners,
        indices,
        face_mat_indices,
        mat_slot_names,
        vertex_count,
        zero_normals_stored,
    ) = _unpack_mesh_for_signature(mesh, obj_by_id)

    tri_count = len(indices) // 3
    used_materials: set[str] = set()
    canonical_tris: list[tuple[str, tuple[float, ...], tuple[float, ...], tuple[float, ...]]] = []
    n_verts = len(corners)
    n_face_mats = len(face_mat_indices)
    n_mat_slots = len(mat_slot_names)
    default_mat = mat_slot_names[0] if n_mat_slots else '(none)'
    for fi in range(tri_count):
        base = 3 * fi
        ia, ib, ic = indices[base], indices[base + 1], indices[base + 2]
        if ia >= n_verts or ib >= n_verts or ic >= n_verts or ia < 0 or ib < 0 or ic < 0:
            continue
        if fi < n_face_mats:
            mg_idx = face_mat_indices[fi]
            mat_name = mat_slot_names[mg_idx] if 0 <= mg_idx < n_mat_slots else '(none)'
        else:
            mat_name = default_mat
        used_materials.add(mat_name)
        ca, cb, cc = corners[ia], corners[ib], corners[ic]
        # Cyclic-only rotation preserves triangle winding order while normalizing vertex order.
        if ca <= cb and ca <= cc:
            canonical_tris.append((mat_name, ca, cb, cc))
        elif cb <= cc:
            canonical_tris.append((mat_name, cb, cc, ca))
        else:
            canonical_tris.append((mat_name, cc, ca, cb))

    canonical_tris.sort()
    hasher = hashlib.sha256()
    mat_bytes_cache: dict[str, bytes] = {}
    update = hasher.update
    pack = _TRI_PACK
    for mat_name, ca, cb, cc in canonical_tris:
        mb = mat_bytes_cache.get(mat_name)
        if mb is None:
            mb = mat_name.encode('utf-8') + b'\x00'
            mat_bytes_cache[mat_name] = mb
        update(mb)
        update(pack(*ca, *cb, *cc))

    local_sig = {
        'vertex_count': vertex_count,
        'triangle_count': len(canonical_tris),
        'materials': sorted(used_materials),
        'material_slots': mat_slot_names,
        'local_bbox': _bbox(local_pos),
        'triangle_soup_sha256': hasher.hexdigest(),
        'zero_normals_stored': zero_normals_stored,
    }
    return local_sig, local_pos


def _canonical_mesh_signature(
    mesh: dict[str, Any] | NativeMeshView,
    world_matrix: list[float],
    obj_by_id: dict[int, tuple[str, str]],
) -> dict[str, Any]:
    local_sig, local_pos = _local_mesh_signature(mesh, obj_by_id)
    out = dict(local_sig)
    out['world_bbox'] = _world_bbox(local_pos, world_matrix)
    return out


def _canonicalize_behavior_dump(dump_text: str) -> dict[str, Any]:
    """Normalize volatile numeric object IDs out of `nmo behavior dump --values --flows`."""
    section = 'tree'
    current_node = '<root>'
    tree_entries: list[str] = []
    execution_flow: list[str] = []
    data_flow: list[str] = []
    for raw_line in dump_text.splitlines():
        stripped = raw_line.strip()
        if not stripped:
            continue
        m_hdr = _DUMP_FLOW_HDR_RE.match(stripped)
        if m_hdr:
            section = m_hdr.group(1)
            continue
        canon = _DUMP_HEADER_ID_RE.sub('[#ID]', stripped)
        canon = _DUMP_NAMED_REF_RE.sub(r'#ID\1', canon)
        canon = _DUMP_NODE_PIN_RE.sub('#ID.', canon)
        if section == 'Execution Flow':
            execution_flow.append(canon)
        elif section == 'Data Flow':
            data_flow.append(canon)
        else:
            cleaned = _TREE_PREFIX_RE.sub('', canon).strip()
            if '[#ID]' in cleaned:
                current_node = cleaned
                tree_entries.append(f'node:{cleaned}')
            elif cleaned == 'Decoded Values:':
                continue
            else:
                m_val = _LOCAL_VAL_RE.match(cleaned)
                if m_val:
                    tree_entries.append(f'{current_node}|{m_val.group(1)}:{m_val.group(2)}')
                else:
                    tree_entries.append(f'{current_node}|{cleaned}')
    return {
        'tree': sorted(tree_entries),
        'execution_flow': sorted(execution_flow),
        'data_flow': sorted(data_flow),
    }


def snapshot_nmo(path: Path, nmo: Nmo) -> dict[str, Any]:
    """Capture a deterministic, ID-independent structural snapshot of an .nmo file."""
    path = Path(path).resolve()
    header = read_nmo_header(path)
    obj_list = nmo.data('object', 'list', str(path))['objects']
    obj_by_id: dict[int, tuple[str, str]] = {
        int(o['id']): (str(o.get('name') or ''), str(o.get('class_name') or '')) for o in obj_list
    }

    # Groups (single call via CKGroup export, resolved by object_ids)
    raw_groups = nmo.objects(path, 'CKGroup')
    groups: dict[str, list[dict[str, str]]] = {}
    shadow_member_ids: set[int] = set()
    for g in raw_groups:
        gfields = {f['name']: f for f in g.get('fields', [])}
        member_ids = [int(mid) for mid in (gfields.get('object_ids', {}).get('items') or [])]
        if g['name'] == 'Shadow':
            shadow_member_ids.update(member_ids)
        members = sorted(
            (
                {
                    'name': obj_by_id.get(mid, (f'#unknown:{mid}', 'Unknown'))[0],
                    'class_name': obj_by_id.get(mid, (f'#unknown:{mid}', 'Unknown'))[1],
                }
                for mid in member_ids
            ),
            key=lambda m: (m['name'], m['class_name']),
        )
        groups[str(g['name'])] = members

    # Materials (single call via CKMaterial export)
    raw_materials = nmo.objects(path, 'CKMaterial')
    materials: dict[str, dict[str, Any]] = {}
    for mat in raw_materials:
        mf = field_values(mat)
        tex_id = int(mf.get('texture_0') or 0)
        tex_name = obj_by_id.get(tex_id, (f'#unknown:{tex_id}', ''))[0] if tex_id else None
        materials[str(mat['name'])] = {
            'diffuse': _parse_rgba(mf.get('diffuse')),
            'ambient': _parse_rgba(mf.get('ambient')),
            'specular': _parse_rgba(mf.get('specular')),
            'emissive': _parse_rgba(mf.get('emissive')),
            'power': _q(float(mf.get('power') or 0.0), 4),
            'two_sided': int(mf.get('two_sided') or 0),
            'texture': tex_name,
        }

    # Meshes & 3D entities (in-process binary mesh views when available)
    mesh_views_fn = getattr(nmo, 'mesh_views', None)
    native_meshes = mesh_views_fn(path, include_materials=True) if callable(mesh_views_fn) else None
    if native_meshes is not None:
        meshes_by_id: dict[int, dict[str, Any] | NativeMeshView] = dict(native_meshes)
    else:
        raw_meshes = nmo.objects(path, 'CKMesh')
        meshes_by_id = {int(m['id']): m for m in raw_meshes}
    raw_entities = nmo.objects(path, 'CK3dObject')

    mesh_users: dict[int, list[tuple[int, str]]] = {}
    for ent in raw_entities:
        ef = field_values(ent)
        mid = int(ef.get('current_mesh') or 0)
        if mid:
            mesh_users.setdefault(mid, []).append((int(ent['id']), str(ent['name'])))
    shared_shadow_mesh_ids = {
        mid
        for mid, peers in mesh_users.items()
        if len(peers) > 1 and any(eid in shadow_member_ids for eid, _ in peers)
    }

    local_mesh_cache: dict[int, tuple[dict[str, Any], list[tuple[float, float, float]]]] = {}
    entities_by_name: dict[str, list[dict[str, Any]]] = {}
    script_attachments: list[list[str]] = []
    for ent in raw_entities:
        eid = int(ent['id'])
        ename = str(ent['name'])
        ef_map = {f['name']: f for f in ent.get('fields', [])}
        ef = field_values(ent)
        vis_raw = str(ef.get('visibility_flags', ''))
        visible = 'CK_OBJECT_INTERFACEOBJ' in vis_raw
        mat = matrix_of(str(ef.get('world_matrix', '')))
        mid = int(ef.get('current_mesh') or 0)
        mesh_obj = meshes_by_id.get(mid) if mid else None
        if mesh_obj is not None:
            cached_local = local_mesh_cache.get(mid)
            if cached_local is None:
                cached_local = _local_mesh_signature(mesh_obj, obj_by_id)
                local_mesh_cache[mid] = cached_local
            local_sig, local_pos = cached_local
            mesh_sig: dict[str, Any] | None = dict(local_sig)
            mesh_sig['world_bbox'] = _world_bbox(local_pos, mat)
        else:
            mesh_sig = None
        rec = {
            'name': ename,
            'visible': visible,
            'visibility_flags': vis_raw,
            'world_matrix': mat,
            'position': [mat[12], mat[13], mat[14]] if len(mat) == 16 else None,
            'mesh': mesh_sig,
            'shared_shadow_mesh': mid in shared_shadow_mesh_ids,
        }
        entities_by_name.setdefault(ename, []).append(rec)
        for sid in ef_map.get('scripts', {}).get('items') or []:
            sname = obj_by_id.get(int(sid), (f'#unknown:{sid}', ''))[0]
            script_attachments.append(['CK3dObject', ename, sname])

    for ename, recs in entities_by_name.items():
        recs.sort(
            key=lambda r: (
                r['visible'],
                tuple(round(v, 4) for v in r['world_matrix']),
                (r['mesh'] or {}).get('triangle_soup_sha256', ''),
            )
        )

    # Pure CKBeObject & other non-CK3dObject script hosts, extra 3D entities, and CKDataArrays
    extra_entities: dict[str, list[dict[str, Any]]] = {}
    data_arrays: dict[str, list[dict[str, Any]]] = {}
    extra_host_ids = [
        (int(o['id']), str(o['class_name']))
        for o in obj_list
        if o['class_name'] in _EXTRA_SCRIPT_HOST_CLASSES
    ]
    if extra_host_ids:
        anchors: ObjectAnchorTable | None = None
        if any(
            cls in ('CKTargetCamera', 'CKTargetLight', 'CKDataArray')
            for _, cls in extra_host_ids
        ):
            entity_by_mesh_id: dict[int, int] = {}
            for ent in raw_entities:
                mid = int(field_values(ent).get('current_mesh') or 0)
                if mid and mid not in entity_by_mesh_id:
                    entity_by_mesh_id[mid] = int(ent['id'])
            anchors = ObjectAnchorTable(obj_list, entity_by_mesh_id=entity_by_mesh_id)

        for oid, cls_name in extra_host_ids:
            obj = nmo.data('object', 'export', '--id', str(oid), str(path))['objects'][0]
            of_map = {f['name']: f for f in obj.get('fields', [])}
            of = field_values(obj)
            oname = str(obj.get('name') or '')
            for sid in of_map.get('scripts', {}).get('items') or []:
                sname = obj_by_id.get(int(sid), (f'#unknown:{sid}', ''))[0]
                script_attachments.append([cls_name, oname, sname])

            if cls_name in _EXTRA_3D_ENTITY_CLASSES:
                vis_raw = str(of.get('visibility_flags', ''))
                mat = matrix_of(str(of.get('world_matrix', '')))
                erec: dict[str, Any] = {
                    'class_name': cls_name,
                    'name': oname,
                    'visible': 'CK_OBJECT_INTERFACEOBJ' in vis_raw,
                    'world_matrix': mat,
                    'position': [mat[12], mat[13], mat[14]] if len(mat) == 16 else None,
                }
                if cls_name in ('CKCamera', 'CKTargetCamera'):
                    cam: dict[str, Any] = {
                        'fov': _q(float(of.get('fov') or 0.0), 4),
                        'near': _q(float(of.get('near_plane') or 0.0), 4),
                        'far': _q(float(of.get('far_plane') or 0.0), 4),
                    }
                    if cls_name == 'CKTargetCamera' and anchors is not None:
                        tgt_id = int(of.get('target') or 0)
                        cam['target'] = anchors.anchor_for_id(tgt_id) if tgt_id else None
                    erec['camera'] = cam
                elif cls_name in ('CKLight', 'CKTargetLight'):
                    ld_raw = of.get('light_data')
                    ld = (
                        {
                            e['name']: e.get('value')
                            for e in ld_raw
                            if isinstance(e, dict) and 'name' in e
                        }
                        if isinstance(ld_raw, list)
                        else {}
                    )
                    lgt: dict[str, Any] = {
                        'type': str(ld.get('type') or ''),
                        'diffuse': _parse_rgba(ld.get('diffuse')),
                        'range': _q(float(ld.get('range') or 0.0), 4),
                    }
                    if cls_name == 'CKTargetLight' and anchors is not None:
                        tgt_id = int(of.get('target') or 0)
                        lgt['target'] = anchors.anchor_for_id(tgt_id) if tgt_id else None
                    erec['light'] = lgt
                extra_entities.setdefault(f'{cls_name}:{oname}', []).append(erec)
            elif cls_name == 'CKDataArray' and anchors is not None:
                extracted = extract_data_array(path, obj, anchors, nmo)
                drec: dict[str, Any] = {
                    'name': oname,
                    'order': int(of.get('order') or 0),
                    'column_index': int(of.get('column_index') or 0),
                    'key_column': int(
                        of.get('key_column') if of.get('key_column') is not None else -1
                    ),
                    'columns': extracted['columns'] if extracted is not None else [],
                    'rows': extracted['rows'] if extracted is not None else [],
                }
                data_arrays.setdefault(oname, []).append(drec)

        for recs in extra_entities.values():
            recs.sort(
                key=lambda r: (
                    r['visible'],
                    tuple(round(v, 4) for v in r['world_matrix']),
                    json.dumps(r.get('camera'), sort_keys=True),
                    json.dumps(r.get('light'), sort_keys=True),
                )
            )
        for recs in data_arrays.values():
            recs.sort(key=lambda r: json.dumps(r, sort_keys=True))
    script_attachments.sort()

    # Behaviors & top-level scripts
    has_behaviors = any(o['class_name'] == 'CKBehavior' for o in obj_list)
    behavior_count = 0
    all_behavior_sigs: list[list[Any]] = []
    script_graphs: dict[str, list[dict[str, Any]]] = {}
    if has_behaviors:
        raw_behaviors = nmo.objects(path, 'CKBehavior')
        behavior_count = len(raw_behaviors)
        for beh in raw_behaviors:
            bf = field_values(beh)
            flags_str = str(bf.get('flags', ''))
            all_behavior_sigs.append(
                [
                    str(beh.get('name') or ''),
                    flags_str,
                    str(bf.get('block_guid', '')),
                    int(bf.get('block_version') or 0),
                ]
            )
            if 'CKBEHAVIOR_SCRIPT' in flags_str:
                sid = int(beh['id'])
                sname = str(beh.get('name') or '')
                graph_data = nmo.data('behavior', 'graph', '--id', str(sid), str(path))
                nodes = graph_data.get('graph', {}).get('nodes') or []
                beh_nodes = sorted(
                    [
                        [
                            str(n.get('name', '')),
                            str(n.get('behavior_type', '')),
                            str(n.get('bb_guid', '')),
                            int(n.get('bb_version') or 0),
                            str(n.get('bb_proto_name', '')),
                        ]
                        for n in nodes
                        if n.get('kind') == 'behavior'
                    ]
                )
                dump_text = nmo.run('behavior', 'dump', '--id', str(sid), '--values', '--flows', str(path))
                script_graphs.setdefault(sname, []).append(
                    {
                        'counts': graph_data.get('counts', {}),
                        'behavior_nodes': beh_nodes,
                        'dump': _canonicalize_behavior_dump(dump_text),
                    }
                )
        all_behavior_sigs.sort()
        for sname, items in script_graphs.items():
            items.sort(key=lambda it: json.dumps(it, sort_keys=True))

    def _marker_records(group_name: str) -> list[dict[str, Any]]:
        out: list[dict[str, Any]] = []
        for mem in groups.get(group_name, []):
            mname = mem['name']
            for ent in entities_by_name.get(mname, []):
                out.append(
                    {
                        'name': mname,
                        'visible': ent['visible'],
                        'world_matrix': ent['world_matrix'],
                        'position': ent['position'],
                        'mesh_sha256': (ent['mesh'] or {}).get('triangle_soup_sha256'),
                        'triangle_count': (ent['mesh'] or {}).get('triangle_count'),
                    }
                )
        return out

    markers = {
        g: _marker_records(g) for g in (*MARKER_GROUPS, *CHECKPOINT_GROUPS)
    }

    return {
        'header': {
            'file_version': header['file_version'],
            'ck_version': header['ck_version'],
            'compressed': header['compressed'],
        },
        'counts': {
            'objects': len(obj_list),
            'groups': len(groups),
            'entities': sum(len(v) for v in entities_by_name.values()),
            'materials': len(materials),
            'behaviors': behavior_count,
            'sectors': sum(1 for g in groups if g.startswith('Sector_')),
            'checkpoints': len(groups.get('PC_Checkpoints', [])),
            'resetpoints': len(groups.get('PR_Resetpoints', [])),
            'shared_shadow_meshes': len(shared_shadow_mesh_ids),
        },
        'groups': groups,
        'markers': markers,
        'entities': entities_by_name,
        'extra_entities': extra_entities,
        'data_arrays': data_arrays,
        'materials': materials,
        'scripts': {
            'behavior_count': behavior_count,
            'attachments': script_attachments,
            'all_behaviors': all_behavior_sigs,
            'graphs': script_graphs,
        },
    }


def _matrices_close(a: list[float], b: list[float], tol: float) -> tuple[bool, float]:
    if len(a) != 16 or len(b) != 16:
        return (a == b, float('inf') if a != b else 0.0)
    max_diff = max(abs(x - y) for x, y in zip(a, b))
    return (max_diff <= tol, max_diff)


def _bboxes_close(a: list[float] | None, b: list[float] | None, tol: float) -> bool:
    if a is None or b is None:
        return a == b
    if len(a) != len(b):
        return False
    return all(abs(x - y) <= tol for x, y in zip(a, b))


def compare_snapshots(
    ref: dict[str, Any],
    cand: dict[str, Any],
    *,
    reference_label: str = 'reference',
    candidate_label: str = 'candidate',
    transform_tol: float = 1e-4,
    bbox_tol: float = 1e-3,
    check_materials: bool = True,
    ignore_entities: set[str] | None = None,
) -> ComparisonReport:
    """Compare two snapshots produced by `snapshot_nmo`."""
    ignored = set(ignore_entities or ())
    report = ComparisonReport(
        reference=reference_label,
        candidate=candidate_label,
        reference_summary=dict(ref.get('counts', {})),
        candidate_summary=dict(cand.get('counts', {})),
    )

    # 1. Header
    for key in ('file_version', 'ck_version'):
        rv = ref['header'].get(key)
        cv = cand['header'].get(key)
        if rv != cv:
            report.diffs.append(
                DiffItem('header', key, f'{key} differs ({rv!r} vs {cv!r})', rv, cv)
            )

    # 2. Groups & exact member multisets
    ref_groups = ref['groups']
    cand_groups = cand['groups']
    all_group_names = sorted(set(ref_groups) | set(cand_groups))
    for gname in all_group_names:
        if gname not in ref_groups:
            report.diffs.append(
                DiffItem('group', gname, f'extra group in candidate ({len(cand_groups[gname])} members)', None, len(cand_groups[gname]))
            )
            continue
        if gname not in cand_groups:
            report.diffs.append(
                DiffItem('group', gname, f'missing group in candidate ({len(ref_groups[gname])} members)', len(ref_groups[gname]), None)
            )
            continue
        rm = [m for m in ref_groups[gname] if m['name'] not in ignored]
        cm = [m for m in cand_groups[gname] if m['name'] not in ignored]
        if rm != cm:
            rset = {(m['name'], m['class_name']) for m in rm}
            cset = {(m['name'], m['class_name']) for m in cm}
            missing = sorted(rset - cset)
            extra = sorted(cset - rset)
            report.diffs.append(
                DiffItem(
                    'group',
                    gname,
                    f'members differ (missing={missing[:5]}, extra={extra[:5]}, counts={len(rm)} vs {len(cm)})',
                    missing[:10],
                    extra[:10],
                )
            )

    # 3. Dedicated Start/Finish & Checkpoint/Resetpoint checks
    for gname, category in (
        ('PS_Levelstart', 'marker'),
        ('PE_Levelende', 'marker'),
        ('PC_Checkpoints', 'checkpoint'),
        ('PR_Resetpoints', 'checkpoint'),
    ):
        rmarks = ref['markers'].get(gname, [])
        cmarks = cand['markers'].get(gname, [])
        rnames = [m['name'] for m in rmarks]
        cnames = [m['name'] for m in cmarks]
        if rnames != cnames:
            report.diffs.append(
                DiffItem(
                    category,
                    gname,
                    f'marker list differs ({rnames} vs {cnames})',
                    rnames,
                    cnames,
                )
            )
            continue
        for rm_ent, cm_ent in zip(rmarks, cmarks):
            ok_mat, max_d = _matrices_close(rm_ent['world_matrix'], cm_ent['world_matrix'], transform_tol)
            if not ok_mat:
                report.diffs.append(
                    DiffItem(
                        category,
                        rm_ent['name'],
                        f'world transform differs (max_delta={max_d:.5f}, pos={rm_ent["position"]} vs {cm_ent["position"]})',
                        rm_ent['position'],
                        cm_ent['position'],
                    )
                )
            if rm_ent['visible'] != cm_ent['visible']:
                report.diffs.append(
                    DiffItem(
                        category,
                        rm_ent['name'],
                        f'visibility differs ({rm_ent["visible"]} vs {cm_ent["visible"]})',
                        rm_ent['visible'],
                        cm_ent['visible'],
                    )
                )
            if rm_ent['mesh_sha256'] != cm_ent['mesh_sha256']:
                report.diffs.append(
                    DiffItem(
                        category,
                        rm_ent['name'],
                        'marker mesh geometry differs',
                        rm_ent['mesh_sha256'],
                        cm_ent['mesh_sha256'],
                    )
                )

    # 4. Entities, transforms, visibility, and meshes
    ref_ents = ref['entities']
    cand_ents = cand['entities']
    all_ent_names = sorted((set(ref_ents) | set(cand_ents)) - ignored)
    for ename in all_ent_names:
        if ename not in ref_ents:
            report.diffs.append(
                DiffItem('entity', ename, f'extra entity in candidate (count={len(cand_ents[ename])})', 0, len(cand_ents[ename]))
            )
            continue
        if ename not in cand_ents:
            report.diffs.append(
                DiffItem('entity', ename, f'missing entity in candidate (count={len(ref_ents[ename])})', len(ref_ents[ename]), 0)
            )
            continue
        rlist = ref_ents[ename]
        clist = cand_ents[ename]
        if len(rlist) != len(clist):
            report.diffs.append(
                DiffItem('entity', ename, f'instance count differs ({len(rlist)} vs {len(clist)})', len(rlist), len(clist))
            )
            continue
        for idx, (re_ent, ce_ent) in enumerate(zip(rlist, clist)):
            subj = ename if len(rlist) == 1 else f'{ename}[{idx}]'
            if re_ent['visible'] != ce_ent['visible']:
                report.diffs.append(
                    DiffItem(
                        'visibility',
                        subj,
                        f'visibility differs ({re_ent["visible"]} vs {ce_ent["visible"]})',
                        re_ent['visibility_flags'],
                        ce_ent['visibility_flags'],
                    )
                )
            if re_ent['shared_shadow_mesh'] != ce_ent['shared_shadow_mesh']:
                report.diffs.append(
                    DiffItem(
                        'mesh',
                        subj,
                        f'shared_shadow_mesh differs ({re_ent["shared_shadow_mesh"]} vs {ce_ent["shared_shadow_mesh"]})',
                        re_ent['shared_shadow_mesh'],
                        ce_ent['shared_shadow_mesh'],
                    )
                )
            ok_mat, max_d = _matrices_close(re_ent['world_matrix'], ce_ent['world_matrix'], transform_tol)
            if not ok_mat:
                report.diffs.append(
                    DiffItem(
                        'transform',
                        subj,
                        f'world_matrix differs (max_delta={max_d:.5f}, pos={re_ent["position"]} vs {ce_ent["position"]})',
                        re_ent['position'],
                        ce_ent['position'],
                    )
                )
            rmesh = re_ent['mesh']
            cmesh = ce_ent['mesh']
            if (rmesh is None) != (cmesh is None):
                report.diffs.append(
                    DiffItem('mesh', subj, 'mesh attachment presence differs', rmesh is not None, cmesh is not None)
                )
            elif rmesh is not None and cmesh is not None:
                if rmesh['triangle_count'] != cmesh['triangle_count']:
                    report.diffs.append(
                        DiffItem(
                            'mesh',
                            subj,
                            f'triangle_count differs ({rmesh["triangle_count"]} vs {cmesh["triangle_count"]})',
                            rmesh['triangle_count'],
                            cmesh['triangle_count'],
                        )
                    )
                elif rmesh['materials'] != cmesh['materials']:
                    report.diffs.append(
                        DiffItem(
                            'mesh',
                            subj,
                            f'mesh materials differ ({rmesh["materials"]} vs {cmesh["materials"]})',
                            rmesh['materials'],
                            cmesh['materials'],
                        )
                    )
                elif rmesh['triangle_soup_sha256'] != cmesh['triangle_soup_sha256']:
                    report.diffs.append(
                        DiffItem(
                            'mesh',
                            subj,
                            f'canonical mesh triangle soup differs '
                            f'(local_bbox={rmesh["local_bbox"]} vs {cmesh["local_bbox"]})',
                            rmesh['triangle_soup_sha256'][:16],
                            cmesh['triangle_soup_sha256'][:16],
                        )
                    )
                elif bool(rmesh.get('zero_normals_stored')) != bool(cmesh.get('zero_normals_stored')):
                    report.diffs.append(
                        DiffItem(
                            'mesh',
                            subj,
                            f'zero_normals_stored differs ({rmesh.get("zero_normals_stored")} vs {cmesh.get("zero_normals_stored")})',
                            rmesh.get('zero_normals_stored'),
                            cmesh.get('zero_normals_stored'),
                        )
                    )
                elif not _bboxes_close(rmesh['world_bbox'], cmesh['world_bbox'], bbox_tol):
                    report.diffs.append(
                        DiffItem(
                            'mesh',
                            subj,
                            f'world_bbox differs ({rmesh["world_bbox"]} vs {cmesh["world_bbox"]})',
                            rmesh['world_bbox'],
                            cmesh['world_bbox'],
                        )
                    )

    # 5. Materials
    if check_materials:
        rmats = ref.get('materials', {})
        cmats = cand.get('materials', {})
        for mname in sorted(set(rmats) | set(cmats)):
            if mname not in rmats:
                report.diffs.append(DiffItem('material', mname, 'extra material in candidate', None, cmats[mname]))
            elif mname not in cmats:
                report.diffs.append(DiffItem('material', mname, 'missing material in candidate', rmats[mname], None))
            elif rmats[mname] != cmats[mname]:
                report.diffs.append(
                    DiffItem('material', mname, 'material parameters or texture differ', rmats[mname], cmats[mname])
                )

    # 6. Script & behavior bindings
    rscr = ref['scripts']
    cscr = cand['scripts']
    if rscr['behavior_count'] != cscr['behavior_count']:
        report.diffs.append(
            DiffItem(
                'script',
                'behavior_count',
                f'CKBehavior count differs ({rscr["behavior_count"]} vs {cscr["behavior_count"]})',
                rscr['behavior_count'],
                cscr['behavior_count'],
            )
        )
    if rscr['attachments'] != cscr['attachments']:
        report.diffs.append(
            DiffItem(
                'script',
                'attachments',
                f'script owner attachments differ ({rscr["attachments"]} vs {cscr["attachments"]})',
                rscr['attachments'],
                cscr['attachments'],
            )
        )
    if rscr['all_behaviors'] != cscr['all_behaviors']:
        report.diffs.append(
            DiffItem(
                'script',
                'behaviors',
                'CKBehavior signature list (name/flags/GUID/version) differs',
                len(rscr['all_behaviors']),
                len(cscr['all_behaviors']),
            )
        )
    rgraphs = rscr['graphs']
    cgraphs = cscr['graphs']
    for sname in sorted(set(rgraphs) | set(cgraphs)):
        if sname not in rgraphs:
            report.diffs.append(DiffItem('script', sname, 'extra script graph in candidate'))
        elif sname not in cgraphs:
            report.diffs.append(DiffItem('script', sname, 'missing script graph in candidate'))
        elif rgraphs[sname] != cgraphs[sname]:
            report.diffs.append(
                DiffItem(
                    'script',
                    sname,
                    'script graph nodes, target bindings, parameter values, or flows differ',
                    {'count': len(rgraphs[sname])},
                    {'count': len(cgraphs[sname])},
                )
            )

    # 7. Non-CK3dObject 3D entities (CK3dEntity, CKCamera/CKTargetCamera, CKLight/CKTargetLight)
    rextra = ref.get('extra_entities', {})
    cextra = cand.get('extra_entities', {})
    for key in sorted(set(rextra) | set(cextra)):
        if key not in rextra:
            report.diffs.append(
                DiffItem('entity', key, f'extra object in candidate (count={len(cextra[key])})', 0, len(cextra[key]))
            )
            continue
        if key not in cextra:
            report.diffs.append(
                DiffItem('entity', key, f'missing object in candidate (count={len(rextra[key])})', len(rextra[key]), 0)
            )
            continue
        rlist = rextra[key]
        clist = cextra[key]
        if len(rlist) != len(clist):
            report.diffs.append(
                DiffItem('entity', key, f'instance count differs ({len(rlist)} vs {len(clist)})', len(rlist), len(clist))
            )
            continue
        for idx, (re_obj, ce_obj) in enumerate(zip(rlist, clist)):
            subj = key if len(rlist) == 1 else f'{key}[{idx}]'
            if re_obj['visible'] != ce_obj['visible']:
                report.diffs.append(
                    DiffItem('visibility', subj, f'visibility differs ({re_obj["visible"]} vs {ce_obj["visible"]})', re_obj['visible'], ce_obj['visible'])
                )
            ok_mat, max_d = _matrices_close(re_obj['world_matrix'], ce_obj['world_matrix'], transform_tol)
            if not ok_mat:
                report.diffs.append(
                    DiffItem('transform', subj, f'world_matrix differs (max_delta={max_d:.5f})', re_obj['position'], ce_obj['position'])
                )
            if re_obj.get('camera') != ce_obj.get('camera'):
                report.diffs.append(
                    DiffItem('camera', subj, 'camera settings or target differ', re_obj.get('camera'), ce_obj.get('camera'))
                )
            if re_obj.get('light') != ce_obj.get('light'):
                report.diffs.append(
                    DiffItem('light', subj, 'light settings or target differ', re_obj.get('light'), ce_obj.get('light'))
                )

    # 8. CKDataArray tables
    rdata = ref.get('data_arrays', {})
    cdata = cand.get('data_arrays', {})
    for dname in sorted(set(rdata) | set(cdata)):
        if dname not in rdata:
            report.diffs.append(DiffItem('data_array', dname, 'extra CKDataArray in candidate', 0, len(cdata[dname])))
        elif dname not in cdata:
            report.diffs.append(DiffItem('data_array', dname, 'missing CKDataArray in candidate', len(rdata[dname]), 0))
        elif rdata[dname] != cdata[dname]:
            report.diffs.append(
                DiffItem('data_array', dname, 'CKDataArray metadata, columns, or rows differ', rdata[dname], cdata[dname])
            )

    return report


def compare_nmo(
    reference: Path,
    candidate: Path,
    nmo: Nmo,
    *,
    transform_tol: float = 1e-4,
    bbox_tol: float = 1e-3,
    check_materials: bool = True,
    ignore_entities: set[str] | None = None,
) -> ComparisonReport:
    """Snapshot and structurally compare two .nmo files."""
    ref_snap = snapshot_nmo(reference, nmo)
    cand_snap = snapshot_nmo(candidate, nmo)
    return compare_snapshots(
        ref_snap,
        cand_snap,
        reference_label=str(reference),
        candidate_label=str(candidate),
        transform_tol=transform_tol,
        bbox_tol=bbox_tol,
        check_materials=check_materials,
        ignore_entities=ignore_entities,
    )
