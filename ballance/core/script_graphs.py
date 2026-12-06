"""ID-independent Virtools CKBehavior graph and CKDataArray codecs and rebinding.

Provides the pure-JSON round-trip layer shared by `ballance unpack` and
`ballance pack` without any binary `.nmo` sidecars:

- Semantic object anchors (`class` + `name` + `occurrence`, or `CKMesh` via
  `of_entity`) that rebind cleanly when numeric IDs are reassigned on repack.
- Human-readable, bit-exact parameter value codecs covering all five Virtools
  `CK_PARAMETER_MODE` storage lanes (buffer, object, manager, subchunk, none).
- Two-pass `nmo patch apply` v2 plan compiler for arbitrary `CKBehavior`
  hierarchies (including nested sub-graphs, unknown/custom BB GUIDs,
  `CKParameterOperation` chains, `CKBehaviorLink` delays, exported graph
  parameters, output destinations, and optional editor layouts).
- Rebinding table filler for `CKDataArray` objects via `nmo data fill`.
"""

from __future__ import annotations

import collections
import json
import math
import shutil
import struct
import tempfile
from pathlib import Path
from typing import Any

from .nmo import Nmo, field_values

SCRIPT_GRAPHS_FILE = 'script_graphs.json'
DATA_ARRAYS_FILE = 'data_arrays.json'

# Standard Virtools parameter & manager GUIDs (uppercase braced canonical form).
GUID_NULL = '{00000000-00000000}'
GUID_NONE = '{1CB10760-419F50C5}'
GUID_BOOL = '{1AD52A8E-5E741920}'
GUID_INT = '{5A5716FD-44E276D7}'
GUID_FLOAT = '{47884C3F-432C2C20}'
GUID_TIME = '{54B4422B-730F0F4F}'
GUID_ANGLE = '{11262CF5-30B0233A}'
GUID_PERCENTAGE = '{F3C84B4E-0FFACC34}'
GUID_STRING = '{6BD010E2-115617EA}'
GUID_2DVECTOR = '{4EFCB34A-6079E42F}'
GUID_VECTOR = '{48824EAE-2FE47960}'
GUID_VECTOR4 = '{4E4D4F08-00800003}'
GUID_QUATERNION = '{06C439EE-45B50FC2}'
GUID_COLOR = '{57D42FEE-7CBB3B91}'
GUID_RECT = '{7AB20D20-693044A9}'
GUID_MATRIX = '{643F046E-65211B71}'
GUID_MESSAGE = '{03881E12-5BA34E2B}'
GUID_ATTRIBUTE = '{3EA34EE9-09FA5366}'
GUID_OBJECTARRAY = '{71DF7142-C437133A}'

MANAGER_GUID_MESSAGE = '{466A0FAC-00000000}'
MANAGER_GUID_ATTRIBUTE = '{3D242466-00000000}'

_FLOAT_SCALAR_GUIDS = frozenset({GUID_FLOAT, GUID_TIME, GUID_ANGLE, GUID_PERCENTAGE})
_VEC4_GUIDS = frozenset({GUID_VECTOR4, GUID_QUATERNION, GUID_COLOR, GUID_RECT})

_PACK_U32 = struct.Struct('<I')
_PACK_I32 = struct.Struct('<i')
_PACK_F32 = struct.Struct('<f')
_PACK_F32_2 = struct.Struct('<2f')
_PACK_F32_3 = struct.Struct('<3f')
_PACK_F32_4 = struct.Struct('<4f')
_PACK_F32_16 = struct.Struct('<16f')


def normalize_guid(value: str | None) -> str:
    """Return canonical uppercase `{XXXXXXXX-XXXXXXXX}` GUID text."""
    text = str(value or '').strip().upper()
    if not text:
        return GUID_NULL
    if not text.startswith('{'):
        text = '{' + text
    if not text.endswith('}'):
        text = text + '}'
    return text


def is_null_guid(value: str | None) -> bool:
    return normalize_guid(value) == GUID_NULL


def clean_f32_bytes(raw_bytes: bytes) -> float | None:
    """Decode one IEEE-754 float32 into a short, round-trip-exact JSON float (or None if non-finite).

    Normalizes `-0.0` to `0.0` for clean JSON serialization.
    """
    (val,) = _PACK_F32.unpack(raw_bytes)
    if not math.isfinite(val):
        return None
    if val == 0.0:
        return 0.0
    for digits in (3, 4, 5, 6):
        cand = round(val, digits)
        if _PACK_F32.pack(cand) == raw_bytes:
            return 0.0 if cand == 0.0 else float(cand)
    cand = float(f'{val:.9g}')
    if _PACK_F32.pack(cand) == raw_bytes:
        return 0.0 if cand == 0.0 else cand
    return float(val)


def clean_f32(value: float) -> float:
    """Format a Python float to the shortest float32-exact finite JSON float."""
    if not math.isfinite(value):
        return float(value)
    cleaned = clean_f32_bytes(_PACK_F32.pack(float(value)))
    return float(value) if cleaned is None else cleaned


def _decode_f32_seq(raw_bytes: bytes, count: int) -> list[float] | None:
    if len(raw_bytes) != 4 * count:
        return None
    out: list[float] = []
    for i in range(count):
        val = clean_f32_bytes(raw_bytes[4 * i : 4 * (i + 1)])
        if val is None:
            return None
        out.append(val)
    return out


class ObjectAnchorTable:
    """Maps numeric object IDs from a source `.nmo` to stable semantic anchors.

    `alias_by_id` optionally collapses deduplicated/merged source IDs (e.g.
    identical `CKMaterial`s or duplicate `CKGroup`s merged into one manifest
    entry) onto their surviving canonical ID so anchors never emit a dangling
    `occurrence` index.
    """

    def __init__(
        self,
        obj_list: list[dict[str, Any]],
        entity_by_mesh_id: dict[int, int] | None = None,
        alias_by_id: dict[int, int] | None = None,
    ) -> None:
        self._alias_by_id = dict(alias_by_id or {})
        self._anchor_by_id: dict[int, dict[str, Any]] = {}
        self._file_index_to_id: dict[int, int] = {}
        counts: collections.Counter[tuple[str, str]] = collections.Counter()
        for file_idx, obj in enumerate(obj_list):
            oid = int(obj['id'])
            self._file_index_to_id[file_idx] = oid
            if oid in self._alias_by_id and self._alias_by_id[oid] != oid:
                continue
            cls_name = str(obj.get('class_name') or '')
            name = str(obj.get('name') or '')
            occ = counts[(cls_name, name)]
            counts[(cls_name, name)] = occ + 1
            anchor: dict[str, Any] = {'class': cls_name, 'name': name}
            if occ > 0:
                anchor['occurrence'] = occ
            self._anchor_by_id[oid] = anchor
        self._entity_by_mesh_id = dict(entity_by_mesh_id or {})

    def runtime_id_for_file_index(self, file_index: int) -> int:
        if file_index == 0xFFFFFFFF:
            return 0
        return self._file_index_to_id.get(file_index, 0)

    def anchor_for_id(self, obj_id: int) -> dict[str, Any] | None:
        if not obj_id:
            return None
        seen: set[int] = set()
        while obj_id in self._alias_by_id and self._alias_by_id[obj_id] != obj_id:
            if obj_id in seen:
                break
            seen.add(obj_id)
            obj_id = self._alias_by_id[obj_id]
        owner_eid = self._entity_by_mesh_id.get(obj_id)
        if owner_eid is not None:
            owner_anchor = self._anchor_by_id.get(owner_eid)
            if owner_anchor is not None:
                return {'class': 'CKMesh', 'of_entity': dict(owner_anchor)}
        base = self._anchor_by_id.get(obj_id)
        return dict(base) if base is not None else None


class AnchorIndex:
    """Resolves semantic anchors against objects in a freshly packed `.nmo`."""

    def __init__(
        self,
        obj_list: list[dict[str, Any]],
        mesh_by_entity_id: dict[int, int] | None = None,
    ) -> None:
        self._by_cls_name: dict[tuple[str, str], list[int]] = collections.defaultdict(list)
        for obj in obj_list:
            oid = int(obj['id'])
            cls_name = str(obj.get('class_name') or '')
            name = str(obj.get('name') or '')
            self._by_cls_name[(cls_name, name)].append(oid)
        self._mesh_by_entity_id = dict(mesh_by_entity_id or {})

    @classmethod
    def from_nmo(cls, path: Path, nmo: Nmo, *, need_meshes: bool = False) -> AnchorIndex:
        obj_list = nmo.data('object', 'list', str(path))['objects']
        mesh_by_entity_id: dict[int, int] = {}
        if need_meshes:
            for ent in nmo.objects(path, 'CK3dEntity'):
                ef = field_values(ent)
                mid = int(ef.get('current_mesh') or 0)
                if mid:
                    mesh_by_entity_id[int(ent['id'])] = mid
        return cls(obj_list, mesh_by_entity_id=mesh_by_entity_id)

    def resolve(self, anchor: dict[str, Any] | None) -> int:
        if anchor is None:
            return 0
        if not isinstance(anchor, dict):
            raise ValueError(f'object anchor must be a mapping or null, got {anchor!r}')
        if 'of_entity' in anchor:
            eid = self.resolve(anchor['of_entity'])
            mesh_id = self._mesh_by_entity_id.get(eid, 0)
            if not mesh_id:
                raise ValueError(f'entity {anchor["of_entity"]!r} (#{eid}) has no current_mesh')
            return mesh_id
        cls_name = str(anchor.get('class') or '')
        name = str(anchor.get('name') or '')
        occ = int(anchor.get('occurrence', 0))
        candidates = self._by_cls_name.get((cls_name, name), [])
        if occ < 0 or occ >= len(candidates):
            raise ValueError(
                f'cannot rebind anchor {anchor!r}: found {len(candidates)} '
                f'object(s) matching ({cls_name!r}, {name!r})'
            )
        return candidates[occ]


def decode_param_value(
    type_guid: str,
    mode: str,
    *,
    has_state: bool,
    buffer_hex: str,
    object_ref: int,
    manager_guid: str,
    manager_value: int,
    message_name: str | None = None,
    attribute_name: str | None = None,
    subchunk_hex: str | None = None,
    object_array_ids: list[int] | None = None,
    anchors: ObjectAnchorTable,
    graph_sym_by_id: dict[int, str],
) -> dict[str, Any]:
    """Encode a parameter's stored value into human-readable, bit-exact JSON fields."""
    if not has_state or mode == 'CKPARAM_MODE_NONE':
        return {}

    tguid = normalize_guid(type_guid)

    if mode == 'CKPARAM_MODE_OBJECT':
        if not object_ref:
            return {'object': None}
        if object_ref in graph_sym_by_id:
            return {'graph_ref': graph_sym_by_id[object_ref]}
        anchor = anchors.anchor_for_id(object_ref)
        if anchor is None:
            raise ValueError(f'parameter object reference #{object_ref} not found in object table')
        return {'object': anchor}

    if mode == 'CKPARAM_MODE_MANAGER':
        mguid = normalize_guid(manager_guid)
        if mguid == MANAGER_GUID_MESSAGE and message_name is not None:
            return {'message': message_name}
        entry: dict[str, Any] = {'guid': mguid, 'value': int(manager_value)}
        if mguid == MANAGER_GUID_ATTRIBUTE and attribute_name:
            entry['name'] = attribute_name
        return {'manager': entry}

    if mode == 'CKPARAM_MODE_SUBCHUNK':
        if tguid == GUID_OBJECTARRAY and object_array_ids is not None:
            items: list[dict[str, Any] | None] = []
            for oid in object_array_ids:
                if not oid:
                    items.append(None)
                elif oid in graph_sym_by_id:
                    items.append({'graph_ref': graph_sym_by_id[oid]})
                else:
                    anchor = anchors.anchor_for_id(oid)
                    if anchor is None:
                        raise ValueError(f'OBJECTARRAY element #{oid} not found in object table')
                    items.append(anchor)
            return {'object_array': items}
        if subchunk_hex:
            return {'subchunk_hex': subchunk_hex.lower()}
        return {}

    if mode == 'CKPARAM_MODE_BUFFER':
        raw = bytes.fromhex(buffer_hex) if buffer_hex else b''
        if not raw:
            return {}
        if tguid == GUID_BOOL and len(raw) == 4:
            (uval,) = _PACK_U32.unpack(raw)
            if uval in (0, 1):
                return {'bool': bool(uval)}
        elif tguid == GUID_INT and len(raw) == 4:
            (ival,) = _PACK_I32.unpack(raw)
            return {'int': int(ival)}
        elif tguid in _FLOAT_SCALAR_GUIDS and len(raw) == 4:
            fval = clean_f32_bytes(raw)
            if fval is not None:
                return {'float': fval}
        elif tguid == GUID_2DVECTOR:
            vec = _decode_f32_seq(raw, 2)
            if vec is not None:
                return {'vec2': vec}
        elif tguid == GUID_VECTOR:
            vec = _decode_f32_seq(raw, 3)
            if vec is not None:
                return {'vec3': vec}
        elif tguid in _VEC4_GUIDS:
            vec = _decode_f32_seq(raw, 4)
            if vec is not None:
                return {'vec4': vec}
        elif tguid == GUID_MATRIX:
            mat = _decode_f32_seq(raw, 16)
            if mat is not None:
                return {'matrix': mat}
        elif tguid == GUID_STRING:
            if raw.endswith(b'\x00') and b'\x00' not in raw[:-1]:
                try:
                    return {'string': raw[:-1].decode('utf-8')}
                except UnicodeDecodeError:
                    pass
        return {'hex': raw.hex()}

    return {}


def _ref_fields(prefix: str, target: tuple[int, str] | int) -> dict[str, Any]:
    if isinstance(target, int):
        return {f'{prefix}_id': target}
    op_idx, handle = target
    return {f'{prefix}_operation': op_idx + 1, f'{prefix}_handle': handle}


def _needs_mesh_lookup_in_anchor(anchor: Any) -> bool:
    if not isinstance(anchor, dict):
        return False
    if 'of_entity' in anchor:
        return True
    return False


def _script_graphs_need_meshes(graphs_doc: dict[str, Any]) -> bool:
    def _scan_param(p: dict[str, Any]) -> bool:
        if _needs_mesh_lookup_in_anchor(p.get('object')):
            return True
        for item in p.get('object_array') or ():
            if _needs_mesh_lookup_in_anchor(item):
                return True
        if 'inline_value' in p and isinstance(p['inline_value'], dict):
            if _scan_param(p['inline_value']):
                return True
        return False

    def _scan_node(node: dict[str, Any]) -> bool:
        if _needs_mesh_lookup_in_anchor(node.get('owner')):
            return True
        for key in ('local_parameters', 'out_parameters', 'in_parameters'):
            for p in node.get(key) or ():
                if isinstance(p, dict) and _scan_param(p):
                    return True
        tp = node.get('target_parameter')
        if isinstance(tp, dict) and _scan_param(tp):
            return True
        for sub in node.get('sub_behaviors') or ():
            if _scan_node(sub):
                return True
        for op in node.get('operations') or ():
            out = op.get('out')
            if isinstance(out, dict) and _scan_param(out):
                return True
        return False

    return any(_scan_node(s) for s in graphs_doc.get('scripts') or ())


def _check_schema_version(doc: dict[str, Any], filename: str) -> None:
    version = doc.get('schema_version', 1)
    if version != 1:
        raise ValueError(f'unsupported {filename} schema_version: {version!r} (expected 1)')


def _emit_bytes(ops: list[dict[str, Any]], param_ref: tuple[int, str], raw_hex: str) -> None:
    ops.append(
        {
            'op': 'set_parameter_bytes',
            **_ref_fields('parameter', param_ref),
            'hex': raw_hex,
            'resize': True,
        }
    )


def _pack_f32_seq(values: Any, packer: struct.Struct, count: int, field_name: str) -> str:
    if not isinstance(values, (list, tuple)) or len(values) != count:
        raise ValueError(f'parameter {field_name!r} expects a list of {count} finite numbers')
    floats = [float(x) for x in values]
    if not all(math.isfinite(x) for x in floats):
        raise ValueError(f'parameter {field_name!r} contains non-finite float value(s)')
    return packer.pack(*floats).hex()


_FLOAT_SEQ_PACKERS: tuple[tuple[str, struct.Struct, int], ...] = (
    ('vec2', _PACK_F32_2, 2),
    ('vec3', _PACK_F32_3, 3),
    ('vec4', _PACK_F32_4, 4),
    ('matrix', _PACK_F32_16, 16),
)


def _emit_param_value_op(
    ops: list[dict[str, Any]],
    param_ref: tuple[int, str],
    spec: dict[str, Any],
    anchor_index: AnchorIndex,
    sym_handles: dict[str, tuple[int, str]],
) -> None:
    if 'bool' in spec:
        _emit_bytes(ops, param_ref, _PACK_U32.pack(1 if spec['bool'] else 0).hex())
        return
    if 'int' in spec:
        _emit_bytes(ops, param_ref, _PACK_I32.pack(int(spec['int'])).hex())
        return
    if 'float' in spec:
        fval = float(spec['float'])
        if not math.isfinite(fval):
            raise ValueError(f"parameter 'float' must be finite, got {spec['float']!r}")
        _emit_bytes(ops, param_ref, _PACK_F32.pack(fval).hex())
        return
    for key, packer, count in _FLOAT_SEQ_PACKERS:
        if key in spec:
            _emit_bytes(ops, param_ref, _pack_f32_seq(spec[key], packer, count, key))
            return
    if 'string' in spec:
        _emit_bytes(ops, param_ref, (str(spec['string']).encode('utf-8') + b'\x00').hex())
        return
    if 'hex' in spec:
        raw_hex = str(spec['hex'] or '').strip()
        if raw_hex:
            _emit_bytes(ops, param_ref, raw_hex)
        return
    if 'graph_ref' in spec:
        target_sym = str(spec['graph_ref'])
        if target_sym not in sym_handles:
            raise ValueError(f'unresolved graph_ref {target_sym!r} in script_graphs.json')
        ops.append(
            {
                'op': 'set_parameter_object',
                **_ref_fields('parameter', param_ref),
                **_ref_fields('object', sym_handles[target_sym]),
            }
        )
        return
    if 'object' in spec:
        anchor = spec['object']
        if anchor is not None:
            target_id = anchor_index.resolve(anchor)
            if target_id:
                ops.append(
                    {
                        'op': 'set_parameter_object',
                        **_ref_fields('parameter', param_ref),
                        'object_id': target_id,
                    }
                )
        return
    if 'message' in spec:
        ops.append(
            {
                'op': 'set_parameter_value',
                **_ref_fields('parameter', param_ref),
                'value': str(spec['message']),
                'manager_entry': {'policy': 'create_missing', 'schema': 'message'},
            }
        )
        return
    if 'manager' in spec:
        mgr = spec['manager']
        mguid = normalize_guid(mgr.get('guid'))
        mval = int(mgr.get('value', 0))
        ops.append(
            {
                'op': 'set_parameter_value',
                **_ref_fields('parameter', param_ref),
                'value': f'manager{mguid} = {mval}',
            }
        )
        return
    if 'object_array' in spec:
        resolved_ids: list[str] = []
        for item in spec['object_array'] or ():
            if item is None:
                resolved_ids.append('0')
            elif isinstance(item, dict) and 'graph_ref' in item:
                raise ValueError(
                    f'object_array element with internal graph_ref {item["graph_ref"]!r} '
                    'cannot be encoded as a static numeric object ID before execution'
                )
            else:
                resolved_ids.append(str(anchor_index.resolve(item)))
        ops.append(
            {
                'op': 'set_parameter_value',
                **_ref_fields('parameter', param_ref),
                'value': ','.join(resolved_ids),
            }
        )
        return
    if 'subchunk_hex' in spec:
        sub_hex = str(spec['subchunk_hex'] or '').strip()
        if sub_hex:
            ops.append(
                {
                    'op': 'set_parameter_subchunk',
                    **_ref_fields('parameter', param_ref),
                    'hex': sub_hex,
                }
            )


def compile_script_graphs_plan(
    graphs_doc: dict[str, Any],
    anchor_index: AnchorIndex,
    nmo_in: Path,
    nmo_out: Path,
) -> dict[str, Any]:
    """Compile a `script_graphs.json` document into a v2 `nmo patch apply` plan."""
    _check_schema_version(graphs_doc, SCRIPT_GRAPHS_FILE)
    ops: list[dict[str, Any]] = []
    sym_handles: dict[str, tuple[int, str]] = {}
    all_nodes: list[tuple[dict[str, Any], tuple[int, str]]] = []
    created_operations: list[tuple[dict[str, Any], int, tuple[int, str]]] = []

    def _append(op: dict[str, Any]) -> int:
        ops.append(op)
        return len(ops) - 1

    def _emit_behavior_attrs(node_ref: tuple[int, str], node: dict[str, Any]) -> None:
        _append(
            {
                'op': 'set_attributes',
                **_ref_fields('target', node_ref),
                'kind': 'behavior',
                'flags': int(node.get('flags', 0)),
                'priority': int(node.get('priority', 0)),
                'compatible_class': int(node.get('compatible_class', 0)),
                'block_version': int(node.get('block_version', 0)),
                'runtime_flags': int(node.get('runtime_flags', 0)),
                'activity_flags': int(node.get('activity_flags', 0)),
                'has_activity': bool(node.get('has_activity', False)),
            }
        )

    def _emit_param(node_ref: tuple[int, str], param: dict[str, Any], default_kind: str) -> None:
        if 'ref' in param:
            ref_sym = str(param['ref'])
            if ref_sym not in sym_handles:
                raise ValueError(f'listed parameter ref {ref_sym!r} not yet created')
            _append(
                {
                    'op': 'list_parameter',
                    **_ref_fields('behavior', node_ref),
                    **_ref_fields('parameter', sym_handles[ref_sym]),
                }
            )
            return
        kind = str(param.get('kind') or default_kind)
        op: dict[str, Any] = {
            'op': 'add_parameter',
            **_ref_fields('owner', node_ref),
            'kind': kind,
            'name': str(param.get('name') or ''),
        }
        if kind != 'this':
            op['type_guid'] = normalize_guid(param.get('type_guid'))
        idx = _append(op)
        handle = (idx, 'parameter')
        sym = param.get('sym')
        if sym:
            sym_handles[str(sym)] = handle
        if kind in ('in', 'shared', 'target') and param.get('disabled'):
            _append(
                {
                    'op': 'set_attributes',
                    **_ref_fields('target', handle),
                    'kind': 'input',
                    'disabled': True,
                }
            )

    def _build_node(node: dict[str, Any], parent_ref: tuple[int, str] | int | None) -> None:
        kind = str(node.get('kind') or 'graph')
        name = str(node.get('name') or '')
        if kind == 'bb':
            assert parent_ref is not None
            op: dict[str, Any] = {
                'op': 'add_node',
                **_ref_fields('behavior', parent_ref),
                'guid': normalize_guid(node.get('block_guid')),
                'exact_structure': True,
            }
            if name:
                op['name'] = name
            idx = _append(op)
        else:
            op = {'op': 'add_graph'}
            if parent_ref is not None and parent_ref != 0:
                op.update(_ref_fields('behavior', parent_ref))
            if name:
                op['name'] = name
            idx = _append(op)

        node_ref = (idx, 'node')
        enclosing_graph_ref = parent_ref if (kind == 'bb' and isinstance(parent_ref, tuple)) else node_ref
        all_nodes.append((node, enclosing_graph_ref))
        if node.get('sym'):
            sym_handles[str(node['sym'])] = node_ref

        # Must run BEFORE add_parameter(kind='target') so CKBEHAVIOR_TARGETABLE is set.
        _emit_behavior_attrs(node_ref, node)

        for io_kind, key in (('input', 'inputs'), ('output', 'outputs')):
            for io_item in node.get(key) or ():
                io_name = str(io_item.get('name') or '') or ('In' if io_kind == 'input' else 'Out')
                io_idx = _append(
                    {
                        'op': 'add_io',
                        **_ref_fields('behavior', node_ref),
                        'kind': io_kind,
                        'name': io_name,
                    }
                )
                io_handle = (io_idx, 'io')
                if io_item.get('sym'):
                    sym_handles[str(io_item['sym'])] = io_handle
                if io_item.get('active'):
                    _append(
                        {
                            'op': 'set_attributes',
                            **_ref_fields('target', io_handle),
                            'kind': 'io',
                            'active': True,
                        }
                    )

        tp = node.get('target_parameter')
        if isinstance(tp, dict):
            _emit_param(node_ref, tp, 'target')

        if kind == 'bb':
            for p in node.get('in_parameters') or ():
                _emit_param(node_ref, p, 'shared' if p.get('shared') else 'in')
            for p in node.get('out_parameters') or ():
                _emit_param(node_ref, p, 'out')
            for p in node.get('local_parameters') or ():
                _emit_param(node_ref, p, 'local')
        else:
            for p in node.get('local_parameters') or ():
                _emit_param(node_ref, p, 'local')
            # Build child behaviors before graph in/out parameters so exported
            # child parameter refs (`{"ref": sym}`) already exist when listed.
            for sub in node.get('sub_behaviors') or ():
                _build_node(sub, node_ref)
            for p in node.get('in_parameters') or ():
                _emit_param(node_ref, p, 'shared' if p.get('shared') else 'in')
            for p in node.get('out_parameters') or ():
                _emit_param(node_ref, p, 'out')

    # Pass 1a: build all script / sub-graph / BB hierarchies and their IOs & parameters.
    for script in graphs_doc.get('scripts') or ():
        owner_anchor = script.get('owner')
        owner_id = anchor_index.resolve(owner_anchor) if owner_anchor is not None else 0
        _build_node(script, owner_id if owner_id else None)

    # Pass 1b: create all CKParameterOperation objects (after all nodes & params exist).
    for node, _ in all_nodes:
        node_ops = node.get('operations') or ()
        if not node_ops:
            continue
        parent_ref = sym_handles[str(node['sym'])]
        for op_spec in node_ops:
            add_op: dict[str, Any] = {
                'op': 'add_operation',
                **_ref_fields('parent', parent_ref),
                'operation_guid': normalize_guid(op_spec.get('operation_guid')),
            }
            out_spec = op_spec.get('out') or {}
            in1_spec = op_spec.get('in1') or {}
            in2_spec = op_spec.get('in2') or {}
            if out_spec.get('type_guid') and not is_null_guid(out_spec.get('type_guid')):
                add_op['result_type_guid'] = normalize_guid(out_spec['type_guid'])
            if in1_spec.get('type_guid') and not is_null_guid(in1_spec.get('type_guid')):
                add_op['in1_type_guid'] = normalize_guid(in1_spec['type_guid'])
            if in2_spec.get('type_guid') and not is_null_guid(in2_spec.get('type_guid')):
                add_op['in2_type_guid'] = normalize_guid(in2_spec['type_guid'])
            op_idx = _append(add_op)
            if op_spec.get('sym'):
                sym_handles[str(op_spec['sym'])] = (op_idx, 'operation')
            if in1_spec.get('sym'):
                sym_handles[str(in1_spec['sym'])] = (op_idx, 'in1')
            if in2_spec.get('sym'):
                sym_handles[str(in2_spec['sym'])] = (op_idx, 'in2')
            if out_spec.get('sym'):
                sym_handles[str(out_spec['sym'])] = (op_idx, 'out')
            for slot, slot_spec in (('in1', in1_spec), ('in2', in2_spec)):
                if slot_spec.get('disabled'):
                    _append(
                        {
                            'op': 'set_attributes',
                            **_ref_fields('target', (op_idx, slot)),
                            'kind': 'input',
                            'disabled': True,
                        }
                    )
            created_operations.append((op_spec, op_idx, parent_ref))

    def _wire_input_slot(
        owner_graph_ref: tuple[int, str],
        target_in_ref: tuple[int, str],
        slot_spec: dict[str, Any],
        label: str,
    ) -> None:
        src_sym = slot_spec.get('source')
        if src_sym:
            key = str(src_sym)
            if key not in sym_handles:
                raise ValueError(f'{label} references unknown source {src_sym!r}')
            _append(
                {
                    'op': 'connect_parameter',
                    **_ref_fields('source', sym_handles[key]),
                    **_ref_fields('target', target_in_ref),
                }
            )
            return
        inline = slot_spec.get('inline_value')
        if isinstance(inline, dict):
            tguid = normalize_guid(inline.get('type_guid') or slot_spec.get('type_guid'))
            src_idx = _append(
                {
                    'op': 'add_parameter',
                    **_ref_fields('owner', owner_graph_ref),
                    'kind': 'local',
                    'name': str(inline.get('name') or slot_spec.get('name') or ''),
                    'type_guid': tguid,
                }
            )
            src_handle = (src_idx, 'parameter')
            _emit_param_value_op(ops, src_handle, inline, anchor_index, sym_handles)
            _append(
                {
                    'op': 'connect_parameter',
                    **_ref_fields('source', src_handle),
                    **_ref_fields('target', target_in_ref),
                }
            )

    def _wire_destinations(
        src_handle: tuple[int, str],
        destinations: Any,
        label: str,
    ) -> None:
        for dst_sym in destinations or ():
            key = str(dst_sym)
            if key not in sym_handles:
                raise ValueError(f'{label} {dst_sym!r} not found')
            _append(
                {
                    'op': 'connect_parameter',
                    **_ref_fields('source', src_handle),
                    **_ref_fields('target', sym_handles[key]),
                }
            )

    # Pass 2a: wire operation inputs (in1/in2), behavior inputs, and target parameters.
    for op_spec, op_idx, graph_ref in created_operations:
        for slot in ('in1', 'in2'):
            _wire_input_slot(graph_ref, (op_idx, slot), op_spec.get(slot) or {}, f'operation {slot}')

    for node, graph_ref in all_nodes:
        tp = node.get('target_parameter')
        if isinstance(tp, dict) and tp.get('sym'):
            _wire_input_slot(graph_ref, sym_handles[str(tp['sym'])], tp, 'target_parameter')
        for pin in node.get('in_parameters') or ():
            if 'ref' in pin or not pin.get('sym'):
                continue
            _wire_input_slot(graph_ref, sym_handles[str(pin['sym'])], pin, 'in_parameter')

    # Pass 2b: populate values of local/setting/output parameters & operation outputs.
    for node, _ in all_nodes:
        for key in ('local_parameters', 'out_parameters'):
            for param in node.get(key) or ():
                if 'ref' in param or not param.get('sym') or param.get('kind') == 'this':
                    continue
                _emit_param_value_op(
                    ops, sym_handles[str(param['sym'])], param, anchor_index, sym_handles
                )
    for op_spec, op_idx, _ in created_operations:
        out_spec = op_spec.get('out') or {}
        if out_spec:
            _emit_param_value_op(ops, (op_idx, 'out'), out_spec, anchor_index, sym_handles)

    # Pass 2c: wire CKParameterOut -> destination parameters.
    for node, _ in all_nodes:
        for pout in node.get('out_parameters') or ():
            if 'ref' in pout or not pout.get('sym'):
                continue
            _wire_destinations(
                sym_handles[str(pout['sym'])], pout.get('destinations'), 'output destination'
            )
    for op_spec, op_idx, _ in created_operations:
        out_spec = op_spec.get('out') or {}
        _wire_destinations(
            (op_idx, 'out'), out_spec.get('destinations'), 'operation output destination'
        )

    # Pass 2d: create all CKBehaviorLink edges inside each graph.
    for node, _ in all_nodes:
        links = node.get('links') or ()
        if not links:
            continue
        parent_ref = sym_handles[str(node['sym'])]
        for link in links:
            from_sym = str(link['from'])
            to_sym = str(link['to'])
            if from_sym not in sym_handles or to_sym not in sym_handles:
                raise ValueError(f'behavior link references unknown IO ({from_sym!r} -> {to_sym!r})')
            link_op: dict[str, Any] = {
                'op': 'add_behavior_link',
                **_ref_fields('parent', parent_ref),
                **_ref_fields('from', sym_handles[from_sym]),
                **_ref_fields('to', sym_handles[to_sym]),
            }
            delay = int(link.get('delay', 0))
            if delay:
                link_op['activation_delay'] = delay
            link_idx = _append(link_op)
            if link.get('sym'):
                sym_handles[str(link['sym'])] = (link_idx, 'link')

    # Pass 2e: optional Virtools Dev editor interface layouts (when preserved).
    for node, _ in all_nodes:
        iface = node.get('interface')
        if isinstance(iface, dict) and iface.get('layouts_hex'):
            _append(
                {
                    'op': 'set_interface',
                    **_ref_fields('node', sym_handles[str(node['sym'])]),
                    'layouts': str(iface['layouts_hex']),
                    'labels': [int(x) for x in (iface.get('labels') or ())],
                }
            )

    return {
        'version': 2,
        'input': str(nmo_in),
        'output': str(nmo_out),
        'operations': ops,
    }


def apply_script_graphs(
    nmo_in: Path,
    nmo_out: Path,
    graphs_doc: dict[str, Any],
    nmo: Nmo,
) -> None:
    """Rebind and apply all `CKBehavior` graphs from `script_graphs.json` into `nmo_out`."""
    scripts = graphs_doc.get('scripts') or []
    if not scripts:
        if nmo_in.resolve() != nmo_out.resolve():
            shutil.copyfile(nmo_in, nmo_out)
        return

    need_meshes = _script_graphs_need_meshes(graphs_doc)
    anchor_index = AnchorIndex.from_nmo(nmo_in, nmo, need_meshes=need_meshes)
    plan_payload = compile_script_graphs_plan(graphs_doc, anchor_index, nmo_in, nmo_out)
    if not nmo.apply_edit_plan(nmo_in, nmo_out, plan_payload):
        with tempfile.TemporaryDirectory(prefix='.nmo-graphs-', dir=nmo_out.parent) as tmp:
            plan_path = Path(tmp) / 'script_graphs_plan.json'
            plan_path.write_text(json.dumps(plan_payload, indent=1), encoding='utf-8')
            nmo.run('patch', 'apply', str(plan_path))


def _data_arrays_need_meshes(arrays_doc: dict[str, Any]) -> bool:
    for arr in arrays_doc.get('arrays') or ():
        cols = arr.get('columns') or []
        for row in arr.get('rows') or ():
            for ci, val in enumerate(row):
                col_type = cols[ci].get('type') if ci < len(cols) else ''
                if col_type == 'object' and _needs_mesh_lookup_in_anchor(val):
                    return True
                if (
                    col_type == 'parameter'
                    and isinstance(val, dict)
                    and _needs_mesh_lookup_in_anchor(val.get('object'))
                ):
                    return True
    return False


def apply_data_arrays(
    nmo_in: Path,
    nmo_out: Path,
    arrays_doc: dict[str, Any],
    nmo: Nmo,
) -> None:
    """Rebind object anchors and populate all `CKDataArray` tables in `arrays_doc`."""
    _check_schema_version(arrays_doc, DATA_ARRAYS_FILE)
    arrays = [
        arr for arr in (arrays_doc.get('arrays') or []) if (arr.get('columns') or [])
    ]
    if not arrays:
        if nmo_in.resolve() != nmo_out.resolve():
            shutil.copyfile(nmo_in, nmo_out)
        return

    need_meshes = _data_arrays_need_meshes(arrays_doc)
    anchor_index = AnchorIndex.from_nmo(nmo_in, nmo, need_meshes=need_meshes)

    with tempfile.TemporaryDirectory(prefix='.nmo-data-', dir=nmo_out.parent) as tmp:
        tmp_dir = Path(tmp)
        current = nmo_in
        for idx, arr in enumerate(arrays):
            array_id = anchor_index.resolve(arr['target'])
            columns = arr.get('columns') or []
            filled_columns: list[dict[str, Any]] = []
            for col in columns:
                c_entry: dict[str, Any] = {
                    'name': str(col.get('name') or ''),
                    'type': str(col.get('type') or ''),
                }
                if c_entry['type'] == 'parameter' and col.get('parameter'):
                    c_entry['parameter'] = str(col['parameter'])
                filled_columns.append(c_entry)

            filled_rows: list[list[Any]] = []
            for row in arr.get('rows') or ():
                out_row: list[Any] = []
                for ci, val in enumerate(row):
                    col_type = columns[ci]['type'] if ci < len(columns) else ''
                    if col_type == 'object':
                        if val is None:
                            out_row.append('object:0')
                        elif isinstance(val, dict):
                            out_row.append(f'object:{anchor_index.resolve(val)}')
                        else:
                            out_row.append(str(val))
                    elif col_type == 'parameter':
                        if isinstance(val, dict) and 'object' in val:
                            anchor = val['object']
                            out_row.append(
                                '0' if anchor is None else str(anchor_index.resolve(anchor))
                            )
                        else:
                            out_row.append('' if val is None else str(val))
                    elif col_type == 'string':
                        out_row.append('' if val is None else str(val))
                    else:
                        out_row.append(0 if val is None else val)
                filled_rows.append(out_row)

            table_path = tmp_dir / f'table_{idx}.json'
            table_path.write_text(
                json.dumps({'columns': filled_columns, 'rows': filled_rows}),
                encoding='utf-8',
            )
            nxt = nmo_out if idx == len(arrays) - 1 else tmp_dir / f'step_{idx}.nmo'
            nmo.run(
                'data',
                'fill',
                '--id',
                str(array_id),
                '--table',
                str(table_path),
                str(current),
                '-o',
                str(nxt),
            )
            current = nxt
