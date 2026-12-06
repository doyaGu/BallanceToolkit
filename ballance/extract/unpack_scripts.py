"""Extract Virtools `CKBehavior` graphs and `CKDataArray` tables into readable JSON.

Emits ID-independent `script_graphs.json` and `data_arrays.json` documents
using semantic object anchors (`ObjectAnchorTable`), paired with
`ballance.core.script_graphs` during `ballance pack`.
"""

from __future__ import annotations

import json
import re
import struct
import tempfile
from pathlib import Path
from typing import Any

from ..core.nmo import Nmo, field_values
from ..core.script_graphs import (
    GUID_OBJECTARRAY,
    GUID_STRING,
    MANAGER_GUID_ATTRIBUTE,
    MANAGER_GUID_MESSAGE,
    ObjectAnchorTable,
    clean_f32,
    decode_param_value,
    is_null_guid,
    normalize_guid,
)

CKBEHAVIOR_SCRIPT = 0x0002
CKBEHAVIOR_BUILDINGBLOCK = 0x8000
CKBEHAVIORIO_ACTIVE = 0x0100
NMO_CHUNK_OPTION_FILE = 0x0008
CK_PARAM_OBJARRAY_ID = 0x00000050
NMO_CID_OBJECTARRAY = 80
_PARAM_OBJ_ID_RE = re.compile(r'^#(\d+)\b')


def field_u32(field_dict: dict[str, Any] | None) -> int:
    """Decode an unsigned 32-bit integer from an exported field's `raw_hex` or `value`."""
    if not field_dict:
        return 0
    raw_hex = field_dict.get('raw_hex')
    if isinstance(raw_hex, str) and len(raw_hex) >= 8:
        try:
            return int.from_bytes(bytes.fromhex(raw_hex[:8]), 'little')
        except ValueError:
            pass
    val = field_dict.get('value')
    if isinstance(val, int) and not isinstance(val, bool):
        return val & 0xFFFFFFFF
    return 0


def _behavior_ref_ids(field_dict: dict[str, Any] | None) -> list[int]:
    if not field_dict:
        return []
    out: list[int] = []
    for item in field_dict.get('items') or ():
        if isinstance(item, int):
            if item:
                out.append(item)
        elif isinstance(item, dict):
            for sf in item.get('fields') or ():
                if sf.get('name') == 'ref':
                    val = int(sf.get('value') or 0)
                    if val:
                        out.append(val)
                    break
    return out


def _unquote_param_text(text: str) -> str | None:
    """Decode a quoted CLI parameter value (`"..."`), returning None if unquoted."""
    s = text.strip()
    if len(s) < 2 or s[0] != '"' or s[-1] != '"':
        return None
    try:
        parsed = json.loads(s)
        if isinstance(parsed, str):
            return parsed
    except ValueError:
        pass
    return s[1:-1]


def _parse_shown_object_id(param_info: dict[str, Any]) -> int:
    """Extract numeric object ID from `nmo parameter show --json` output."""
    if param_info.get('object_id') is not None:
        return int(param_info['object_id'] or 0)
    match = _PARAM_OBJ_ID_RE.match(str(param_info.get('value') or '').strip())
    return int(match.group(1)) if match else 0


def _extract_object_arrays(
    source: Path,
    pids: list[int],
    anchors: ObjectAnchorTable,
    nmo: Nmo,
) -> dict[int, list[int]]:
    """Decode `CKPGUID_OBJECTARRAY` subchunks into runtime object ID lists."""
    if not pids:
        return {}
    wanted = set(pids)
    chunks = nmo.data('chunk', 'list', str(source)).get('chunks') or []
    flat_idx_by_owner: dict[int, int] = {}
    for ch in chunks:
        if (
            int(ch.get('depth') or 0) == 1
            and int(ch.get('class_id') or 0) == NMO_CID_OBJECTARRAY
        ):
            owner_id = int(ch.get('owner_object_id') or 0)
            if owner_id in wanted and owner_id not in flat_idx_by_owner:
                flat_idx_by_owner[owner_id] = int(ch.get('index', ch.get('flat_index')))

    out: dict[int, list[int]] = {}
    for pid in pids:
        flat_idx = flat_idx_by_owner.get(pid)
        if flat_idx is None:
            out[pid] = []
            continue
        shown = nmo.data(
            'chunk',
            'show',
            '--index',
            str(flat_idx),
            '--hexdump',
            '--max-bytes',
            '1048576',
            str(source),
        )
        raw_hex = ''.join(str(shown.get('data_hex') or '').split())
        data = bytes.fromhex(raw_hex) if raw_hex else b''
        if len(data) < 12:
            out[pid] = []
            continue
        ident, _next_pos, count = struct.unpack_from('<3I', data, 0)
        if ident != CK_PARAM_OBJARRAY_ID or len(data) < 12 + 4 * count:
            continue
        options = int(shown.get('options') or 0)
        is_file_indexed = bool(options & NMO_CHUNK_OPTION_FILE)
        ids: list[int] = []
        for i in range(count):
            (raw_id,) = struct.unpack_from('<I', data, 12 + 4 * i)
            if is_file_indexed:
                ids.append(anchors.runtime_id_for_file_index(raw_id))
            else:
                ids.append(0 if raw_id == 0xFFFFFFFF else int(raw_id))
        out[pid] = ids
    return out


def _extract_lua_extras(
    source: Path,
    subchunk_pids: list[int],
    attribute_pids: list[int],
    interface_bids: list[int],
    nmo: Nmo,
) -> tuple[dict[int, str], dict[int, str], dict[int, dict[str, Any]]]:
    """Fetch raw subchunks, attribute names, and editor layouts via a single dry-run Lua script."""
    if not subchunk_pids and not attribute_pids and not interface_bids:
        return {}, {}, {}

    with tempfile.TemporaryDirectory(prefix='.nmo-lua-unpack-') as tmp:
        tmp_dir = Path(tmp)
        out_path = tmp_dir / 'extras.txt'
        lua_path = tmp_dir / 'dump_extras.lua'
        lua_lines = [
            'local ex = require("nmo._executor")',
            'local script = require("nmo.script")',
            'local m = ex.model()',
            'local function to_hex(s)',
            '    if not s or #s == 0 then return "" end',
            '    local t = {}',
            '    for i = 1, #s do t[i] = string.format("%02x", string.byte(s, i)) end',
            '    return table.concat(t)',
            'end',
            f'local f = assert(io.open({json.dumps(str(out_path))}, "wb"))',
        ]
        for pid in subchunk_pids:
            lua_lines.append(
                f'do local s = script.stored(m.file, {pid}); '
                f'if s and s.chunk then f:write("S:{pid}:" .. to_hex(s.chunk) .. "\\n") end end'
            )
        for pid in attribute_pids:
            lua_lines.append(
                f'do local s = script.stored(m.file, {pid}); '
                f'if s and s.entry then f:write("A:{pid}:" .. tostring(s.entry) .. "\\n") end end'
            )
        for bid in interface_bids:
            lua_lines.append(
                f'do local lay, lbl = script.layouts(m.file, {bid}); '
                f'if lay and #lay > 0 then '
                f'local ls = {{}}; '
                f'for i = 1, #(lbl or {{}}) do ls[i] = tostring(lbl[i]) end; '
                f'f:write("I:{bid}:" .. to_hex(lay) .. ":" .. table.concat(ls, ",") .. "\\n") '
                f'end end'
            )
        lua_lines.append('f:close()')
        lua_path.write_text('\n'.join(lua_lines) + '\n', encoding='utf-8')
        nmo.run('script', 'run', '--dry-run', str(lua_path), str(source))

        subchunks: dict[int, str] = {}
        attr_names: dict[int, str] = {}
        interfaces: dict[int, dict[str, Any]] = {}
        if out_path.is_file():
            for line in out_path.read_text(encoding='utf-8').splitlines():
                if line.startswith('S:'):
                    _, pid_s, hex_s = line.split(':', 2)
                    if hex_s:
                        subchunks[int(pid_s)] = hex_s
                elif line.startswith('A:'):
                    _, pid_s, entry_s = line.split(':', 2)
                    attr_names[int(pid_s)] = entry_s
                elif line.startswith('I:'):
                    _, bid_s, hex_s, lbl_s = line.split(':', 3)
                    labels = [int(x) for x in lbl_s.split(',') if x.strip()]
                    interfaces[int(bid_s)] = {'layouts_hex': hex_s, 'labels': labels}
        return subchunks, attr_names, interfaces


def extract_script_graphs(
    source: Path,
    attached_scripts: list[tuple[int, int]],
    class_counts: dict[str, int],
    anchors: ObjectAnchorTable,
    nmo: Nmo,
) -> tuple[dict[str, Any], int]:
    """Extract all `CKBehavior` script graphs into an ID-independent JSON document.

    Returns `(graphs_doc, total_behavior_count)`.
    """
    if class_counts.get('CKBehavior', 0) <= 0:
        return {'schema_version': 1, 'scripts': []}, 0

    raw_behaviors = [
        o for o in nmo.objects(source, 'CKBehavior') if o.get('class_name') == 'CKBehavior'
    ]
    raw_ios = (
        [o for o in nmo.objects(source, 'CKBehaviorIO') if o.get('class_name') == 'CKBehaviorIO']
        if class_counts.get('CKBehaviorIO', 0) > 0
        else []
    )
    raw_links = (
        [
            o
            for o in nmo.objects(source, 'CKBehaviorLink')
            if o.get('class_name') == 'CKBehaviorLink'
        ]
        if class_counts.get('CKBehaviorLink', 0) > 0
        else []
    )
    raw_pins = (
        [o for o in nmo.objects(source, 'CKParameterIn') if o.get('class_name') == 'CKParameterIn']
        if class_counts.get('CKParameterIn', 0) > 0
        else []
    )
    raw_params_all = (
        nmo.objects(source, 'CKParameter')
        if (
            class_counts.get('CKParameter', 0)
            + class_counts.get('CKParameterOut', 0)
            + class_counts.get('CKParameterLocal', 0)
        )
        > 0
        else []
    )
    raw_ops = (
        [
            o
            for o in nmo.objects(source, 'CKParameterOperation')
            if o.get('class_name') == 'CKParameterOperation'
        ]
        if class_counts.get('CKParameterOperation', 0) > 0
        else []
    )

    behaviors_by_id: dict[int, dict[str, Any]] = {int(o['id']): o for o in raw_behaviors}
    ios_by_id: dict[int, dict[str, Any]] = {int(o['id']): o for o in raw_ios}
    links_by_id: dict[int, dict[str, Any]] = {int(o['id']): o for o in raw_links}
    pins_by_id: dict[int, dict[str, Any]] = {int(o['id']): o for o in raw_pins}
    ops_by_id: dict[int, dict[str, Any]] = {int(o['id']): o for o in raw_ops}

    pout_by_id: dict[int, dict[str, Any]] = {}
    plocal_by_id: dict[int, dict[str, Any]] = {}
    pbare_by_id: dict[int, dict[str, Any]] = {}
    for pobj in raw_params_all:
        pid = int(pobj['id'])
        cls_name = pobj.get('class_name')
        if cls_name == 'CKParameterOut':
            pout_by_id[pid] = pobj
        elif cls_name == 'CKParameterLocal':
            plocal_by_id[pid] = pobj
        elif cls_name == 'CKParameter':
            pbare_by_id[pid] = pobj

    def _fmap(obj: dict[str, Any]) -> dict[str, dict[str, Any]]:
        return {f['name']: f for f in obj.get('fields', [])}

    # Find all child behaviors so we can also discover any unowned top-level scripts.
    child_behavior_ids: set[int] = set()
    for beh in raw_behaviors:
        fm = _fmap(beh)
        child_behavior_ids.update(_behavior_ref_ids(fm.get('sub_behaviors')))

    root_specs: list[tuple[int, int]] = []
    seen_roots: set[int] = set()
    for owner_id, bid in attached_scripts:
        if bid in behaviors_by_id and bid not in seen_roots:
            root_specs.append((owner_id, bid))
            seen_roots.add(bid)
    for bid in sorted(behaviors_by_id):
        if bid in seen_roots or bid in child_behavior_ids:
            continue
        bf_map = _fmap(behaviors_by_id[bid])
        flags = field_u32(bf_map.get('flags'))
        if (flags & CKBEHAVIOR_SCRIPT) or not (flags & CKBEHAVIOR_BUILDINGBLOCK):
            root_specs.append((0, bid))
            seen_roots.add(bid)

    if not root_specs:
        return {'schema_version': 1, 'scripts': []}, 0

    # Pre-pass: assign deterministic symbolic IDs across all reachable script objects,
    # and identify any special storage lanes (messages, attributes, subchunks, interfaces).
    sym_by_id: dict[int, str] = {}
    param_owner_by_id: dict[int, int] = {}
    counters = {'b': 0, 'io': 0, 'p': 0, 'op': 0}

    message_pids_by_val: dict[int, int] = {}
    object_array_pids: list[int] = []
    raw_subchunk_pids: list[int] = []
    attribute_pids: list[int] = []
    interface_bids: list[int] = []
    seen_special_pids: set[int] = set()
    reachable_behaviors = 0

    def _alloc(prefix: str, obj_id: int) -> str:
        existing = sym_by_id.get(obj_id)
        if existing is not None:
            return existing
        counters[prefix] += 1
        sym = f'{prefix}{counters[prefix]}'
        sym_by_id[obj_id] = sym
        return sym

    def _inspect_value_param(pid: int) -> None:
        if pid in seen_special_pids:
            return
        seen_special_pids.add(pid)
        pobj = plocal_by_id.get(pid) or pout_by_id.get(pid) or pbare_by_id.get(pid)
        if pobj is None:
            return
        pf = field_values(pobj)
        if not bool(pf.get('has_state')):
            return
        mode = str(pf.get('mode') or '')
        tguid = normalize_guid(pf.get('type_guid'))
        if mode == 'CKPARAM_MODE_MANAGER':
            mguid = normalize_guid(pf.get('manager_guid'))
            mval = int(pf.get('manager_value') or 0)
            if mguid == MANAGER_GUID_MESSAGE:
                message_pids_by_val.setdefault(mval, pid)
            elif mguid == MANAGER_GUID_ATTRIBUTE:
                attribute_pids.append(pid)
        elif mode == 'CKPARAM_MODE_SUBCHUNK':
            if tguid == GUID_OBJECTARRAY:
                object_array_pids.append(pid)
            else:
                raw_subchunk_pids.append(pid)

    def _prepass_behavior(bid: int) -> None:
        nonlocal reachable_behaviors
        beh = behaviors_by_id.get(bid)
        if beh is None or bid in sym_by_id:
            return
        reachable_behaviors += 1
        _alloc('b', bid)
        fm = _fmap(beh)
        bf = field_values(beh)
        if bool(bf.get('has_interface')):
            interface_bids.append(bid)
        for io_id in _behavior_ref_ids(fm.get('inputs')):
            if io_id in ios_by_id:
                _alloc('io', io_id)
        for io_id in _behavior_ref_ids(fm.get('outputs')):
            if io_id in ios_by_id:
                _alloc('io', io_id)
        tp_id = int(bf.get('target_parameter') or 0)
        if tp_id and tp_id in pins_by_id:
            _alloc('p', tp_id)
            param_owner_by_id.setdefault(tp_id, bid)
            src_id = int(field_values(pins_by_id[tp_id]).get('source') or 0)
            if src_id in pbare_by_id:
                _inspect_value_param(src_id)
        for pid in _behavior_ref_ids(fm.get('local_parameters')):
            if pid in plocal_by_id or pid in pbare_by_id:
                _alloc('p', pid)
                param_owner_by_id.setdefault(pid, bid)
                _inspect_value_param(pid)
        # Recurse into child behaviors BEFORE this node's in/out parameters so
        # exported child parameters stay owned by their defining child behavior.
        for sub_id in _behavior_ref_ids(fm.get('sub_behaviors')):
            _prepass_behavior(sub_id)
        for pid in _behavior_ref_ids(fm.get('in_parameters')):
            if pid in pins_by_id:
                _alloc('p', pid)
                param_owner_by_id.setdefault(pid, bid)
                src_id = int(field_values(pins_by_id[pid]).get('source') or 0)
                if src_id in pbare_by_id:
                    _inspect_value_param(src_id)
        for pid in _behavior_ref_ids(fm.get('out_parameters')):
            if pid in pout_by_id:
                _alloc('p', pid)
                param_owner_by_id.setdefault(pid, bid)
                _inspect_value_param(pid)
        for op_id in _behavior_ref_ids(fm.get('operations')):
            op_obj = ops_by_id.get(op_id)
            if op_obj is None:
                continue
            _alloc('op', op_id)
            opf = field_values(op_obj)
            for slot in ('in1', 'in2'):
                sid = int(opf.get(slot) or 0)
                if sid and sid in pins_by_id:
                    _alloc('p', sid)
                    src_id = int(field_values(pins_by_id[sid]).get('source') or 0)
                    if src_id in pbare_by_id:
                        _inspect_value_param(src_id)
            out_id = int(opf.get('out') or 0)
            if out_id and out_id in pout_by_id:
                _alloc('p', out_id)

    for _, root_bid in root_specs:
        _prepass_behavior(root_bid)

    # Resolve manager messages (one `parameter show` per distinct message index).
    # Only quoted outputs (`"MsgName"`) represent registered CKMessageManager names;
    # unquoted fallback text (`manager{...} = N`) stays encoded as raw manager entry.
    message_name_by_val: dict[int, str] = {}
    for mval, sample_pid in sorted(message_pids_by_val.items()):
        shown = nmo.data('parameter', 'show', str(sample_pid), str(source))
        raw_val = shown.get('value')
        if isinstance(raw_val, str):
            decoded_name = _unquote_param_text(raw_val)
            if decoded_name is not None:
                message_name_by_val[mval] = decoded_name

    object_arrays_by_pid = _extract_object_arrays(source, object_array_pids, anchors, nmo)
    subchunk_hex_by_pid, attr_name_by_pid, interfaces_by_bid = _extract_lua_extras(
        source, raw_subchunk_pids, attribute_pids, interface_bids, nmo
    )

    def _encode_value_fields(pobj: dict[str, Any]) -> dict[str, Any]:
        pid = int(pobj['id'])
        fm = _fmap(pobj)
        pf = field_values(pobj)
        mode = str(pf.get('mode') or 'CKPARAM_MODE_NONE')
        mguid = normalize_guid(pf.get('manager_guid'))
        mval = int(pf.get('manager_value') or 0)
        buf_hex = str((fm.get('buffer_data') or {}).get('raw_hex') or '')
        return decode_param_value(
            str(pf.get('type_guid') or ''),
            mode,
            has_state=bool(pf.get('has_state')),
            buffer_hex=buf_hex,
            object_ref=int(pf.get('object_ref') or 0),
            manager_guid=mguid,
            manager_value=mval,
            message_name=message_name_by_val.get(mval) if mguid == MANAGER_GUID_MESSAGE else None,
            attribute_name=attr_name_by_pid.get(pid) if mguid == MANAGER_GUID_ATTRIBUTE else None,
            subchunk_hex=subchunk_hex_by_pid.get(pid),
            object_array_ids=object_arrays_by_pid.get(pid),
            anchors=anchors,
            graph_sym_by_id=sym_by_id,
        )

    def _serialize_pin(pid: int, *, include_kind: bool = False) -> dict[str, Any]:
        pobj = pins_by_id[pid]
        pf = field_values(pobj)
        entry: dict[str, Any] = {
            'sym': sym_by_id[pid],
            'name': str(pobj.get('name') or ''),
            'type_guid': normalize_guid(pf.get('type_guid')),
        }
        if include_kind and bool(int(pf.get('is_shared') or 0)):
            entry['shared'] = True
        if bool(int(pf.get('is_disabled') or 0)):
            entry['disabled'] = True
        src_id = int(pf.get('source') or 0)
        if src_id:
            if src_id in sym_by_id:
                entry['source'] = sym_by_id[src_id]
            elif src_id in pbare_by_id:
                bare = pbare_by_id[src_id]
                inline: dict[str, Any] = {
                    'name': str(bare.get('name') or entry['name']),
                    'type_guid': normalize_guid(field_values(bare).get('type_guid')),
                }
                inline.update(_encode_value_fields(bare))
                entry['inline_value'] = inline
        return entry

    def _serialize_destinations(field_map: dict[str, dict[str, Any]]) -> list[str]:
        return [
            sym_by_id[int(did)]
            for did in (field_map.get('destination_ids', {}).get('items') or ())
            if int(did) in sym_by_id and (int(did) in plocal_by_id or int(did) in pout_by_id)
        ]

    def _serialize_behavior(bid: int, *, owner_id: int | None = None) -> dict[str, Any]:
        beh = behaviors_by_id[bid]
        fm = _fmap(beh)
        bf = field_values(beh)
        flags = field_u32(fm.get('flags'))
        is_bb = bool(flags & CKBEHAVIOR_BUILDINGBLOCK)

        node: dict[str, Any] = {
            'sym': sym_by_id[bid],
            'kind': 'bb' if is_bb else 'graph',
            'name': str(beh.get('name') or ''),
        }
        if owner_id is not None:
            node['owner'] = anchors.anchor_for_id(owner_id) if owner_id else None
        if is_bb:
            node['block_guid'] = normalize_guid(bf.get('block_guid'))
        node['flags'] = flags
        priority = int(bf.get('priority') or 0)
        if priority:
            node['priority'] = priority
        compat = int(bf.get('compatible_class_id') or 0)
        if compat:
            node['compatible_class'] = compat
        bver = int(bf.get('block_version') or 0)
        if bver:
            node['block_version'] = bver
        rflags = field_u32(fm.get('runtime_flags'))
        if rflags:
            node['runtime_flags'] = rflags
        if bool(bf.get('has_single_activity')):
            node['has_activity'] = True
            aflags = field_u32(fm.get('single_activity_flags'))
            if aflags:
                node['activity_flags'] = aflags

        for io_key in ('inputs', 'outputs'):
            io_list: list[dict[str, Any]] = []
            for io_id in _behavior_ref_ids(fm.get(io_key)):
                io_obj = ios_by_id.get(io_id)
                if io_obj is None:
                    continue
                io_f = field_values(io_obj)
                io_entry: dict[str, Any] = {
                    'sym': sym_by_id[io_id],
                    'name': str(io_obj.get('name') or ''),
                }
                if int(io_f.get('old_flags') or 0) & CKBEHAVIORIO_ACTIVE:
                    io_entry['active'] = True
                io_list.append(io_entry)
            if io_list:
                node[io_key] = io_list

        tp_id = int(bf.get('target_parameter') or 0)
        if tp_id and tp_id in pins_by_id:
            node['target_parameter'] = _serialize_pin(tp_id, include_kind=False)

        in_params_out: list[dict[str, Any]] = []
        for pid in _behavior_ref_ids(fm.get('in_parameters')):
            if pid not in pins_by_id:
                continue
            if param_owner_by_id.get(pid) != bid:
                in_params_out.append({'ref': sym_by_id[pid]})
            else:
                in_params_out.append(_serialize_pin(pid, include_kind=True))
        if in_params_out:
            node['in_parameters'] = in_params_out

        out_params_out: list[dict[str, Any]] = []
        for pid in _behavior_ref_ids(fm.get('out_parameters')):
            if pid not in pout_by_id:
                continue
            if param_owner_by_id.get(pid) != bid:
                out_params_out.append({'ref': sym_by_id[pid]})
                continue
            pobj = pout_by_id[pid]
            pf_map = _fmap(pobj)
            pf = field_values(pobj)
            p_entry: dict[str, Any] = {
                'sym': sym_by_id[pid],
                'name': str(pobj.get('name') or ''),
                'type_guid': normalize_guid(pf.get('type_guid')),
            }
            p_entry.update(_encode_value_fields(pobj))
            dests = _serialize_destinations(pf_map)
            if dests:
                p_entry['destinations'] = dests
            out_params_out.append(p_entry)
        if out_params_out:
            node['out_parameters'] = out_params_out

        local_params_out: list[dict[str, Any]] = []
        for pid in _behavior_ref_ids(fm.get('local_parameters')):
            pobj = plocal_by_id.get(pid) or pbare_by_id.get(pid)
            if pobj is None:
                continue
            pf = field_values(pobj)
            is_myself = bool(int(pf.get('is_myself') or 0))
            is_setting = bool(int(pf.get('is_setting') or 0))
            p_entry = {
                'sym': sym_by_id[pid],
                'name': str(pobj.get('name') or ''),
            }
            if is_myself:
                p_entry['kind'] = 'this'
            else:
                if is_setting:
                    p_entry['kind'] = 'setting'
                p_entry['type_guid'] = normalize_guid(pf.get('type_guid'))
                p_entry.update(_encode_value_fields(pobj))
            local_params_out.append(p_entry)
        if local_params_out:
            node['local_parameters'] = local_params_out

        if not is_bb:
            sub_out = [
                _serialize_behavior(sub_id)
                for sub_id in _behavior_ref_ids(fm.get('sub_behaviors'))
                if sub_id in behaviors_by_id
            ]
            if sub_out:
                node['sub_behaviors'] = sub_out

            ops_out: list[dict[str, Any]] = []
            for op_id in _behavior_ref_ids(fm.get('operations')):
                op_obj = ops_by_id.get(op_id)
                if op_obj is None:
                    continue
                opf = field_values(op_obj)
                op_entry: dict[str, Any] = {
                    'sym': sym_by_id[op_id],
                    'operation_guid': normalize_guid(opf.get('operation_guid')),
                }
                for slot in ('in1', 'in2'):
                    sid = int(opf.get(slot) or 0)
                    if sid and sid in pins_by_id:
                        op_entry[slot] = _serialize_pin(sid, include_kind=False)
                out_id = int(opf.get('out') or 0)
                if out_id and out_id in pout_by_id:
                    out_obj = pout_by_id[out_id]
                    out_fm = _fmap(out_obj)
                    out_pf = field_values(out_obj)
                    out_entry: dict[str, Any] = {
                        'sym': sym_by_id[out_id],
                        'type_guid': normalize_guid(out_pf.get('type_guid')),
                    }
                    # Note: Virtools never saves a stored value on CKParameterOperation.out
                    # (`add_operation` leaves op.out in CKPARAM_MODE_NONE); only keep destinations.
                    dests = _serialize_destinations(out_fm)
                    if dests:
                        out_entry['destinations'] = dests
                    op_entry['out'] = out_entry
                ops_out.append(op_entry)
            if ops_out:
                node['operations'] = ops_out

            links_out: list[dict[str, Any]] = []
            for lid in _behavior_ref_ids(fm.get('sub_behavior_links')):
                lobj = links_by_id.get(lid)
                if lobj is None:
                    continue
                lf = field_values(lobj)
                in_io = int(lf.get('in_io') or 0)
                out_io = int(lf.get('out_io') or 0)
                if in_io not in sym_by_id or out_io not in sym_by_id:
                    continue
                link_entry: dict[str, Any] = {
                    'from': sym_by_id[in_io],
                    'to': sym_by_id[out_io],
                }
                delay = int(lf.get('initial_activation_delay') or lf.get('activation_delay') or 0)
                if delay:
                    link_entry['delay'] = delay
                links_out.append(link_entry)
            if links_out:
                node['links'] = links_out

        if bid in interfaces_by_bid:
            node['interface'] = interfaces_by_bid[bid]

        return node

    scripts = [
        _serialize_behavior(root_bid, owner_id=owner_id) for owner_id, root_bid in root_specs
    ]
    return {'schema_version': 1, 'scripts': scripts}, reachable_behaviors


def extract_data_array(
    source: Path,
    da_obj: dict[str, Any],
    anchors: ObjectAnchorTable,
    nmo: Nmo,
) -> dict[str, Any] | None:
    """Extract a `CKDataArray` table into an ID-independent JSON entry (or None if 0 columns)."""
    da_id = int(da_obj['id'])
    shown = nmo.data('data', 'show', '--id', str(da_id), str(source))
    raw_cols = shown.get('columns') or []
    if not raw_cols:
        return None

    fm = {f['name']: f for f in da_obj.get('fields', [])}
    col_format_items = fm.get('column_formats', {}).get('items') or []
    param_guids_by_col: list[str] = []
    for item in col_format_items:
        sfields = {sf['name']: sf.get('value') for sf in (item.get('fields') or ())}
        param_guids_by_col.append(normalize_guid(sfields.get('parameter_type_guid')))

    columns: list[dict[str, Any]] = []
    for idx, col in enumerate(raw_cols):
        ctype = str(col.get('type') or '')
        c_entry: dict[str, Any] = {
            'name': str(col.get('name') or ''),
            'type': ctype,
        }
        if ctype == 'parameter' and idx < len(param_guids_by_col):
            pguid = param_guids_by_col[idx]
            if not is_null_guid(pguid):
                c_entry['parameter'] = pguid
        columns.append(c_entry)

    dumped = nmo.data('data', 'dump', '--id', str(da_id), str(source))
    raw_rows = dumped.get('rows') or []
    rows: list[list[Any]] = []
    for raw_row in raw_rows:
        row_out: list[Any] = []
        for ci, val in enumerate(raw_row):
            ctype = columns[ci]['type'] if ci < len(columns) else ''
            if ctype == 'object':
                oid = int(val or 0)
                row_out.append(anchors.anchor_for_id(oid) if oid else None)
            elif ctype == 'float' and isinstance(val, (int, float)) and not isinstance(val, bool):
                row_out.append(clean_f32(float(val)))
            elif ctype == 'parameter':
                pid = int(val or 0)
                if not pid:
                    row_out.append('')
                else:
                    p_info = nmo.data('parameter', 'show', str(pid), str(source))
                    if p_info.get('mode') == 'object':
                        oid = _parse_shown_object_id(p_info)
                        row_out.append({'object': anchors.anchor_for_id(oid) if oid else None})
                    else:
                        text = str(p_info.get('value') or '')
                        col_guid = columns[ci].get('parameter') or ''
                        if normalize_guid(col_guid) == GUID_STRING:
                            decoded = _unquote_param_text(text)
                            if decoded is not None:
                                text = decoded
                        row_out.append(text)
            else:
                row_out.append(val)
        rows.append(row_out)

    return {
        'target': anchors.anchor_for_id(da_id),
        'columns': columns,
        'rows': rows,
    }
