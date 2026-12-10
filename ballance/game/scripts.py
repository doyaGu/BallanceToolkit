"""Stock Virtools 2.1 Building Block whitelist and script catalog.

Grounds all script validation against the retail Virtools 2.1 + Ballance BB
database (`data/virtools_building_blocks.json`), parameter operation table
(`data/virtools_operation_types.json`), and `specs/script_rules.json`.
"""

from __future__ import annotations

from functools import lru_cache
import json
import os
from pathlib import Path
from typing import Any

from ..core import libnmo
from ..core.registry import load_spec
from ..core.scripts import SCRIPT_EMITTERS

ZERO_GUID = '00000000-00000000'


def normalize_guid(raw: str | None) -> str:
    """Normalize a Virtools GUID string (e.g. '{0xFFF45680-0xAA512A39}') to 'XXXXXXXX-XXXXXXXX'."""
    if not raw:
        return ''
    text = str(raw).strip().strip('{}').upper()
    parts = [p.strip() for p in text.split('-')]
    if len(parts) != 2:
        return text
    cleaned: list[str] = []
    for part in parts:
        if part.startswith('0X'):
            part = part[2:]
        if len(part) <= 8 and all(c in '0123456789ABCDEF' for c in part):
            cleaned.append(part.zfill(8))
        else:
            return text
    return f'{cleaned[0]}-{cleaned[1]}'


def _load_data_json(filename: str) -> list[dict[str, Any]]:
    candidates: list[Path] = []
    env_dir = os.environ.get('NMO_DATA_DIR')
    if env_dir:
        candidates.append(Path(env_dir) / filename)
    found = libnmo.data_dir()
    if found is not None:
        candidates.append(found / filename)
    for path in candidates:
        if path.is_file():
            return json.loads(path.read_text(encoding='utf-8'))
    searched = ', '.join(str(p) for p in candidates) or 'no libnmo found'
    raise FileNotFoundError(
        f'required Virtools stock database {filename!r} not found (searched: {searched}); '
        + libnmo.NO_DATA_HINT
    )


@lru_cache(maxsize=1)
def retail_stock_dlls() -> frozenset[str]:
    return frozenset(load_spec('script_rules')['retail_stock_dlls'])


@lru_cache(maxsize=1)
def stock_bb_whitelist() -> dict[str, dict[str, str]]:
    """Map normalized Stock Virtools 2.1 BB GUID -> {name, dll, category}."""
    allowed_dlls = retail_stock_dlls()
    whitelist: dict[str, dict[str, str]] = {}
    for entry in _load_data_json('virtools_building_blocks.json'):
        dll = str(entry.get('dll') or '')
        if dll not in allowed_dlls:
            continue
        guid = normalize_guid(entry.get('guid_hex'))
        if not guid or guid == ZERO_GUID:
            continue
        whitelist[guid] = {
            'name': str(entry.get('name') or ''),
            'dll': dll,
            'category': str(entry.get('category') or ''),
        }
    for bb_name, info in load_spec('script_rules')['building_blocks'].items():
        guid = normalize_guid(info['guid'])
        dll = str(info['dll'])
        if dll not in allowed_dlls:
            raise ValueError(f'script_rules BB {bb_name!r} uses non-stock DLL {dll!r}')
        whitelist.setdefault(
            guid,
            {'name': bb_name, 'dll': dll, 'category': str(info.get('category') or '')},
        )
    return whitelist


@lru_cache(maxsize=1)
def stock_operation_whitelist() -> dict[str, str]:
    """Map normalized Stock Virtools 2.1 ParameterOperation GUID -> operation name."""
    whitelist: dict[str, str] = {}
    for entry in _load_data_json('virtools_operation_types.json'):
        guid = normalize_guid(entry.get('guid_hex'))
        if guid and guid != ZERO_GUID:
            whitelist[guid] = str(entry.get('name') or '')
    for op_name, raw_guid in load_spec('script_rules')['parameter_operations'].items():
        whitelist.setdefault(normalize_guid(raw_guid), op_name)
    return whitelist


def _validate_object_guids(
    objects: list[dict[str, Any]],
    field_name: str,
    allowed: dict[str, Any],
) -> list[dict[str, str]]:
    violations: list[dict[str, str]] = []
    for obj in objects:
        fields = {f['name']: f.get('value') for f in obj.get('fields', [])}
        guid = normalize_guid(fields.get(field_name))
        if not guid or guid == ZERO_GUID:
            continue
        if guid not in allowed:
            violations.append(
                {
                    'name': str(obj.get('name') or f'#{obj.get("id")}'),
                    'guid': guid,
                }
            )
    return violations


def validate_behavior_guids(behaviors: list[dict[str, Any]]) -> list[dict[str, str]]:
    """Return violations for any non-container CKBehavior whose block_guid is not whitelisted."""
    return _validate_object_guids(behaviors, 'block_guid', stock_bb_whitelist())


def validate_operation_guids(operations: list[dict[str, Any]]) -> list[dict[str, str]]:
    """Return violations for any CKParameterOperation whose operation_guid is not whitelisted."""
    return _validate_object_guids(operations, 'operation_guid', stock_operation_whitelist())


def script_catalog() -> dict[str, Any]:
    """Summary of supported declarative script archetypes and Stock-BB whitelist."""
    rules = load_spec('script_rules')
    return {
        'emitters': list(SCRIPT_EMITTERS.names()),
        'visual_archetypes': rules['visual_archetypes'],
        'physics_elevator_defaults': rules['physics_elevator_defaults'],
        'curated_building_blocks': rules['building_blocks'],
        'stock_bb_whitelist_count': len(stock_bb_whitelist()),
        'stock_operation_whitelist_count': len(stock_operation_whitelist()),
    }
