"""Reuse verified sector meshes; always rebuild global placement and contracts.

The dependency is deliberately conservative: all preceding route sectors,
geometry settings, the total sector count, tools and extracted assets. Scenery,
mechanism interactions and death-zone policies are rebuilt globally; they do not
change sector meshes.
Later sectors may depend on an earlier exit even if their own JSON is unchanged.
"""

import json
import re
import shutil
from pathlib import Path

from ..core import project
from ..core.obj import drop_derivable_normals


def _chunk_key(stem: str, index: int, name: str) -> tuple[int, str]:
    m = re.fullmatch(rf'{re.escape(stem)}{index}(?:_(\d+))?\.obj', name)
    return (0 if not m or not m.group(1) else int(m.group(1)), name)


def _with_origins(node):
    if isinstance(node, list):
        return [_with_origins(x) for x in node]
    if isinstance(node, dict):
        data = {k: _with_origins(v) for k, v in node.items()}
        origin = getattr(node, 'origin', None)
        if origin is not None:
            data['__origin__'] = {
                'entity_id': origin.entity_id,
                'pointer': origin.pointer,
                'override_pointer': origin.override_pointer,
            }
        return data
    return node


_NON_MESH_ROUTE_KEYS = frozenset(
    {
        'sectors',
        'definitions',
        'overrides',
        'scenery',
        'mechanisms',
        'death_zones',
        'materials',
        'props',
        'prop_defs',
        'gameplay',
        'surface_checks',
        'progression',
        'routes_witness',
        'scripts',
        'elevators',
        'script_dispatcher',
    }
)


def keys(
    route: dict,
    elements: Path | None,
    shadow_contexts: list | None = None,
) -> list[str]:
    assets = None
    if elements is not None:
        index = elements / 'resource_index.json'
        assets = project.digest(index) if index.is_file() else 'unrecorded'
    from .templates import expand

    expanded = _with_origins(expand(route))
    common = {k: v for k, v in route.items() if k not in _NON_MESH_ROUTE_KEYS}
    common.update(tools=project.tools_identity(), assets=assets, sector_count=len(route['sectors']))
    out_keys: list[str] = []
    for i in range(1, len(route['sectors']) + 1):
        payload = {'settings': common, 'prefix': expanded[:i]}
        if shadow_contexts is not None and i - 1 < len(shadow_contexts):
            ctx = shadow_contexts[i - 1]
            if ctx:
                payload['external_shadow_receivers'] = ctx
        out_keys.append(project.content_identity(payload))
    return out_keys


def write(layout, route, out, elements, previous, writer, shadow_contexts=None):
    fingerprints = keys(route, elements, shadow_contexts=shadow_contexts)
    cache = {}
    reason = 'No matching, intact sector cache.'
    if previous is not None:
        try:
            record = json.loads((previous / 'build_info.json').read_text(encoding='utf-8'))
            if record['files'].get('sector_cache.json') == project.digest(
                previous / 'sector_cache.json'
            ):
                cache = json.loads((previous / 'sector_cache.json').read_text(encoding='utf-8'))
        except (OSError, ValueError, KeyError):
            pass
    records, reused, rebuilt = [], [], []
    for index, (sector, key) in enumerate(zip(layout.sectors, fingerprints), 1):
        old = cache.get(str(index), {})
        pats = {
            stem: re.compile(rf'^{stem}{index}(?:_(\d+))?\.obj$')
            for stem in ('sector', 'blocks', 'stoppers', 'rails', 'ribs', 'railings')
        }
        files = old.get('files', {})
        cached_stopper_files = sorted(
            (n for n in files if pats['stoppers'].match(n)),
            key=lambda n: _chunk_key('stoppers', index, n),
        )
        cached_stopper_owners = old.get('stopper_owners', {})
        stopper_owners_ok = (
            isinstance(cached_stopper_owners, dict)
            and set(cached_stopper_owners.keys()) == set(cached_stopper_files)
            and all(
                isinstance(v, list) and all(isinstance(oid, str) for oid in v)
                for v in cached_stopper_owners.values()
            )
        )
        intact = (
            old.get('key') == key
            and f'sector{index}.obj' in files
            and stopper_owners_ok
            and all(any(p.match(name) for p in pats.values()) for name in files)
            and all(
                (previous / name).is_file() and project.digest(previous / name) == digest
                for name, digest in files.items()
            )
        )
        if intact:
            for name in files:
                shutil.copyfile(previous / name, out / name)
            sector.floor_files = sorted(
                (n for n in files if pats['sector'].match(n)),
                key=lambda n: _chunk_key('sector', index, n),
            )
            sector.block_files = sorted(
                (n for n in files if pats['blocks'].match(n)),
                key=lambda n: _chunk_key('blocks', index, n),
            )
            sector.stopper_files = cached_stopper_files
            sector.stopper_chunk_owners = {
                k: list(v) for k, v in cached_stopper_owners.items()
            }
            sector.rail_files = sorted(
                (n for n in files if pats['rails'].match(n)),
                key=lambda n: _chunk_key('rails', index, n),
            )
            sector.rib_files = sorted(
                (n for n in files if pats['ribs'].match(n)),
                key=lambda n: _chunk_key('ribs', index, n),
            )
            sector.railing_files = sorted(
                (n for n in files if pats['railings'].match(n)),
                key=lambda n: _chunk_key('railings', index, n),
            )
            reused.append(index)
        else:
            writer(sector, index, out)
            rebuilt.append(index)
        written = (
            list(sector.floor_files or [f'sector{index}.obj'])
            + list(sector.block_files or ([f'blocks{index}.obj'] if (out / f'blocks{index}.obj').is_file() else []))
            + list(sector.stopper_files or ([f'stoppers{index}.obj'] if (out / f'stoppers{index}.obj').is_file() else []))
            + list(sector.rail_files or ([f'rails{index}.obj'] if (out / f'rails{index}.obj').is_file() else []))
            + list(sector.rib_files or ([f'ribs{index}.obj'] if (out / f'ribs{index}.obj').is_file() else []))
            + list(sector.railing_files or ([f'railings{index}.obj'] if (out / f'railings{index}.obj').is_file() else []))
        )
        if index in rebuilt:
            # before the cache records them, so a reused sector matches
            for name in written:
                if (out / name).is_file():
                    drop_derivable_normals(out / name)
        records.append(
            (
                str(index),
                {
                    'key': key,
                    'files': {
                        name: project.digest(out / name) for name in written if (out / name).is_file()
                    },
                    **(
                        {'stopper_owners': sector.stopper_chunk_owners}
                        if sector.stopper_chunk_owners
                        else {}
                    ),
                },
            )
        )
    project.write_json(out / 'sector_cache.json', dict(records))
    project.write_json(
        out / 'rebuild.json',
        {
            'reused_sectors': reused,
            'rebuilt_sectors': rebuilt,
            'reason': 'Matching route prefix, settings, generator and verified mesh hashes.'
            if reused
            else reason,
            'global_recomputed': [
                'layout',
                'connections',
                'resources',
                'scenery',
                'mechanisms',
                'death_zones',
                'gameplay_contracts',
                *(('gameplay_semantics',) if getattr(layout, 'rooms', None) else ()),
                *(('routes_witness',) if getattr(layout, 'has_phase2a_routes', False) else ()),
                *(('scripts',) if (route.get('scripts') or route.get('elevators')) else ()),
                'manifest',
            ],
            'play_evidence': 'Not inherited; changed generations require a new run.',
        },
    )
