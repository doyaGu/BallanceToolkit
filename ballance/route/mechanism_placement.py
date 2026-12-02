"""Authored native-instance frames and decoupled standalone stock mechanisms.

Supports two complementary authoring hooks under `route["mechanisms"]`:
  - `instances`: per-instance offset/yaw/sector/physics overrides for mechanisms
    emitted by route pieces.
  - `detached`: standalone placement of any stock `P_Modul_*` or `P_*` element
    at arbitrary `(position, yaw, sector)` decoupled from retail road plazas,
    with optional `include_housing` and `host` (the supporting piece ID so
    `clashes()` distinguishes intentional floor placement from blocking another
    track). Strictly single-file pure Stock `.nmo`: detached entries never emit
    external `3D Entities/` or `native_dynamics.json` sidecars.
"""

from __future__ import annotations

from ..core.motion import place
from ..core.path import number, vector
from ..game.catalog import ELEMENT_KINDS
from .ir.identity import Origin, part_id
from .ir.model import Part
from .mechanisms.params import parameters, profiles, variant
from .modules import MODULE_FLOORS

_DETACHED_KEYS = frozenset({'id', 'kind', 'sector', 'position', 'yaw', 'include_housing', 'host'})
MECHANISM_KEYS = frozenset({'interactions', 'instances', 'detached'})


def _attach_detached(layout, detached_items) -> None:
    """Attach standalone detached stock mechanisms onto layout as independent Parts."""
    if not isinstance(detached_items, list):
        raise ValueError('mechanisms.detached must be a list of mechanism specs')
    detached_records: list[dict] = []
    seen_ids: set[str] = set()
    max_sector = len(layout.sectors)
    host_steps = {part_id(p): p.step for p in layout.parts}

    for idx, item in enumerate(detached_items):
        if not isinstance(item, dict):
            raise ValueError(f'mechanisms.detached[{idx}] must be an object')
        extra = set(item) - _DETACHED_KEYS
        if extra:
            raise ValueError(
                f'mechanisms.detached[{idx}] has unsupported keys: {sorted(extra)}'
            )
        kind = item.get('kind')
        if not isinstance(kind, str) or kind not in ELEMENT_KINDS:
            raise ValueError(
                f'mechanisms.detached[{idx}].kind must be a known stock element '
                f'(e.g. P_Modul_17, P_Box), got {kind!r}'
            )
        sector = item.get('sector', 1)
        if type(sector) is not int or not 1 <= sector <= max_sector:
            raise ValueError(
                f'mechanisms.detached[{idx}].sector must be an integer in 1..{max_sector}, '
                f'got {sector!r}'
            )
        pos = list(vector(item.get('position')))
        yaw = number(item.get('yaw', 0.0), f'mechanisms.detached[{idx}].yaw') % 360
        include_housing = bool(item.get('include_housing', False))
        raw_host = item.get('host')
        host_step: int | None = None
        if raw_host is not None:
            if not isinstance(raw_host, str) or raw_host not in host_steps:
                raise ValueError(
                    f'mechanisms.detached[{idx}].host={raw_host!r} does not match any route piece ID'
                )
            host_step = host_steps[raw_host]
        raw_id = item.get('id')
        if raw_id is not None:
            if not isinstance(raw_id, str) or not raw_id.strip():
                raise ValueError(f'mechanisms.detached[{idx}].id must be a non-empty string')
            owner_id = raw_id.strip()
        else:
            owner_id = f'detached/{kind}/{idx}'
        if owner_id in seen_ids:
            raise ValueError(f'duplicate detached mechanism id {owner_id!r}')
        seen_ids.add(owner_id)

        part = Part(
            step=len(layout.parts),
            sector=sector,
            what='detached_mechanism',
            index=idx,
            after=host_step,
            end=((pos[0], pos[2]), pos[1], (1.0, 0.0)),
            origin=Origin(
                entity_id=owner_id,
                pointer=f'/mechanisms/detached/{idx}',
                stable=True,
            ),
        )
        if kind.startswith('P_Modul_'):
            entry = (kind, sector, pos, yaw)
            part.modules.append(entry)
            layout.modules.append(entry)
            if include_housing and kind in MODULE_FLOORS:
                part.module_floors.append(entry)
                layout.module_floors.append(entry)
            if include_housing and kind == 'P_Modul_18':
                layout.housings.append((sector, list(pos)))
        else:
            entry = (kind, sector, pos)
            part.elements.append(entry)
            layout.elements.append(entry)
            if yaw % 360:
                pose = {
                    'position': list(pos),
                    'yaw': yaw,
                    'sector': sector,
                    'base_pose': {'position': list(pos), 'yaw': yaw, 'sector': sector},
                    'settings': {'offset': [0.0, 0.0, 0.0], 'yaw': 0.0, 'sector': sector},
                }
                layout.mechanism_entries[id(entry)] = pose
                part.mechanism_entries[id(entry)] = pose
        layout.parts.append(part)
        detached_records.append(
            {
                'id': owner_id,
                'kind': kind,
                'sector': sector,
                'position': pos,
                'yaw': yaw,
                'include_housing': include_housing,
                'host': raw_host,
            }
        )

    layout.detached_mechanisms = detached_records


def prepare(layout):
    settings = getattr(layout, 'mechanism_settings', {})
    if not isinstance(settings, dict) or set(settings) - MECHANISM_KEYS:
        raise ValueError('mechanisms accepts interactions, instances and detached only')
    overrides = settings.get('instances', {})
    if not isinstance(overrides, dict):
        raise ValueError('mechanism instances must be an object')
    layout.mechanism_instances = {}
    layout.mechanism_entries = {}
    layout.detached_mechanisms = []
    _attach_detached(layout, settings.get('detached', []))

    for part in layout.parts:
        counts = {}
        for entry in [*part.modules, *part.elements]:
            kind, sector, position, *rotation = entry
            if not kind.startswith('P_Modul_'):
                continue
            index = counts.get(kind, 0)
            counts[kind] = index + 1
            identifier = f'{part_id(part)}/mechanism/{kind}/{index}'
            value = overrides.get(identifier, {})
            if not isinstance(value, dict) or set(value) - {'offset', 'yaw', 'sector', 'physics'}:
                raise ValueError(f'{identifier}: accepts offset, yaw, sector and physics only')
            offset = vector(value.get('offset', [0, 0, 0]))
            yaw = number(value.get('yaw', 0), 'mechanism yaw')
            active = value.get('sector', sector)
            if type(active) is not int or not 1 <= active <= len(layout.sectors):
                raise ValueError(f'{identifier}: activation sector must be a valid integer sector')
            physics = parameters(kind, value.get('physics', {}))
            base_yaw = rotation[0] if rotation else 0
            pose = {
                'position': list(place(offset, position, base_yaw)),
                'yaw': (base_yaw + yaw) % 360,
                'sector': active,
                'base_pose': {'position': list(position), 'yaw': base_yaw, 'sector': sector},
                'settings': {'offset': list(offset), 'yaw': yaw, 'sector': active},
            }
            if physics:
                pose['settings']['physics'] = physics
                pose['parameter_schema'] = profiles()[kind]
                pose['runtime_variant'] = variant(identifier, kind, physics)
            layout.mechanism_instances[identifier] = pose
            layout.mechanism_entries[id(entry)] = pose
            part.mechanism_entries[id(entry)] = pose
    unknown = set(overrides) - layout.mechanism_instances.keys()
    if unknown:
        raise ValueError('Unknown mechanism instances: ' + str(sorted(unknown)))
