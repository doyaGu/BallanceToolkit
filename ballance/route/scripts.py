"""Declarative visual scripts and physical elevator compiler for route.json.

Compiles top-level `route["scripts"]` (shuttle, waypoints, bob, rotate, or
physics_elevator) and `route["elevators"]` into:
  - Elevator convex platform, anchor/axis marker, and optional static shaft
    guide-wall OBJ meshes + manifest object entries
  - Vertical shaft corridor keepouts registered for Phase 2B layered fall zones
  - `scripts.json` (consumed by `core.project.pack` / `pack_release` to embed
    pure Stock Virtools 2.1 CKBehavior graphs into the single release .nmo)
  - `script_keyframes.json` (analytical pose schedules for headless verification)
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from pathlib import Path
import re
from typing import Any

from ..core.latch import latch_schedule
from ..core.obj import Mesh
from ..core.registry import Registry
from ..core.scripts import (
    SCRIPT_EMITTERS,
    VISUAL_SCRIPT_KINDS,
    compile_keyframe_schedule,
    default_script_name,
    elevator_timing,
    script_rules,
)
from ..core.types import v_turn_y
from ..game.catalog import RAILING_GROUPS
from ..game.measures import BALL_RADIUS

ROUTE_SCRIPT_COMPILERS = Registry('route_script_compiler')

_ELEV_WALL_SIDE_ALIASES = {
    '+x': '+x',
    '-x': '-x',
    '+z': '+z',
    '-z': '-z',
    'east': '+x',
    'west': '-x',
    'south': '+z',
    'north': '-z',
    'front': '+x',
    'back': '-x',
    'right': '+z',
    'left': '-z',
}


@dataclass
class PreparedScripts:
    objects: list[dict[str, Any]] = field(default_factory=list)
    vertical_corridors: list[dict[str, Any]] = field(default_factory=list)
    scripts_doc: dict[str, Any] | None = None
    keyframes_doc: dict[str, Any] | None = None


def _sanitize_name(raw: str, fallback: str) -> str:
    cleaned = re.sub(r'[^A-Za-z0-9_]+', '_', str(raw)).strip('_')
    return cleaned or fallback


def _box_mesh(
    sx: float,
    sy: float,
    sz: float,
    top_material: str,
    side_material: str,
    *,
    uv_scale: float = 0.2,
) -> Mesh:
    """Build a crisp 24-vertex hard-normal convex box centered at (0, 0, 0)."""
    hx, hy, hz = sx / 2.0, sy / 2.0, sz / 2.0
    mesh = Mesh()
    faces = [
        (
            top_material,
            (0.0, 1.0, 0.0),
            [(-hx, hy, hz), (hx, hy, hz), (hx, hy, -hz), (-hx, hy, -hz)],
            [(0.0, 0.0), (sx * uv_scale, 0.0), (sx * uv_scale, sz * uv_scale), (0.0, sz * uv_scale)],
        ),
        (
            side_material,
            (0.0, -1.0, 0.0),
            [(-hx, -hy, -hz), (hx, -hy, -hz), (hx, -hy, hz), (-hx, -hy, hz)],
            [(0.0, 0.0), (sx * uv_scale, 0.0), (sx * uv_scale, sz * uv_scale), (0.0, sz * uv_scale)],
        ),
        (
            side_material,
            (1.0, 0.0, 0.0),
            [(hx, -hy, hz), (hx, -hy, -hz), (hx, hy, -hz), (hx, hy, hz)],
            [(0.0, 0.0), (sz * uv_scale, 0.0), (sz * uv_scale, sy * uv_scale), (0.0, sy * uv_scale)],
        ),
        (
            side_material,
            (-1.0, 0.0, 0.0),
            [(-hx, -hy, -hz), (-hx, -hy, hz), (-hx, hy, hz), (-hx, hy, -hz)],
            [(0.0, 0.0), (sz * uv_scale, 0.0), (sz * uv_scale, sy * uv_scale), (0.0, sy * uv_scale)],
        ),
        (
            side_material,
            (0.0, 0.0, 1.0),
            [(-hx, -hy, hz), (hx, -hy, hz), (hx, hy, hz), (-hx, hy, hz)],
            [(0.0, 0.0), (sx * uv_scale, 0.0), (sx * uv_scale, sy * uv_scale), (0.0, sy * uv_scale)],
        ),
        (
            side_material,
            (0.0, 0.0, -1.0),
            [(hx, -hy, -hz), (-hx, -hy, -hz), (-hx, hy, -hz), (hx, hy, -hz)],
            [(0.0, 0.0), (sx * uv_scale, 0.0), (sx * uv_scale, sy * uv_scale), (0.0, sy * uv_scale)],
        ),
    ]
    for mat, normal, verts, uvs in faces:
        mesh.quad(mat, normal, *((v, uv) for v, uv in zip(verts, uvs)))
    return mesh


def _compile_elevator(
    idx: int,
    spec: dict[str, Any],
    out: Path,
    *,
    max_sector: int,
    marker_written: list[bool],
) -> tuple[list[dict[str, Any]], dict[str, Any], dict[str, Any]]:
    defaults = script_rules()['physics_elevator_defaults']
    raw_id = spec.get('id') or f'elevator_{idx + 1:02d}'
    stem = _sanitize_name(str(raw_id), f'elevator_{idx + 1:02d}')
    pos = spec.get('position')
    if not isinstance(pos, (list, tuple)) or len(pos) != 3:
        raise ValueError(f'elevator {raw_id!r}: position must be a 3-element [x, y_top, z] vector')
    x, y_top, z = float(pos[0]), float(pos[1]), float(pos[2])

    size = spec.get('size', defaults['platform_size'])
    if not isinstance(size, (list, tuple)) or len(size) != 3:
        raise ValueError(f'elevator {raw_id!r}: size must be [sx, sy, sz]')
    sx, sy, sz = float(size[0]), float(size[1]), float(size[2])
    if sx <= 0 or sy <= 0 or sz <= 0:
        raise ValueError(f'elevator {raw_id!r}: size components must be positive')

    yaw = float(spec.get('yaw', 0.0)) % 360
    sector = spec.get('sector')
    if sector is not None:
        if type(sector) is not int or not 0 <= sector <= max_sector:
            raise ValueError(
                f'elevator {raw_id!r}: sector must be 0/null or an integer in 1..{max_sector}'
            )
        if sector == 0:
            sector = None

    top_mat = str(spec.get('material') or defaults['platform_material'])
    side_mat = str(spec.get('side_material') or defaults['platform_side_material'])
    wall_mat = str(spec.get('guide_wall_material') or defaults['guide_wall_material'])

    y_center = y_top - sy / 2.0
    timing = elevator_timing(spec)
    rise = timing['rise']

    plat_name = str(spec.get('platform_name') or f'Elev_{stem}_Platform')
    anc_name = f'Elev_{stem}_Anchor'
    ax0_name = f'Elev_{stem}_Axis0'
    ax1_name = f'Elev_{stem}_Axis1'

    plat_obj = f'elev_{stem}_platform.obj'
    _box_mesh(sx, sy, sz, top_mat, side_mat).write(out / plat_obj)

    marker_obj = 'elev_marker.obj'
    if not marker_written[0]:
        _box_mesh(1.0, 1.0, 1.0, side_mat, side_mat).write(out / marker_obj)
        marker_written[0] = True

    objects: list[dict[str, Any]] = [
        {
            'name': plat_name,
            'obj': plat_obj,
            'position': [x, y_center, z],
            'groups': [],
            'visible': True,
            'turn': yaw,
            'materials': [top_mat, side_mat],
        },
        {
            'name': anc_name,
            'obj': marker_obj,
            'position': [x, y_center - sy - 1.0, z],
            'groups': [],
            'visible': False,
            'turn': 0.0,
            'materials': [side_mat],
        },
        {
            'name': ax0_name,
            'obj': marker_obj,
            'position': [x, y_center, z],
            'groups': [],
            'visible': False,
            'turn': 0.0,
            'materials': [side_mat],
        },
        {
            'name': ax1_name,
            'obj': marker_obj,
            'position': [x, y_center + rise, z],
            'groups': [],
            'visible': False,
            'turn': 0.0,
            'materials': [side_mat],
        },
    ]

    raw_walls = spec.get('guide_walls', [])
    if raw_walls:
        if not isinstance(raw_walls, list):
            raise ValueError(f'elevator {raw_id!r}: guide_walls must be a list of side names')
        wall_t = float(spec.get('guide_wall_thickness', defaults['guide_wall_thickness']))
        wall_clear = float(spec.get('guide_wall_clearance', defaults['guide_wall_clearance']))
        wall_h = float(spec.get('guide_wall_height', rise + sy + 1.5))
        wall_y = (y_top - sy) + wall_h / 2.0
        for w_idx, raw_side in enumerate(raw_walls):
            side = _ELEV_WALL_SIDE_ALIASES.get(str(raw_side).strip().lower())
            if side is None:
                raise ValueError(
                    f'elevator {raw_id!r}: unknown guide_wall side {raw_side!r}; '
                    f'expected one of {sorted(_ELEV_WALL_SIDE_ALIASES)}'
                )
            if side in ('+x', '-x'):
                sign = 1.0 if side == '+x' else -1.0
                local_dx = sign * (sx / 2.0 + wall_clear + wall_t / 2.0)
                local_dz = 0.0
                wsx, wsy, wsz = wall_t, wall_h, sz + 2.0 * (wall_clear + wall_t)
            else:
                sign = 1.0 if side == '+z' else -1.0
                local_dx = 0.0
                local_dz = sign * (sz / 2.0 + wall_clear + wall_t / 2.0)
                wsx, wsy, wsz = sx + 2.0 * (wall_clear + wall_t), wall_h, wall_t
            wx, _, wz = v_turn_y((local_dx, 0.0, local_dz), yaw)
            wall_obj = f'elev_{stem}_wall_{w_idx}.obj'
            _box_mesh(wsx, wsy, wsz, wall_mat, wall_mat).write(out / wall_obj)
            objects.append(
                {
                    'name': f'Elev_{stem}_Guide_{w_idx + 1:02d}',
                    'obj': wall_obj,
                    'position': [x + wx, wall_y, z + wz],
                    'groups': list(RAILING_GROUPS),
                    'visible': True,
                    'turn': yaw,
                    'materials': [wall_mat],
                }
            )

    # Register exact vertical shaft keepout for Phase 2B layered fall zones.
    rad = math.radians(yaw)
    hx_world = 0.5 * (abs(sx * math.cos(rad)) + abs(sz * math.sin(rad)))
    hz_world = 0.5 * (abs(sx * math.sin(rad)) + abs(sz * math.cos(rad)))
    ball_pad = BALL_RADIUS * math.sqrt(3.0) + 0.5
    corridor = {
        'id': f'elevator:{raw_id}',
        'kind': 'physics_elevator',
        'owner': plat_name,
        'box': (
            x - hx_world - ball_pad,
            x + hx_world + ball_pad,
            y_top - sy - 1.0,
            y_top + rise + 2.0 * BALL_RADIUS + 2.0,
            z - hz_world - ball_pad,
            z + hz_world + ball_pad,
        ),
    }

    script_entry: dict[str, Any] = {
        'id': str(raw_id),
        'kind': 'physics_elevator',
        'script_name': str(spec.get('script_name') or f'Elev_{stem}'),
        'platform': plat_name,
        'anchor': anc_name,
        'axis_start': ax0_name,
        'axis_end': ax1_name,
        'rest_position': [x, y_center, z],
        'top_surface_bottom_y': y_top,
        'top_surface_top_y': y_top + rise,
        'yaw': yaw,
        'sector': sector,
        'rise': rise,
        'mass': timing['mass'],
        'friction': timing['friction'],
        'elasticity': timing['elasticity'],
        'linear_damping': timing['linear_damping'],
        'rot_damping': timing['rot_damping'],
        'up_force': timing['up_force'],
        'bottom_dwell_ms': timing['bottom_dwell_ms'],
        'ascent_ms': timing['ascent_ms'],
        'top_dwell_ms': timing['top_dwell_ms'],
        'descent_ms': timing['descent_ms'],
        'initial_delay_ms': timing['initial_delay_ms'],
    }
    return objects, script_entry, corridor


@dataclass
class _RouteScriptState:
    out: Path
    max_sector: int
    marker_written: list[bool]
    elevators_offset: int
    prepared: PreparedScripts
    known_objects: dict[str, dict[str, Any]]


def _compile_visual_entry(
    idx: int, entry: dict[str, Any], state: _RouteScriptState, *, fill_center: bool = False
) -> dict[str, Any]:
    kind = str(entry['kind'])
    target = str(entry.get('target') or '')
    if not target:
        raise ValueError(f'route.scripts[{idx}] ({kind}) requires target object name')
    if state.known_objects and target not in state.known_objects:
        raise ValueError(f'route.scripts[{idx}] targets unknown level object {target!r}')
    if fill_center and entry.get('center') is None and entry.get('origin') is None:
        if target in state.known_objects:
            t_obj = state.known_objects[target]
            pos = (t_obj.get('transform') or {}).get('position') or t_obj.get('position')
            if pos is not None:
                entry['center'] = list(pos)
    return entry


@ROUTE_SCRIPT_COMPILERS.decorator('latch')
def _compile_latch(idx, entry, state):
    schedule = latch_schedule(entry)
    if schedule['sector'] > state.max_sector:
        raise ValueError(f'Latch {idx}: sector outside route')
    known = state.known_objects
    for sensor in schedule['sensors']:
        for key in ('socket', 'body'):
            name = sensor[key]
            if key == 'body' and name in ('Ball_Wood', 'Ball_Paper', 'Ball_Stone'):
                continue
            if name not in known:
                raise ValueError(f'Latch {idx}: unknown sensor object {name}')
    for move in schedule['moves']:
        name = move['target']
        if name not in known:
            raise ValueError(f'Latch {idx}: unknown move target {name}')
        obj = known[name]
        if any(g.startswith('Phys_') for g in obj.get('groups', [])):
            raise ValueError(f'Latch {idx}: use collision=none and solid for {name}')
        position = obj.get('transform', {}).get('position', obj.get('position'))
        if position is not None and math.dist(position, move['from']) > 0.0001:
            raise ValueError(f'Latch {idx}: {name} move must start at its authored position')
    return schedule


@ROUTE_SCRIPT_COMPILERS.decorator('physics_elevator')
def _compile_elevator_script_entry(
    idx: int, entry: dict[str, Any], state: _RouteScriptState
) -> dict[str, Any]:
    if 'platform' not in entry and 'position' in entry:
        objs, compiled, corridor = _compile_elevator(
            state.elevators_offset + idx,
            entry,
            state.out,
            max_sector=state.max_sector,
            marker_written=state.marker_written,
        )
        state.prepared.objects.extend(objs)
        state.prepared.vertical_corridors.append(corridor)
        for obj in objs:
            state.known_objects[obj['name']] = obj
        return compiled
    return entry


for _visual_kind in VISUAL_SCRIPT_KINDS:
    ROUTE_SCRIPT_COMPILERS.register(
        _visual_kind,
        (
            lambda idx, entry, state, _fill=(_visual_kind == 'bob'): _compile_visual_entry(
                idx, entry, state, fill_center=_fill
            )
        ),
    )


def prepare_scripts(
    route: dict[str, Any],
    layout,
    out: Path,
    *,
    manifest_objects: list[dict[str, Any]] | None = None,
) -> PreparedScripts:
    """Compile route['scripts'] and route['elevators'] into assets + scripts.json."""
    raw_scripts = route.get('scripts')
    raw_elevators = route.get('elevators')
    if not raw_scripts and not raw_elevators:
        return PreparedScripts()

    dispatcher_name = str(route.get('script_dispatcher') or 'Script_Dispatcher')
    script_items: list[dict[str, Any]] = []
    if isinstance(raw_scripts, dict):
        extra = set(raw_scripts) - {'dispatcher_name', 'items'}
        if extra:
            raise ValueError(
                f'route.scripts object accepts dispatcher_name and items only: {sorted(extra)}'
            )
        if raw_scripts.get('dispatcher_name'):
            dispatcher_name = str(raw_scripts['dispatcher_name'])
        items_val = raw_scripts.get('items', [])
        if not isinstance(items_val, list):
            raise ValueError('route.scripts.items must be a list')
        script_items = list(items_val)
    elif isinstance(raw_scripts, list):
        script_items = list(raw_scripts)
    elif raw_scripts is not None:
        raise ValueError('route.scripts must be a list or {dispatcher_name, items} object')

    elevators_list: list[dict[str, Any]] = []
    if raw_elevators is not None:
        if not isinstance(raw_elevators, list):
            raise ValueError('route.elevators must be a list')
        elevators_list = list(raw_elevators)

    prepared = PreparedScripts()
    compiled_entries: list[dict[str, Any]] = []
    schedules: list[dict[str, Any]] = []
    max_sector = max(1, len(getattr(layout, 'sectors', []) or [None]))
    marker_written = [False]
    seen_script_names: set[str] = set()
    seen_ids: set[str] = set()

    def _register_entry(entry: dict[str, Any]) -> None:
        sname = default_script_name(entry)
        if sname in seen_script_names:
            raise ValueError(f'duplicate script_name {sname!r} across scripts/elevators')
        seen_script_names.add(sname)
        raw_eid = entry.get('id')
        if raw_eid is not None:
            eid = str(raw_eid)
            if eid in seen_ids:
                raise ValueError(f'duplicate script/elevator id {eid!r}')
            seen_ids.add(eid)
        compiled_entries.append(entry)
        schedules.append(compile_keyframe_schedule(entry))

    for idx, elev in enumerate(elevators_list):
        if not isinstance(elev, dict):
            raise ValueError(f'route.elevators[{idx}] must be an object')
        objs, entry, corridor = _compile_elevator(
            idx, elev, out, max_sector=max_sector, marker_written=marker_written
        )
        prepared.objects.extend(objs)
        prepared.vertical_corridors.append(corridor)
        _register_entry(entry)

    known_objects = {obj['name']: obj for obj in (manifest_objects or ())}
    for obj in prepared.objects:
        known_objects[obj['name']] = obj

    state = _RouteScriptState(
        out=out,
        max_sector=max_sector,
        marker_written=marker_written,
        elevators_offset=len(elevators_list),
        prepared=prepared,
        known_objects=known_objects,
    )

    for idx, item in enumerate(script_items):
        if not isinstance(item, dict):
            raise ValueError(f'route.scripts[{idx}] must be an object')
        kind = str(item.get('kind') or '')
        if kind not in ROUTE_SCRIPT_COMPILERS:
            raise ValueError(
                f'route.scripts[{idx}].kind={kind!r} unsupported; '
                f'expected one of {list(SCRIPT_EMITTERS.names())}'
            )
        entry = ROUTE_SCRIPT_COMPILERS.get(kind)(idx, dict(item), state)
        _register_entry(entry)

    drivers = {}
    for entry in compiled_entries:
        if entry['kind'] == 'latch':
            for move in entry['moves']:
                name = move['target']
                if name in drivers:
                    raise ValueError(f'Multiple latches drive {name!r}')
                drivers[name] = entry['id']
    for entry in compiled_entries:
        if entry['kind'] in VISUAL_SCRIPT_KINDS and entry.get('target') in drivers:
            raise ValueError(f"Visual script also drives latch target {entry['target']!r}")
    if compiled_entries:
        prepared.scripts_doc = {
            'schema_version': 1,
            'dispatcher_name': dispatcher_name,
            'scripts': compiled_entries,
        }
        prepared.keyframes_doc = {
            'schema_version': 1,
            'dispatcher_name': dispatcher_name,
            'schedules': schedules,
        }
    return prepared
