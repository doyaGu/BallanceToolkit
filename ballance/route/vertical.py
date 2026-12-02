"""Phase 2B vertical 3D route primitives: fan_shaft, bidirectional helix,
switchback tower, and controlled drop_shaft with scoped passage corridors.

Each primitive keeps explicit port heights, independent Floors grids per deck
(avoiding same-XZ single-grid collisions), per-turn / per-pair vertical
clearance validation, and scoped vertical corridor registrations consumed by
both clashes.py and the timing-budgeted layered death-zone engine.
"""

from __future__ import annotations

import math
from typing import TYPE_CHECKING, Any

from ..core.geometry import at, back_of, left_of, rect, right_of, side_of
from ..core.path import number
from ..game.measures import (
    BALL_RADIUS,
    CLASH_HEADROOM,
    CLASH_RAIL_ROOM,
    ELEMENT_LIFT,
    FAN_BELOW,
    FAN_REACH,
    PILLAR_INSET,
    RAILING_ARM,
)
from ..kit.floors import CELL, NARROW, RISE, WALL
from ..kit.rails import GAUGE, TUBE

if TYPE_CHECKING:
    from .layout import Layout, Sector, Track

KINDS = ('fan_shaft', 'helix', 'switchback', 'drop_shaft')

MIN_OUTLET_SEPARATION = WALL + CLASH_HEADROOM  # 9.5u vertical doorway clearance on same side


def _validate_grid_dim(value: Any, name: str, minimum: float = CELL) -> float:
    val = number(value, name)
    if val < minimum - 1e-6:
        raise ValueError(f'{name} must be >= {minimum:g}, got {val:g}')
    if abs(val / CELL - round(val / CELL)) > 1e-6:
        raise ValueError(f'{name} ({val:g}) must be a multiple of {CELL:g}')
    return val


def lay_fan_shaft(
    layout: Layout,
    sector: int,
    part: Sector,
    piece: dict,
    track: Track,
) -> tuple[float, float, float]:
    """{"fan_shaft": {"area": [along, across], "rise": dy, "fan_at": [a, c],
    "railings": bool}, "exit": "straight"|"left"|"right", "branches": [...]}

    Multi-outlet vertical fan shaft:
      - Each outlet (main exit and every branch) binds its exact world height
        `h + rise` and its own independent Floors grid when `rise > 0`.
      - Outlets on the same side must separate vertically by >= WALL + CLASH_HEADROOM.
      - Registers an ascending wind-column corridor in `layout.vertical_corridors`.
    """
    from .pieces import lay_corner_railing

    raw_spec = piece['fan_shaft']
    if isinstance(raw_spec, (int, float)) and not isinstance(raw_spec, bool):
        spec: dict[str, Any] = {'rise': float(raw_spec)}
    elif isinstance(raw_spec, dict):
        spec = raw_spec
    else:
        raise ValueError('fan_shaft must be an object or numeric rise')

    allowed = {'area', 'rise', 'fan_at', 'railings'}
    extra_keys = set(spec) - allowed
    if extra_keys:
        raise ValueError(f'unknown fan_shaft options: {sorted(extra_keys)}')

    area_dim = spec.get('area', [15.0, 15.0])
    if not isinstance(area_dim, (list, tuple)) or len(area_dim) != 2:
        raise ValueError('fan_shaft.area needs [along, across]')
    along = _validate_grid_dim(area_dim[0], 'fan_shaft.area[0]', minimum=2 * NARROW)
    across = _validate_grid_dim(area_dim[1], 'fan_shaft.area[1]', minimum=2 * NARROW)

    exit_rise = number(spec.get('rise', 0.0), 'fan_shaft.rise')
    if not 0.0 <= exit_rise <= FAN_REACH:
        raise ValueError(f'fan_shaft.rise ({exit_rise:g}) must be in [0, {FAN_REACH:g}]')

    fan_at = spec.get('fan_at', [along / 2.0, 0.0])
    if not isinstance(fan_at, (list, tuple)) or len(fan_at) != 2:
        raise ValueError('fan_shaft.fan_at needs [along, across]')
    fa, fc = number(fan_at[0], 'fan_shaft.fan_at[0]'), number(fan_at[1], 'fan_shaft.fan_at[1]')
    if not (CELL + NARROW / 2 <= fa <= along - CELL - NARROW / 2 and abs(fc) <= across / 2 - CELL - NARROW / 2):
        raise ValueError('fan_shaft.fan_at must leave a 2.5u border around the 5x5 fan housing')

    exit_side = piece.get('exit', 'straight')
    p, d, h = track.p, track.d, track.h
    if track.floor == 'fall':
        layout.floors = part.grid(p)
    base_floors = layout.floors
    base_floors.area(*rect(p, d, along, across), h)
    track.element_floors = base_floors

    # Carve fan housing and place native P_Modul_18 fan.
    fx, fz = at(p, d, fa, fc)
    base_floors.hole(fx - NARROW / 2, fz - NARROW / 2, fx + NARROW / 2, fz + NARROW / 2)
    layout.housings.append((sector, [fx, h - FAN_BELOW, fz]))
    layout.elements.append(('P_Modul_18', sector, [fx, h + ELEMENT_LIFT['P_Modul_18'], fz]))

    if spec.get('railings'):
        if min(along, across) < 2 * RAILING_ARM + NARROW - 1e-6:
            raise ValueError(
                f'a fan_shaft with railings needs at least {2 * RAILING_ARM + NARROW:g} across'
            )
        for a, c in ((0.0, -1), (0.0, 1), (along, -1), (along, 1)):
            into_along = d if a == 0.0 else back_of(d)
            into_across = right_of(d) if c < 0 else left_of(d)
            lay_corner_railing(
                layout,
                sector,
                part,
                at(p, d, a, c * across / 2),
                (into_along, into_across),
                h + RISE,
            )

    for a in (PILLAR_INSET, along - PILLAR_INSET):
        for c in (-across / 2 + PILLAR_INSET, across / 2 - PILLAR_INSET):
            px, pz = at(p, d, a, c)
            layout.pillars.append([px, h + RISE - WALL, pz])

    middle = at(p, d, along / 2.0)
    sides = {
        'straight': (at(p, d, along), d),
        'left': (at(middle, left_of(d), across / 2.0), left_of(d)),
        'right': (at(middle, right_of(d), across / 2.0), right_of(d)),
    }
    if exit_side not in sides:
        raise ValueError(f'fan_shaft exit must be straight, left or right, not {exit_side!r}')

    # Track per-side outlet heights so stacked outlets on the same side never collide.
    side_heights: dict[str, list[float]] = {exit_side: [exit_rise]}
    max_rise = exit_rise

    branches = piece.get('branches', [])
    for branch in branches:
        side = branch.get('side')
        if side not in sides:
            raise ValueError(f'fan_shaft branch side must be straight, left or right, not {side!r}')
        if 'rise' not in branch:
            if exit_rise > 0.0 or side == exit_side:
                raise ValueError(
                    f'fan_shaft branch on side {side!r} must specify explicit "rise" in [0, {FAN_REACH:g}]'
                )
            br_rise = 0.0
        else:
            br_rise = number(branch['rise'], 'fan_shaft branch rise')
        if not 0.0 <= br_rise <= FAN_REACH:
            raise ValueError(
                f'fan_shaft branch rise ({br_rise:g}) must be in [0, {FAN_REACH:g}]'
            )
        for existing_h in side_heights.get(side, []):
            if abs(br_rise - existing_h) < MIN_OUTLET_SEPARATION - 1e-6:
                raise ValueError(
                    f'fan_shaft outlets on side {side!r} at rise={existing_h:g} and rise={br_rise:g} '
                    f'are closer than required vertical doorway clearance {MIN_OUTLET_SEPARATION:g}u'
                )
        side_heights.setdefault(side, []).append(br_rise)
        max_rise = max(max_rise, br_rise)

        req_ball = branch.get('ball_kind')
        if br_rise > 0.0 and req_ball is not None and str(req_ball).capitalize() != 'Paper':
            raise ValueError(
                f'fan_shaft upward branch (rise={br_rise:g}) requires Paper ball, got {req_ball!r}'
            )

        exit_p, exit_d = sides[side]
        # Rising outlets ALWAYS bind their own independent Floors grid at exact height h + br_rise!
        br_floors = part.grid(exit_p) if br_rise > 0.0 else base_floors
        # Record fan hover point without mutating caller's branch dict.
        if br_rise > 0.0:
            layout._fan_hovers[id(branch)] = [
                round(fx, 4),
                round(h + br_rise + RISE + 1.0, 4),
                round(fz, 4),
            ]
        track.forks.append((exit_p, exit_d, h + br_rise, br_floors, branch, 'area'))

    if max_rise <= 0.0:
        raise ValueError('fan_shaft requires at least one outlet (main or branch) with rise > 0')

    if exit_rise > 0.0 and layout.last_ball != 'Paper':
        layout.warn(
            "only a paper ball rides a fan_shaft's wind; the ball reaches it as "
            f'{layout.last_ball.lower()}'
        )

    if 'name' in piece:
        free_sides = [place for s, place in sides.items() if s not in side_heights]
        layout.name_node(piece['name'], base_floors, h, free_sides)

    # Register ascending wind-column keepout corridor covering the full fan_shaft
    # area so Paper drifting toward any rising outlet never clips an inter-layer slab.
    ax0, az0, ax1, az1 = rect(p, d, along, across)
    sx0, sx1 = min(ax0, ax1) - BALL_RADIUS, max(ax0, ax1) + BALL_RADIUS
    sz0, sz1 = min(az0, az1) - BALL_RADIUS, max(az0, az1) + BALL_RADIUS
    origin_id = piece.origin.entity_id if getattr(piece, 'origin', None) else f'sector/{sector}/fan_shaft'
    layout.vertical_corridors.append(
        {
            'id': f'{origin_id}:wind',
            'kind': 'fan_shaft',
            'owner': origin_id,
            'sector': sector,
            'box': (
                sx0,
                sx1,
                h - 1.0,
                h + max_rise + RISE + 2.0 * BALL_RADIUS + 2.0,
                sz0,
                sz1,
            ),
            'base_y': h,
            'top_y': h + max_rise,
        }
    )

    track.p, track.d = sides[exit_side]
    if exit_rise > 0.0:
        layout.points.append([fx, fz, h + exit_rise + RISE + 1.0])
        track.h = h + exit_rise
        layout.floors = part.grid(track.p)
    else:
        layout.points.append(list(middle))
    layout.points.append(list(track.p))
    track.floor = 'area'
    return h, h, along


def lay_helix(
    layout: Layout,
    sector: int,
    part: Sector,
    piece: dict,
    track: Track,
) -> None:
    """{"helix": {"radius": R, "turns": N, "pitch": P (or "rise": total_dy),
    "direction": "right"|"left", "surface": "floor"|"rail", ...}}

    Bidirectional 3D helical ramp/rail tower built on core/path.py multi-turn
    arcs. Validates per-turn pitch (NOT total dy!) against slab depth +
    ball headroom, and records swept vertical corridor segments.
    """
    from . import freeform

    spec = piece['helix']
    if not isinstance(spec, dict):
        raise ValueError('helix must be an object')
    allowed = {
        'radius',
        'turns',
        'pitch',
        'rise',
        'direction',
        'surface',
        'width',
        'section',
        'depth',
        'bank',
        'gauge',
        'tube_radius',
        'step',
        'tolerance',
        'validate_pitch',
    }
    extra_keys = set(spec) - allowed
    if extra_keys:
        raise ValueError(f'unknown helix options: {sorted(extra_keys)}')

    radius = number(spec.get('radius'), 'helix.radius')
    turns = number(spec.get('turns'), 'helix.turns')
    if radius <= 0.0:
        raise ValueError('helix.radius must be positive')
    if not 0.25 <= turns <= 4.0:
        raise ValueError('helix.turns must be within 0.25..4.0')

    has_pitch = 'pitch' in spec
    has_rise = 'rise' in spec
    if has_pitch == has_rise:
        raise ValueError('helix requires exactly one of "pitch" (per turn) or "rise" (total)')
    if has_pitch:
        pitch = number(spec['pitch'], 'helix.pitch')
        total_rise = pitch * turns
    else:
        total_rise = number(spec['rise'], 'helix.rise')
        pitch = total_rise / turns

    direction = spec.get('direction', 'right')
    if direction not in ('left', 'right'):
        raise ValueError('helix.direction must be "left" or "right"')

    surface = spec.get('surface', 'floor')
    if surface not in ('floor', 'rail'):
        raise ValueError('helix.surface must be "floor" or "rail"')

    width = number(spec.get('width', NARROW), 'helix.width')
    depth = number(spec.get('depth', WALL), 'helix.depth')
    sec_kind = spec.get('section', 'v')
    tube_radius = number(spec.get('tube_radius', TUBE), 'helix.tube_radius')
    validate_pitch = bool(spec.get('validate_pitch', True))

    if turns >= 0.75 and validate_pitch:
        if surface == 'floor':
            sec_rise = RISE if sec_kind == 'v' else 0.0
            min_pitch = depth + sec_rise + CLASH_HEADROOM
            if abs(pitch) < min_pitch - 1e-6:
                raise ValueError(
                    f'helix per-turn pitch {abs(pitch):.2f}u is below required vertical clearance '
                    f'{min_pitch:.2f}u (depth={depth:.2f} + profile={sec_rise:.2f} + '
                    f'headroom={CLASH_HEADROOM:.2f})'
                )
        else:
            min_pitch = 2.0 * tube_radius + CLASH_RAIL_ROOM
            if abs(pitch) < min_pitch - 1e-6:
                raise ValueError(
                    f'rail helix per-turn pitch {abs(pitch):.2f}u is below required vertical clearance '
                    f'{min_pitch:.2f}u'
                )

    angle_deg = turns * 360.0 * (1.0 if direction == 'right' else -1.0)
    path_spec: dict[str, Any] = {
        'segments': [{'arc': {'radius': radius, 'angle': angle_deg, 'rise': total_rise}}],
        'step': number(spec.get('step', 2.0), 'helix.step'),
        'tolerance': number(spec.get('tolerance', 0.025), 'helix.tolerance'),
        'bank': spec.get('bank', 0.0),
    }
    if surface == 'floor':
        path_spec['width'] = width
        path_spec['section'] = sec_kind
        path_spec['depth'] = depth
        synth_key = 'floor_path'
    else:
        path_spec['gauge'] = number(spec.get('gauge', GAUGE), 'helix.gauge')
        path_spec['radius'] = tube_radius
        synth_key = 'rail_path'

    synth_piece: dict[str, Any] = {synth_key: path_spec}
    if 'elements' in piece:
        synth_piece['elements'] = piece['elements']
    if getattr(piece, 'origin', None) is not None:
        from .identity import Piece as OriginPiece

        synth_piece = OriginPiece(synth_piece, piece.origin)

    start_p, start_h, start_d = track.p, track.h, track.d
    freeform.lay_path(layout, sector, part, synth_piece, track)

    # Register conservative swept bounding box of the helix as a continuous legal corridor.
    sign = 1.0 if direction == 'right' else -1.0
    right_vec = right_of(start_d)
    cx = start_p[0] + sign * radius * right_vec[0]
    cz = start_p[1] + sign * radius * right_vec[1]
    pad = radius + (width / 2.0 if surface == 'floor' else GAUGE / 2.0) + BALL_RADIUS
    y_lo = min(start_h, track.h) - 1.0
    y_hi = max(start_h, track.h) + RISE + 2.0 * BALL_RADIUS + 2.0
    origin_id = piece.origin.entity_id if getattr(piece, 'origin', None) else f'sector/{sector}/helix'
    layout.vertical_corridors.append(
        {
            'id': f'{origin_id}:helix',
            'kind': 'helix',
            'owner': origin_id,
            'sector': sector,
            'box': (cx - pad, cx + pad, y_lo, y_hi, cz - pad, cz + pad),
            'base_y': min(start_h, track.h),
            'top_y': max(start_h, track.h),
            'pitch': pitch,
            'turns': turns,
            'surface': surface,
        }
    )


def lay_switchback(
    layout: Layout,
    sector: int,
    part: Sector,
    piece: dict,
    track: Track,
) -> tuple[float, float, float]:
    """{"switchback": {"legs": K, "leg_length": L, "leg_rise": dy,
    "turn": "right"|"left", "gap": G, "width": "narrow"|"wide", "railings": bool}}

    Bidirectional folded climbing/descending ramp tower:
      - Runs K straight sloped legs connected by flat 180-degree turnarounds.
      - Allocates a fresh Floors grid after each 180-degree turnaround so
        vertically stacked legs (Leg k+2 over Leg k) never collide on one grid.
      - Validates per-pair vertical clearance `2 * abs(leg_rise) >= WALL + RISE + CLASH_HEADROOM`
        when legs stack vertically (legs >= 3).
    """
    from .pieces import WIDTHS, lay_road, lay_turn

    spec = piece['switchback']
    if not isinstance(spec, dict):
        raise ValueError('switchback must be an object')
    allowed = {'legs', 'leg_length', 'leg_rise', 'turn', 'gap', 'width', 'railings', 'validate_clearance'}
    extra_keys = set(spec) - allowed
    if extra_keys:
        raise ValueError(f'unknown switchback options: {sorted(extra_keys)}')

    legs = spec.get('legs', 2)
    if type(legs) is not int or not 2 <= legs <= 8:
        raise ValueError('switchback.legs must be an integer in 2..8')
    leg_length = _validate_grid_dim(spec.get('leg_length', 25.0), 'switchback.leg_length', minimum=2 * NARROW)
    leg_rise = number(spec.get('leg_rise', 0.0), 'switchback.leg_rise')
    if abs(leg_rise) < 1e-6:
        raise ValueError('switchback.leg_rise must be non-zero')
    first_turn = spec.get('turn', 'right')
    if first_turn not in ('left', 'right'):
        raise ValueError('switchback.turn must be "left" or "right"')
    gap = _validate_grid_dim(spec.get('gap', NARROW), 'switchback.gap', minimum=0.0)
    width_name = spec.get('width', 'narrow')
    if width_name not in WIDTHS:
        raise ValueError(f'switchback.width must be narrow or wide, not {width_name!r}')
    width = WIDTHS[width_name]
    railings = bool(spec.get('railings', False))
    validate_clearance = bool(spec.get('validate_clearance', True))

    if legs >= 3 and validate_clearance:
        min_pair_sep = WALL + RISE + CLASH_HEADROOM
        if 2.0 * abs(leg_rise) < min_pair_sep - 1e-6:
            raise ValueError(
                f'switchback stacked pair clearance {2.0 * abs(leg_rise):.2f}u '
                f'(2 * |leg_rise|) < required {min_pair_sep:.2f}u'
            )

    if abs(track.width - width) > 1e-6:
        raise ValueError(
            f'switchback width ({width_name}={width:g}) must match incoming track width ({track.width:g})'
        )

    start_h = track.h
    opposite = {'left': 'right', 'right': 'left'}
    xs: list[float] = [track.p[0]]
    zs: list[float] = [track.p[1]]
    ys: list[float] = [track.h]

    for leg_idx in range(legs):
        # Allocate fresh grid for every stacked leg (leg_idx >= 1) so overlapping
        # XZ footprints at different elevations stay isolated on distinct grids!
        if leg_idx >= 1:
            layout.floors = part.grid(track.p)
            layout.open(layout.floors, track.p, track.d, width)

        road_piece: dict[str, Any] = {
            'road': leg_length,
            'width': width_name,
            'drop': -leg_rise,  # lay_road subtracts drop -> rises by +leg_rise
        }
        if railings and width == NARROW:
            road_piece['railings'] = 'both'
        lay_road(layout, sector, part, road_piece, track)
        xs.append(track.p[0])
        zs.append(track.p[1])
        ys.append(track.h)

        if leg_idx + 1 < legs:
            # Keep the same turn hand so Leg k+2 coils back directly over Leg k (compact stacked tower).
            turn_dir = first_turn
            t1: dict[str, Any] = {'turn': turn_dir}
            if railings and width == NARROW:
                t1['railing'] = True
            lay_turn(layout, sector, part, t1, track)
            xs.append(track.p[0])
            zs.append(track.p[1])
            if gap > 0.0:
                connector: dict[str, Any] = {'road': gap, 'width': width_name}
                if railings and width == NARROW:
                    connector['railings'] = 'both'
                lay_road(layout, sector, part, connector, track)
                xs.append(track.p[0])
                zs.append(track.p[1])
            t2: dict[str, Any] = {'turn': turn_dir}
            if railings and width == NARROW:
                t2['railing'] = True
            lay_turn(layout, sector, part, t2, track)
            xs.append(track.p[0])
            zs.append(track.p[1])
            # Open the exit of the turnaround grid so the next leg's fresh grid joins flush.
            layout.open(layout.floors, track.p, track.d, width)

    origin_id = (
        piece.origin.entity_id if getattr(piece, 'origin', None) else f'sector/{sector}/switchback'
    )
    pad = width / 2.0 + BALL_RADIUS
    layout.vertical_corridors.append(
        {
            'id': f'{origin_id}:switchback',
            'kind': 'switchback',
            'owner': origin_id,
            'sector': sector,
            'box': (
                min(xs) - pad,
                max(xs) + pad,
                min(ys) - 1.0,
                max(ys) + RISE + 2.0 * BALL_RADIUS + 2.0,
                min(zs) - pad,
                max(zs) + pad,
            ),
            'base_y': min(ys),
            'top_y': max(ys),
            'legs': legs,
            'leg_rise': leg_rise,
        }
    )
    return start_h, track.h, leg_length


def lay_drop_shaft(
    layout: Layout,
    sector: int,
    part: Sector,
    piece: dict,
    track: Track,
) -> tuple[float, float, float]:
    """{"drop_shaft": {"drop": dy, "lip": L_lip, "gap": G_horiz,
    "landing": [along, across], "landing_radius": R, "shaft_walls": "none"|"sides"},
    "exit": "straight"|"left"|"right"}

    Controlled vertical drop shaft:
      - Lays upper open-ended release lip on current grid (optional side railings).
      - Allocates a fresh Floors grid for the lower landing area at `h - drop`.
      - Auto-registers a SCOPED `landing` passage (release lip -> flight corridor ->
        lower landing disc) in `layout.auto_passages` and `layout.vertical_corridors`.
      - Records ONLY the exact `(release_grid, landing_grid)` pair as exempt from
        inter-grid lip/landing overlap — never exempting shaft roofs, walls, or bypasses!
    """
    from .pieces import lay_area, lay_road

    spec = piece['drop_shaft']
    if not isinstance(spec, dict):
        raise ValueError('drop_shaft must be an object')
    allowed = {'drop', 'lip', 'gap', 'landing', 'landing_radius', 'shaft_walls'}
    extra_keys = set(spec) - allowed
    if extra_keys:
        raise ValueError(f'unknown drop_shaft options: {sorted(extra_keys)}')

    drop = number(spec.get('drop'), 'drop_shaft.drop')
    if not 3.0 <= drop <= 60.0:
        raise ValueError(f'drop_shaft.drop ({drop:g}) must be within 3..60')
    lip_len = _validate_grid_dim(spec.get('lip', NARROW), 'drop_shaft.lip', minimum=CELL)
    horiz_gap = _validate_grid_dim(spec.get('gap', 0.0), 'drop_shaft.gap', minimum=0.0)
    landing_dim = spec.get('landing', [15.0, 15.0])
    if not isinstance(landing_dim, (list, tuple)) or len(landing_dim) != 2:
        raise ValueError('drop_shaft.landing needs [along, across]')
    land_along = _validate_grid_dim(landing_dim[0], 'drop_shaft.landing[0]', minimum=2 * NARROW)
    land_across = _validate_grid_dim(landing_dim[1], 'drop_shaft.landing[1]', minimum=2 * NARROW)
    landing_radius = number(spec.get('landing_radius', 4.5), 'drop_shaft.landing_radius')
    if not 1.0 <= landing_radius <= min(land_along, land_across) / 2.0:
        raise ValueError('drop_shaft.landing_radius must fit inside landing area')
    shaft_walls = spec.get('shaft_walls', 'none')
    if shaft_walls not in ('none', 'sides'):
        raise ValueError('drop_shaft.shaft_walls must be "none" or "sides"')

    if track.run is not None:
        raise ValueError('drop_shaft starts from a floor road or area, not an active rail')

    origin_id = (
        piece.origin.entity_id if getattr(piece, 'origin', None) else f'sector/{sector}/drop_shaft'
    )
    entry_p, entry_d, entry_h = track.p, track.d, track.h
    width = track.width

    # 1. Lay upper release lip road and open its drop edge cleanly (no rim lip!).
    lip_grid = layout.floors
    lip_piece: dict[str, Any] = {
        'road': lip_len,
        'width': 'wide' if width > NARROW + 1e-6 else 'narrow',
    }
    if shaft_walls == 'sides' and width == NARROW:
        lip_piece['railings'] = 'both'
    lay_road(layout, sector, part, lip_piece, track)
    lip_end_p = track.p
    layout.open(lip_grid, lip_end_p, entry_d, width)

    # 2. Drop vertically onto a brand-new Floors grid at h - drop.
    land_start_p = at(lip_end_p, entry_d, horiz_gap)
    land_h = entry_h - drop
    landing_grid = part.grid(land_start_p)
    layout.floors = landing_grid
    track.p = land_start_p
    track.h = land_h
    track.floor = 'area'

    # Waypoint near the far center of the landing area so steering keeps the ball
    # centered along the shaft axis through free fall instead of swerving mid-air.
    drop_target = at(land_start_p, entry_d, land_along * 0.65)
    layout.points.append([drop_target[0], drop_target[1]])

    area_piece: dict[str, Any] = {
        'area': [land_along, land_across],
        'exit': piece.get('exit', 'straight'),
    }
    if 'name' in piece:
        area_piece['name'] = piece['name']
    if 'branches' in piece:
        area_piece['branches'] = piece['branches']
    lay_area(layout, sector, part, area_piece, track)

    # 3. Auto-register scoped landing passage in entry-frame local (forward, right, up).
    #    Points trace ball centre from release lip down to landing disc centre.
    drop_forward_lip = lip_len
    drop_forward_land = lip_len + horiz_gap + min(land_along / 2.0, max(3.5, landing_radius))
    # Entry pose in layout.entry_poses uses y = entry_h (floor inside); ball centre is +RISE + BALL_RADIUS.
    ball_top_up = RISE + BALL_RADIUS
    ball_bot_up = -drop + RISE + BALL_RADIUS
    mid_forward = drop_forward_lip + 0.65 * (drop_forward_land - drop_forward_lip)
    mid_up = ball_top_up - 0.35 * drop
    layout.auto_passages.append(
        {
            'id': f'{origin_id}:drop_corridor',
            'owner': origin_id,
            'kind': 'landing',
            'points': [
                [round(drop_forward_lip, 4), 0.0, round(ball_top_up, 4)],
                [round(mid_forward, 4), 0.0, round(mid_up, 4)],
                [round(drop_forward_land, 4), 0.0, round(ball_bot_up, 4)],
            ],
            'half_width': round(width / 2.0, 4),
            'landing_radius': round(landing_radius, 4),
        }
    )

    # 4. Record exact scoped grid exemption (ONLY lip_grid <-> landing_grid!) and tight corridor box.
    layout.scoped_grid_exemptions.add((id(lip_grid), id(landing_grid)))
    layout.scoped_grid_exemptions.add((id(landing_grid), id(lip_grid)))

    lip_x, lip_z = lip_end_p
    land_cx, land_cz = at(land_start_p, entry_d, land_along * 0.5)
    # Include rotated ball AABB padding (4.0u) around the landing radius so a ball
    # dropping cleanly inside the landing disc never grazes the carved slab boundary.
    pad = max(width / 2.0, landing_radius) + 4.0
    layout.vertical_corridors.append(
        {
            'id': f'{origin_id}:drop_shaft',
            'kind': 'drop_shaft',
            'owner': origin_id,
            'sector': sector,
            'box': (
                min(lip_x, land_cx) - pad,
                max(lip_x, land_cx) + pad,
                land_h - 1.0,
                entry_h + RISE + 2.0 * BALL_RADIUS + 1.5,
                min(lip_z, land_cz) - pad,
                max(lip_z, land_cz) + pad,
            ),
            'release_pos': [lip_x, entry_h + RISE, lip_z],
            'landing_center': [land_cx, land_h + RISE, land_cz],
            'landing_radius': landing_radius,
            'base_y': land_h,
            'top_y': entry_h,
        }
    )
    return land_h, land_h, land_along


VERTICAL_PIECES = {
    'fan_shaft': lay_fan_shaft,
    'helix': lay_helix,
    'switchback': lay_switchback,
    'drop_shaft': lay_drop_shaft,
}
