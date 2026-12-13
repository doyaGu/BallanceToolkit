"""Phase 2A route-state model, CP/finish proximity sweep scan, and routes_witness.json compiler.

Strictly separates:
  - `planned_probes`: deterministic compile-time probes derived from Layout
    (ordered 3D cross-sections, forbidden anti-aliasing sections, explicit
    RouteState tuples, and 4-class decoy contracts).
  - `observed_evidence`: always `null` at build time; populated only by
    `ballance.verify.routes` from real IVP runs bound to the finalized `.nmo`
    SHA-256 digest.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

from ..game.measures import (
    BALL_RADIUS,
    CP_TRIGGER_RADIUS,
    FINISH_TRIGGER_RADIUS,
    FIRST_RESET_ABOVE,
    RESET_ABOVE,
    ROAD_ABOVE_MARKER,
)
from .ir.specs import PIECE_CATALOG

PROXIMITY_SAFETY_MARGIN = 0.5


@dataclass(frozen=True)
class RouteState:
    """Explicit gameplay progression state separating spatial position from sector progress."""

    spatial_node: str
    active_sector: int
    next_cp: int | None
    active_pr: int
    ball_kind: str
    required_latches: tuple[str, ...] = ()

    def to_dict(self) -> dict[str, Any]:
        return {
            'spatial_node': self.spatial_node,
            'active_sector': self.active_sector,
            'next_cp': self.next_cp,
            'active_pr': self.active_pr,
            'ball_kind': self.ball_kind,
            'required_latches': list(self.required_latches),
        }


def _unit_xz(dx: float, dz: float) -> tuple[float, float]:
    length = math.hypot(dx, dz)
    if length <= 1e-9:
        return (1.0, 0.0)
    return (dx / length, dz / length)


def _lerp3(a: list[float], b: list[float], t: float) -> list[float]:
    return [
        round(a[0] + (b[0] - a[0]) * t, 4),
        round(a[1] + (b[1] - a[1]) * t, 4),
        round(a[2] + (b[2] - a[2]) * t, 4),
    ]


def _segment_point_distance_3d(a: list[float], b: list[float], p: list[float]) -> float:
    vx, vy, vz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
    wx, wy, wz = p[0] - a[0], p[1] - a[1], p[2] - a[2]
    v2 = vx * vx + vy * vy + vz * vz
    if v2 <= 1e-12:
        return math.dist(a, p)
    t = max(0.0, min(1.0, (wx * vx + wy * vy + wz * vz) / v2))
    proj = [a[0] + vx * t, a[1] + vy * t, a[2] + vz * t]
    return math.dist(proj, p)


def _make_section(
    section_id: str,
    center: list[float],
    heading_xz: list[float] | tuple[float, float],
    width: float,
    *,
    expected_ball: str | None = None,
    slab_half_thickness: float = 1.5,
) -> dict[str, Any]:
    nx, nz = _unit_xz(float(heading_xz[0]), float(heading_xz[1]))
    cy = float(center[1])
    sec: dict[str, Any] = {
        'section_id': section_id,
        'center': [round(float(center[0]), 4), round(cy, 4), round(float(center[2]), 4)],
        'normal': [round(nx, 6), 0.0, round(nz, 6)],
        'half_width': round(max(float(width) / 2.0 + 1.5, 3.5), 3),
        'slab_half_thickness': float(slab_half_thickness),
        'y_min': round(cy - 1.5, 3),
        'y_max': round(cy + 5.5, 3),
    }
    if expected_ball is not None:
        sec['expected_ball'] = expected_ball
    return sec


def _segment_section(
    section_id: str,
    seg: dict[str, Any],
    *,
    frac: float = 0.5,
    reverse: bool = False,
    expected_ball: str | None = None,
) -> dict[str, Any]:
    a = seg['start_pos']
    b = seg['end_pos']
    center = _lerp3(a, b, frac)
    dx, dz = b[0] - a[0], b[2] - a[2]
    if math.hypot(dx, dz) <= 1e-4:
        dx, dz = seg['end_heading'][0], seg['end_heading'][1]
    if reverse:
        dx, dz = -dx, -dz
    return _make_section(
        section_id,
        center,
        (dx, dz),
        float(seg.get('width', 5.0)),
        expected_ball=expected_ball if expected_ball is not None else seg.get('ball_in'),
    )


def _sector_resetpoint_3d(layout: Any, sector_index: int) -> list[float]:
    if sector_index == 1:
        sx, sz = layout.start
        return [round(float(sx), 4), round(float(layout.marker_y + FIRST_RESET_ABOVE), 4), round(float(sz), 4)]
    cp_pos, _ = layout.checkpoints[sector_index - 2]
    return [
        round(float(cp_pos[0]), 4),
        round(float(cp_pos[1] + RESET_ABOVE), 4),
        round(float(cp_pos[2]), 4),
    ]


def scan_proximity_hazards(layout: Any) -> dict[str, Any]:
    """Sweep authored branch and cross-sector main segments against retail CP (6.5u)
    and Balloon finish proximity spheres to catch unintended progression triggers."""
    hazards: list[dict[str, Any]] = []
    cp_limit = CP_TRIGGER_RADIUS + PROXIMITY_SAFETY_MARGIN
    fin_limit = FINISH_TRIGGER_RADIUS + PROXIMITY_SAFETY_MARGIN

    cps = [
        (idx, [float(pos[0]), float(pos[1]), float(pos[2])])
        for idx, (pos, _) in enumerate(layout.checkpoints, start=1)
    ]
    balloon_pos = (
        [float(layout.balloon[0][0]), float(layout.balloon[0][1]), float(layout.balloon[0][2])]
        if layout.balloon is not None
        else None
    )

    def _check_segment(
        owner: str,
        role: str,
        sector: int,
        seg: dict[str, Any],
        *,
        allow_cp_indices: set[int],
        allow_finish: bool,
    ) -> None:
        a = [seg['start_pos'][0], seg['start_pos'][1] + BALL_RADIUS, seg['start_pos'][2]]
        b = [seg['end_pos'][0], seg['end_pos'][1] + BALL_RADIUS, seg['end_pos'][2]]
        lat_slack = max(0.0, float(seg.get('width', 5.0)) / 2.0 - 0.5)

        for cp_idx, cp_pos in cps:
            if cp_idx in allow_cp_indices:
                continue
            dist = _segment_point_distance_3d(a, b, cp_pos)
            eff = max(0.0, dist - lat_slack)
            if eff < cp_limit:
                hazards.append(
                    {
                        'kind': 'cp_proximity_hazard',
                        'owner': owner,
                        'role': role,
                        'sector': sector,
                        'piece': seg['entity_id'],
                        'target': f'PC_TwoFlames_{cp_idx:02d}',
                        'distance_3d': round(dist, 3),
                        'effective_distance': round(eff, 3),
                        'threshold': cp_limit,
                    }
                )
        if balloon_pos is not None and not allow_finish:
            dist = _segment_point_distance_3d(a, b, balloon_pos)
            eff = max(0.0, dist - lat_slack)
            if eff < fin_limit:
                hazards.append(
                    {
                        'kind': 'finish_proximity_hazard',
                        'owner': owner,
                        'role': role,
                        'sector': sector,
                        'piece': seg['entity_id'],
                        'target': 'PE_Balloon_01',
                        'distance_3d': round(dist, 3),
                        'effective_distance': round(eff, 3),
                        'threshold': fin_limit,
                    }
                )

    total_sectors = len(layout.sectors)
    # 1. Check main spine segments against non-adjacent checkpoints / finish
    for seg in getattr(layout, 'main_segments', ()):
        sec = int(seg['sector'])
        # Main spine in sector `sec` legally leaves CP_{sec-1} and arrives at CP_{sec}.
        allowed_cps = {sec}
        if sec > 1:
            allowed_cps.add(sec - 1)
        _check_segment(
            'main',
            'main',
            sec,
            seg,
            allow_cp_indices=allowed_cps,
            allow_finish=(sec == total_sectors),
        )

    # 2. Check every Phase 2A authored branch against all CPs and Finish
    for br in getattr(layout, 'branch_records', ()):
        role = br['role']
        if role.startswith('legacy'):
            continue
        sec = int(br['sector'])
        # Decoys & side branches must NEVER enter any CP or finish proximity sphere.
        # alt_main joins an intra-sector node prior to the sector exit funnel, so it
        # also must not graze any CP or finish directly.
        for seg in br['pieces']:
            points = seg.get('centreline') or [seg['start_pos'], seg['end_pos']]
            for a, b in zip(points, points[1:]):
                _check_segment(
                    br['branch_id'],
                    role,
                    sec,
                    dict(seg, start_pos=a, end_pos=b),
                    allow_cp_indices=set(),
                    allow_finish=False,
                )

    return {
        'cp_trigger_radius': CP_TRIGGER_RADIUS,
        'finish_trigger_radius': FINISH_TRIGGER_RADIUS,
        'ball_radius': BALL_RADIUS,
        'safety_margin': PROXIMITY_SAFETY_MARGIN,
        'hazards': hazards,
    }


def _main_waypoints_3d(layout: Any) -> list[list[float]]:
    pts: list[list[float]] = []
    sx, sz = layout.start
    sy = layout.marker_y + ROAD_ABOVE_MARKER
    pts.append([round(float(sx), 4), round(float(sy), 4), round(float(sz), 4)])
    cur_sec = 1
    for seg in layout.main_segments:
        if seg['sector'] != cur_sec:
            cp_pos, _ = layout.checkpoints[cur_sec - 1]
            pts.append(
                [
                    round(float(cp_pos[0]), 4),
                    round(float(cp_pos[1] + ROAD_ABOVE_MARKER), 4),
                    round(float(cp_pos[2]), 4),
                ]
            )
            cur_sec = seg['sector']
        for pt in (seg['start_pos'], seg['end_pos']):
            cand = [round(float(pt[0]), 4), round(float(pt[1]), 4), round(float(pt[2]), 4)]
            if not pts or math.dist(pts[-1], cand) > 0.25:
                pts.append(cand)
    if layout.balloon is not None:
        bp = layout.balloon[0]
        pts.append([round(float(bp[0]), 4), round(float(bp[1] + 5.0), 4), round(float(bp[2]), 4)])
    return pts


def _prefix_waypoints_to_step(layout: Any, target_step: int) -> list[list[float]]:
    pts: list[list[float]] = []
    sx, sz = layout.start
    sy = layout.marker_y + ROAD_ABOVE_MARKER
    pts.append([round(float(sx), 4), round(float(sy), 4), round(float(sz), 4)])
    cur_sec = 1
    for seg in layout.main_segments:
        if seg['sector'] != cur_sec:
            cp_pos, _ = layout.checkpoints[cur_sec - 1]
            pts.append(
                [
                    round(float(cp_pos[0]), 4),
                    round(float(cp_pos[1] + ROAD_ABOVE_MARKER), 4),
                    round(float(cp_pos[2]), 4),
                ]
            )
            cur_sec = seg['sector']
        for pt in (seg['start_pos'], seg['end_pos']):
            cand = [round(float(pt[0]), 4), round(float(pt[1]), 4), round(float(pt[2]), 4)]
            if not pts or math.dist(pts[-1], cand) > 0.25:
                pts.append(cand)
        if seg['step'] == target_step:
            # Stop at midpoint of split hub area so steering turns cleanly into the branch.
            mid = _lerp3(seg['start_pos'], seg['end_pos'], 0.5)
            pts[-1] = mid
            break
    return pts


def _suffix_waypoints_from_step(layout: Any, rejoin_step: int) -> list[list[float]]:
    pts: list[list[float]] = []
    started = False
    cur_sec = None
    for seg in layout.main_segments:
        if seg['step'] == rejoin_step:
            started = True
            cur_sec = seg['sector']
            mid = _lerp3(seg['start_pos'], seg['end_pos'], 0.5)
            pts.append(mid)
            pts.append([round(float(v), 4) for v in seg['end_pos']])
            continue
        if not started:
            continue
        if cur_sec is not None and seg['sector'] != cur_sec:
            cp_pos, _ = layout.checkpoints[cur_sec - 1]
            pts.append(
                [
                    round(float(cp_pos[0]), 4),
                    round(float(cp_pos[1] + ROAD_ABOVE_MARKER), 4),
                    round(float(cp_pos[2]), 4),
                ]
            )
            cur_sec = seg['sector']
        for pt in (seg['start_pos'], seg['end_pos']):
            cand = [round(float(pt[0]), 4), round(float(pt[1]), 4), round(float(pt[2]), 4)]
            if not pts or math.dist(pts[-1], cand) > 0.25:
                pts.append(cand)
    if layout.balloon is not None:
        bp = layout.balloon[0]
        pts.append([round(float(bp[0]), 4), round(float(bp[1] + 5.0), 4), round(float(bp[2]), 4)])
    return pts


def _pick_exclusive_main_segment(layout: Any, sector: int, from_step: int, to_step: int) -> dict[str, Any] | None:
    between = [
        seg
        for seg in layout.main_segments
        if seg['sector'] == sector and from_step < seg['step'] < to_step
    ]
    if not between:
        return None
    return between[len(between) // 2]


def _pick_gate_piece_index(pieces: list[dict[str, Any]], gate_cfg: dict[str, Any]) -> int:
    target_id = gate_cfg.get('gate_piece')
    if target_id:
        for i, p in enumerate(pieces):
            if p['entity_id'] == target_id or p['entity_id'].endswith(f'/id/{target_id}'):
                return i
    for i, p in enumerate(pieces):
        if PIECE_CATALOG.is_witness_gate(str(p['what'])):
            return i
    return len(pieces) // 2


def compile_routes_witness(
    route: dict[str, Any],
    layout: Any,
    *,
    fail_on_hazard: bool = True,
) -> dict[str, Any]:
    """Compile planned 3D route & decoy probes and run CP/finish proximity sweep scan."""
    proximity = scan_proximity_hazards(layout)
    if fail_on_hazard and proximity['hazards']:
        first = proximity['hazards'][0]
        raise ValueError(
            f"CP/finish proximity hazard: {first['owner']} ({first['role']}, {first['piece']}) "
            f"passes within {first['effective_distance']:.2f}u of {first['target']} "
            f"(limit {first['threshold']:.2f}u)"
        )

    total_sectors = len(layout.sectors)
    expected_cps = list(range(1, len(layout.checkpoints) + 1))
    initial_ball = layout.sector_starts[0]['ball'] if layout.sector_starts else 'Wood'
    start_state = RouteState(
        spatial_node='start',
        active_sector=1,
        next_cp=1 if expected_cps else None,
        active_pr=1,
        ball_kind=initial_ball,
    )
    finish_state = RouteState(
        spatial_node='finish',
        active_sector=total_sectors,
        next_cp=None,
        active_pr=total_sectors,
        ball_kind=layout.last_ball,
    )

    alt_branches = [b for b in layout.branch_records if b['role'] == 'alt_main']
    alt_exclusive_sections: dict[str, dict[str, Any]] = {}
    main_exclusive_by_alt: dict[str, dict[str, Any]] = {}

    for br in alt_branches:
        bid = br['branch_id']
        mid_piece = br['pieces'][len(br['pieces']) // 2]
        alt_exclusive_sections[bid] = _segment_section(
            f'sec:alt:{bid}:mid',
            mid_piece,
            frac=0.5,
            expected_ball=br.get('expected_ball') or mid_piece['ball_in'],
        )
        main_seg = (
            _pick_exclusive_main_segment(layout, br['sector'], br['from_step'], br['to_step'])
            if br['to_step'] is not None
            else None
        )
        if main_seg is not None:
            main_exclusive_by_alt[bid] = _segment_section(
                f'sec:main:bypass:{bid}',
                main_seg,
                frac=0.5,
                expected_ball=main_seg['ball_in'],
            )

    planned_probes: list[dict[str, Any]] = []

    # 1. Main winning route probe
    main_req: list[dict[str, Any]] = []
    seen_main_sec_ids: set[str] = set()
    for sec_obj in main_exclusive_by_alt.values():
        if sec_obj['section_id'] not in seen_main_sec_ids:
            seen_main_sec_ids.add(sec_obj['section_id'])
            main_req.append(sec_obj)
    if not main_req and layout.main_segments:
        first_mid = layout.main_segments[len(layout.main_segments) // 2]
        main_req.append(_segment_section('sec:main:mid', first_mid, frac=0.5))

    planned_probes.append(
        {
            'probe_id': 'main',
            'role': 'main',
            'sector': 1,
            'initial_state': start_state.to_dict(),
            'expected_exit_state': finish_state.to_dict(),
            'expected_checkpoints': expected_cps,
            'expect_finish': True,
            'max_frames': 8000,
            'required_sections': main_req,
            'forbidden_sections': list(alt_exclusive_sections.values()),
            'steer_waypoints_3d': _main_waypoints_3d(layout),
        }
    )

    # 2. Alternative main winning probes (anti-aliased against main & sibling alt_mains)
    for br in alt_branches:
        bid = br['branch_id']
        forb = []
        if bid in main_exclusive_by_alt:
            forb.append(main_exclusive_by_alt[bid])
        for other_id, other_sec in alt_exclusive_sections.items():
            if other_id != bid:
                forb.append(other_sec)
        prefix = _prefix_waypoints_to_step(layout, br['from_step'])
        suffix = _suffix_waypoints_from_step(layout, br['to_step']) if br['to_step'] is not None else []
        full_wps = prefix + br['waypoints_3d'] + suffix
        planned_probes.append(
            {
                'probe_id': bid,
                'role': 'alt_main',
                'sector': br['sector'],
                'from_step': br['from_step'],
                'to_node': br['to_node'],
                'initial_state': start_state.to_dict(),
                'expected_exit_state': finish_state.to_dict(),
                'expected_checkpoints': expected_cps,
                'expect_finish': True,
                'max_frames': 8000,
                'required_sections': [alt_exclusive_sections[bid]],
                'forbidden_sections': forb,
                'steer_waypoints_3d': full_wps,
            }
        )

    # 3. Four-class decoy probes
    for br in layout.branch_records:
        role = br['role']
        if role not in ('decoy_deadend', 'decoy_trap', 'decoy_loopback', 'decoy_gate'):
            continue
        bid = br['branch_id']
        sec_idx = int(br['sector'])
        first_p = br['pieces'][0]
        last_p = br['pieces'][-1]
        prefix = _prefix_waypoints_to_step(layout, br['from_step'])
        init_state = RouteState(
            spatial_node=f'sector_{sec_idx}_split_{br["from_step"]}',
            active_sector=sec_idx,
            next_cp=sec_idx if sec_idx <= len(layout.checkpoints) else None,
            active_pr=sec_idx,
            ball_kind=br['entry_ball'],
        )

        if role == 'decoy_deadend':
            entry_sec = _segment_section(f'sec:{bid}:entry', first_p, frac=0.35, expected_ball=br['entry_ball'])
            ret_sec = _segment_section(
                f'sec:{bid}:return', first_p, frac=0.35, reverse=True, expected_ball=br['exit_ball']
            )
            term_frac = PIECE_CATALOG.witness_terminal_fraction(str(last_p['what']))
            term_center = _lerp3(last_p['start_pos'], last_p['end_pos'], term_frac)
            # Verify terminal region is strictly disjoint from entry hub
            if math.dist(term_center, br['entry_pos']) < 4.5:
                raise ValueError(
                    f'decoy_deadend {bid!r}: terminal region {term_center} is too close to split hub {br["entry_pos"]}'
                )
            hx, hz = _unit_xz(last_p['end_heading'][0], last_p['end_heading'][1])
            wall_off = float(br.get('end_wall_offset') or 1.5)
            oob_center = [
                round(last_p['end_pos'][0] + hx * wall_off, 4),
                round(last_p['end_pos'][1], 4),
                round(last_p['end_pos'][2] + hz * wall_off, 4),
            ]
            end_wall_plane = _make_section(
                f'sec:{bid}:oob_past_end_wall',
                oob_center,
                (hx, hz),
                float(last_p['width']) + 2.0,
                slab_half_thickness=2.0,
            )
            br_out = list(br['waypoints_3d'][:-1]) + [term_center]
            planned_probes.append(
                {
                    'probe_id': bid,
                    'role': 'decoy_deadend',
                    'sector': sec_idx,
                    'initial_state': init_state.to_dict(),
                    'max_frames': 3000,
                    'contract': {
                        'entry_section': entry_sec,
                        'terminal_region': {
                            'center': term_center,
                            'radius': round(max(float(last_p['width']) * 0.5, 3.0), 3),
                            'y_min': round(term_center[1] - 1.5, 3),
                            'y_max': round(term_center[1] + 5.5, 3),
                        },
                        'return_section': ret_sec,
                        'end_wall_oob_section': end_wall_plane,
                    },
                    'steer_waypoints_3d': prefix + br_out + list(reversed(br_out[:-1])) + [prefix[-1]],
                }
            )

        elif role == 'decoy_trap':
            trap_mode = br.get('trap_mode') or 'death'
            entry_sec = _segment_section(f'sec:{bid}:entry', first_p, frac=0.35, expected_ball=br['entry_ball'])
            xs = [last_p['start_pos'][0], last_p['end_pos'][0]]
            ys = [last_p['start_pos'][1], last_p['end_pos'][1]]
            zs = [last_p['start_pos'][2], last_p['end_pos'][2]]
            hw = max(float(last_p['width']) / 2.0 + 1.0, 3.5)
            trap_bounds = [
                round(min(xs) - hw, 3),
                round(max(xs) + hw, 3),
                round(min(ys) - 2.0, 3),
                round(max(ys) + 6.0, 3),
                round(min(zs) - hw, 3),
                round(max(zs) + hw, 3),
            ]
            trap_wps = list(prefix + br['waypoints_3d'])
            if trap_mode == 'death':
                # Drive past the open trap lip so the steering controller does not brake to a
                # stop right on the edge instead of committing into the drop.
                eh = last_p['end_heading']
                ep = last_p['end_pos']
                trap_wps.append(
                    [
                        round(float(ep[0] + eh[0] * 10.0), 4),
                        round(float(ep[1]), 4),
                        round(float(ep[2] + eh[1] * 10.0), 4),
                    ]
                )
            planned_probes.append(
                {
                    'probe_id': bid,
                    'role': 'decoy_trap',
                    'sector': sec_idx,
                    'initial_state': init_state.to_dict(),
                    'max_frames': 3000,
                    'contract': {
                        'trap_mode': trap_mode,
                        'entry_section': entry_sec,
                        'trap_bounds': trap_bounds,
                        'expected_resetpoint': _sector_resetpoint_3d(layout, sec_idx),
                        'recovery_strategy': br.get('recovery_strategy') or ('respawn' if trap_mode == 'death' else None),
                        'escape_dir': [-first_p['start_heading'][0], -first_p['start_heading'][1]],
                        'min_escape_frames': 30,
                        'min_obs_frames': 120,
                    },
                    'steer_waypoints_3d': trap_wps,
                }
            )

        elif role == 'decoy_loopback':
            entry_sec = _segment_section(f'sec:{bid}:entry', first_p, frac=0.5, expected_ball=br['entry_ball'])
            landing = dict(br.get('landing') or {})
            if 'center' not in landing:
                landing['center'] = list(br['exit_pos'])
            lcenter = [float(v) for v in landing['center']]
            lradius = float(landing.get('radius', 4.5))
            post_pt = [float(v) for v in landing.get('post_landing_point', [lcenter[0] + 7.5, lcenter[1], lcenter[2]])]
            pdx, pdz = post_pt[0] - lcenter[0], post_pt[2] - lcenter[2]
            post_sec = _make_section(
                f'sec:{bid}:post_landing',
                post_pt,
                (pdx, pdz),
                float(landing.get('post_width', 5.0)),
                expected_ball=br['exit_ball'],
            )
            planned_probes.append(
                {
                    'probe_id': bid,
                    'role': 'decoy_loopback',
                    'sector': sec_idx,
                    'initial_state': init_state.to_dict(),
                    'max_frames': 3500,
                    'contract': {
                        'entry_section': entry_sec,
                        'landing_surface': {
                            'center': lcenter,
                            'y': round(lcenter[1], 4),
                            'radius': lradius,
                            'min_stable_frames': int(landing.get('min_stable_frames', 15)),
                        },
                        'post_landing_section': post_sec,
                        'reverse_climb_forbidden_section': entry_sec,
                        'min_reverse_push_frames': 30,
                        'min_reverse_obs_frames': 120,
                    },
                    'steer_waypoints_3d': prefix + br['waypoints_3d'] + [lcenter, post_pt],
                }
            )

        elif role == 'decoy_gate':
            gate_cfg = dict(br['gate'])
            g_idx = _pick_gate_piece_index(br['pieces'], gate_cfg)
            g_piece = br['pieces'][g_idx]
            # Place canonical near_section strictly before gate and far_section strictly past gate.
            if g_idx > 0:
                near_piece = br['pieces'][g_idx - 1]
                near_sec = _segment_section(f'sec:{bid}:gate_near', near_piece, frac=0.65)
            else:
                near_sec = _segment_section(f'sec:{bid}:gate_near', g_piece, frac=0.15)
            if g_idx + 1 < len(br['pieces']):
                far_piece = br['pieces'][g_idx + 1]
                far_sec = _segment_section(f'sec:{bid}:gate_far', far_piece, frac=0.5)
            else:
                far_sec = _segment_section(f'sec:{bid}:gate_far', g_piece, frac=0.85)
            # Clear single expected_ball from shared geometric sections; locked vs unlocked specify their own.
            near_sec.pop('expected_ball', None)
            far_sec.pop('expected_ball', None)

            planned_probes.append(
                {
                    'probe_id': bid,
                    'role': 'decoy_gate',
                    'sector': sec_idx,
                    'initial_state': init_state.to_dict(),
                    'max_frames': 3500,
                    'contract': {
                        'gate': gate_cfg,
                        'near_section': near_sec,
                        'far_section': far_sec,
                        'locked': {
                            'ball_kind': gate_cfg.get('blocked_ball'),
                            'latch_state': 'locked' if gate_cfg['kind'] == 'latch' else None,
                            'min_push_frames': 15,
                            'min_obs_frames': 80,
                        },
                        'unlocked': {
                            'ball_kind': gate_cfg.get('allowed_ball'),
                            'latch_state': 'unlocked' if gate_cfg['kind'] == 'latch' else None,
                        },
                    },
                    'steer_waypoints_3d': prefix + br['waypoints_3d'],
                }
            )

    return {
        'schema_version': 1,
        'route_name': route.get('name', ''),
        'sectors': total_sectors,
        'checkpoints': [
            {
                'index': idx,
                'name': f'PC_TwoFlames_{idx:02d}',
                'position': [round(float(v), 4) for v in pos],
            }
            for idx, (pos, _) in enumerate(layout.checkpoints, start=1)
        ],
        'proximity_scan': proximity,
        'planned_probes': planned_probes,
        # Strictly separated from planned_probes: populated only after live IVP
        # against a finalized .nmo bound by SHA-256.
        'observed_evidence': None,
    }
