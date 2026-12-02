"""Phase 2A verification suite: intra-sector branching, 4-class decoys,
.nmo-SHA-256-bound 3D section evidence, and empirical retail DepthTestCubes
(delay: 1) polling timing fixture."""

from __future__ import annotations

import copy
import json
import os
import shutil
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ballance.core import project as core_project
from ballance.core.nmo import Nmo
from ballance.core.obj import Mesh
from ballance.rooms.board import RoomBoard, add_textured_box, compile_board
from ballance.route import build as route_build, layout as route_layout
from ballance.route.witness import compile_routes_witness, scan_proximity_hazards
from ballance.verify.death_zone_timing import evaluate_death_slab_timing
from ballance.verify.routes import (
    VERDICT_BREACHED,
    VERDICT_FAIL,
    VERDICT_INCONCLUSIVE,
    VERDICT_PASS,
    RouteRunTrace,
    bind_observed_evidence,
    detect_section_crossings,
    evaluate_decoy_deadend,
    evaluate_decoy_gate,
    evaluate_decoy_loopback,
    evaluate_decoy_trap,
    evaluate_winning_route,
    routes_exit_code,
    run_route_probe_ivp,
    sha256_file,
)

REPO_ROOT = Path(__file__).resolve().parents[3]


def _find_nmo() -> Path | None:
    for key in ('NMO', 'NMO_BIN', 'NMO_TEST_CLI'):
        val = os.environ.get(key)
        if val and Path(val).is_file():
            return Path(val)
    found = shutil.which('nmo')
    return Path(found) if found else None


def _find_dir(*keys: str) -> Path | None:
    for key in keys:
        val = os.environ.get(key)
        if val and Path(val).is_dir():
            return Path(val)
    return None


def _make_phase2a_first_fixture(*, with_deadend_wall: bool = True) -> dict:
    """Minimum Phase 2A first map:
      - Sector 1: pre_hub (with optional Stone trafo alcove) -> hub_split:
          * main (straight): Wood rolls across 25u road -> hub_join
          * alt_main (right): Wood detours around southern loop -> rejoins hub_join
          * decoy_gate (left): SAME door (gate-approach -> P_Modul_29 plates -> gate-far),
            blocked as Stone (falls through hanging plates), passable as Wood
        hub_join:
          * decoy_deadend (left): 10u road -> 25x15 blind chamber (with or without end wall)
          * straight -> PC_TwoFlames_01
      - Sector 2: 20u straight road -> PE_Balloon_01.
    """
    deadend_area: dict = {'id': 'deadend-end', 'area': [25, 15]}
    if with_deadend_wall:
        # Solid 10x5x5 stone end wall at along=[15..20], across=[-5..+5]; OOB plane sits behind at along=22!
        deadend_area['blocks'] = [[17.5, -2.5, 5.0], [17.5, 2.5, 5.0]]

    return {
        'schema_version': 1,
        'name': 'Phase2A_First_Fixture',
        'start': {'x': 0, 'z': 0, 'heading': '+x'},
        'sectors': [
            [
                {'id': 's1-entry', 'road': 10},
                {
                    'id': 'pre-hub',
                    'area': [15, 15],
                    'exit': 'straight',
                    'branches': [
                        {
                            'id': 'stone_alcove',
                            'side': 'left',
                            'role': 'optional',
                            'end_mode': 'deadend',
                            'route': [
                                {'id': 'alcove-road', 'road': 5},
                                {'id': 'alcove-trafo', 'trafo': 'Stone'},
                                {'id': 'alcove-end', 'area': [15, 15]},
                            ],
                        }
                    ],
                },
                {'id': 's1-bridge', 'road': 10},
                {
                    'id': 'hub-split',
                    'name': 'hub_split',
                    'area': [20, 20],
                    'exit': 'straight',
                    'branches': [
                        {
                            'id': 'alt_south',
                            'side': 'right',
                            'role': 'alt_main',
                            'to': 'hub_join',
                            'route': [
                                {'id': 'alt-out', 'road': 15},
                                {'id': 'alt-t1', 'turn': 'left'},
                                {'id': 'alt-mid', 'road': 40},
                                {'id': 'alt-t2', 'turn': 'left'},
                                {'id': 'alt-in', 'road': 15},
                            ],
                        },
                        {
                            'id': 'gate_plates',
                            'side': 'left',
                            'role': 'decoy_gate',
                            'end_mode': 'gate',
                            'gate': {
                                'kind': 'ball_kind',
                                'blocked_ball': 'Stone',
                                'allowed_ball': 'Wood',
                                'gate_piece': 'gate-plates',
                            },
                            'route': [
                                {'id': 'gate-approach', 'road': 10},
                                {'id': 'gate-plates', 'module': 'P_Modul_29'},
                                {'id': 'gate-far', 'road': 15},
                            ],
                        },
                    ],
                },
                {'id': 'main-mid', 'road': 25},
                {
                    'id': 'hub-join',
                    'name': 'hub_join',
                    'area': [20, 20],
                    'exit': 'straight',
                    'branches': [
                        {
                            'id': 'deadend_spur',
                            'side': 'left',
                            'role': 'decoy_deadend',
                            'end_mode': 'deadend',
                            'end_wall_offset': -3.0,
                            'route': [
                                {'id': 'deadend-road', 'road': 10},
                                deadend_area,
                            ],
                        }
                    ],
                },
                {'id': 's1-exit', 'road': 15},
            ],
            [
                {'id': 's2-run', 'road': 20},
            ],
        ],
    }


class Phase2ACompilerAndVerifierUnitTests(unittest.TestCase):
    def test_phase2a_rejects_cross_sector_walkable_loopback_and_cp_proximity_hazards(self):
        # 1. Cross-sector walkable decoy_loopback MUST be rejected in Phase 2A.
        cross_loopback = {
            'schema_version': 1,
            'start': {'x': 0, 'z': 0, 'heading': '+x'},
            'sectors': [
                [{'id': 's1-r', 'road': 15}],
                [
                    {
                        'id': 's2-hub',
                        'area': [15, 15],
                        'exit': 'straight',
                        'branches': [
                            {
                                'id': 'illegal_cross_loop',
                                'side': 'right',
                                'role': 'decoy_loopback',
                                'landing': {'sector': 1, 'center': [10.0, 0.0, 0.0], 'radius': 4.0},
                                'route': [{'id': 'drop-r', 'road': 10}],
                            }
                        ],
                    },
                    {'id': 's2-end', 'road': 10},
                ],
            ],
        }
        with self.assertRaisesRegex(ValueError, 'Phase 2A forbids cross-sector'):
            route_layout.Layout(cross_loopback)

        # 2. Cross-sector rejoin via `to` naming a Sector 1 node MUST be rejected.
        cross_rejoin = {
            'schema_version': 1,
            'start': {'x': 0, 'z': 0, 'heading': '+x'},
            'sectors': [
                [
                    {'id': 's1-hub', 'name': 's1_hub', 'area': [15, 15], 'exit': 'straight'},
                    {'id': 's1-out', 'road': 10},
                ],
                [
                    {
                        'id': 's2-hub',
                        'area': [15, 15],
                        'exit': 'straight',
                        'branches': [
                            {
                                'id': 'illegal_cross_rejoin',
                                'side': 'right',
                                'role': 'alt_main',
                                'to': 's1_hub',
                                'route': [{'id': 'back', 'road': 10}],
                            }
                        ],
                    },
                    {'id': 's2-end', 'road': 10},
                ],
            ],
        }
        with self.assertRaisesRegex(ValueError, 'Phase 2A forbids cross-sector'):
            route_layout.Layout(cross_rejoin)

        # 3. Decoy grazing PC_TwoFlames_01 (< 6.5u + safety) MUST be caught by proximity sweep scan.
        cp_graze = {
            'schema_version': 1,
            'start': {'x': 0, 'z': 0, 'heading': '+x'},
            'sectors': [
                [
                    {'id': 's1-in', 'road': 10},
                    {
                        'id': 's1-hub',
                        'area': [15, 15],
                        'exit': 'straight',
                        'branches': [
                            {
                                'id': 'grazing_decoy',
                                'side': 'left',
                                'role': 'decoy_deadend',
                                'route': [
                                    {'id': 'g1', 'road': 5},
                                    {'id': 'g2', 'turn': 'right'},
                                    # Runs straight beside PC_TwoFlames_01 (offset Z = +15 -> wait: turn right at Z=+10.0 puts road at Z=+12.5, too far; let's place right beside CP at Z=+5!)
                                    {'id': 'g3', 'road': 25},
                                    {'id': 'g4', 'turn': 'right'},
                                    {'id': 'g5', 'road': 10},
                                ],
                            }
                        ],
                    },
                    {'id': 's1-out', 'road': 15},
                ],
                [{'id': 's2-out', 'road': 15}],
            ],
        }
        lay_graze = route_layout.Layout(cp_graze)
        scan = scan_proximity_hazards(lay_graze)
        self.assertTrue(scan['hazards'], 'expected grazing_decoy near PC_TwoFlames_01 to trigger proximity hazard')
        with self.assertRaisesRegex(ValueError, 'CP/finish proximity hazard'):
            compile_routes_witness(cp_graze, lay_graze, fail_on_hazard=True)

        # 4. decoy_trap lifts old layout.py road/area end restriction (ends cleanly on an open rail!)
        rail_trap = {
            'schema_version': 1,
            'start': {'x': 0, 'z': 0, 'heading': '+x'},
            'sectors': [
                [
                    {'id': 's1-in', 'road': 10},
                    {
                        'id': 's1-hub',
                        'area': [15, 15],
                        'exit': 'straight',
                        'branches': [
                            {
                                'id': 'open_rail_trap',
                                'side': 'right',
                                'role': 'decoy_trap',
                                'trap_mode': 'death',
                                'route': [
                                    {'id': 'trap-road', 'road': 5},
                                    {'id': 'trap-rail', 'rail': 15},
                                ],
                            }
                        ],
                    },
                    {'id': 's1-out', 'road': 15},
                ],
                [{'id': 's2-out', 'road': 15}],
            ],
        }
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / 'trap_proj'
            self.assertEqual(route_build.build(rail_trap, out, None, 'RailTrap'), 0)
            rw_path = out / 'routes_witness.json'
            self.assertTrue(rw_path.is_file())
            rw = json.loads(rw_path.read_text(encoding='utf-8'))
            self.assertIsNone(rw['observed_evidence'])
            trap_probe = next(p for p in rw['planned_probes'] if p['probe_id'] == 'open_rail_trap')
            self.assertEqual(trap_probe['contract']['trap_mode'], 'death')

        # 5. stuck trap without recovery_strategy is rejected.
        bad_stuck = copy.deepcopy(rail_trap)
        bad_stuck['sectors'][0][1]['branches'][0]['trap_mode'] = 'stuck'
        with self.assertRaisesRegex(ValueError, 'recovery_strategy'):
            route_layout.Layout(bad_stuck)

    def test_sha256_binding_and_route_aliasing_rejection(self):
        route = _make_phase2a_first_fixture()
        lay = route_layout.Layout(route)
        rw = compile_routes_witness(route, lay)
        main_probe = next(p for p in rw['planned_probes'] if p['probe_id'] == 'main')
        alt_probe = next(p for p in rw['planned_probes'] if p['probe_id'] == 'alt_south')

        # Build synthetic trace walking strictly along main_probe's 3D waypoints.
        pts = main_probe['steer_waypoints_3d']
        trace_main = RouteRunTrace(
            nmo_sha256='a' * 64,
            ball_trace=[
                (i * 10, 'Wood', p[0], p[1] + 2.0, p[2]) for i, p in enumerate(pts)
            ],
            checkpoints=[400],
            falls=[],
            finished_frame=500,
            last_frame=500,
        )
        # Valid main trace -> PASS
        rep_ok = evaluate_winning_route(main_probe, trace_main, expected_nmo_sha256='a' * 64)
        self.assertEqual(rep_ok['verdict'], VERDICT_PASS, rep_ok)

        # Stale SHA-256 -> FAIL + non-zero exit code!
        rep_stale = evaluate_winning_route(main_probe, trace_main, expected_nmo_sha256='b' * 64)
        self.assertEqual(rep_stale['verdict'], VERDICT_FAIL)
        self.assertNotEqual(routes_exit_code([rep_stale]), 0)

        # Witness aliasing control: feeding main's trace into alt_south MUST FAIL!
        rep_alias = evaluate_winning_route(alt_probe, trace_main, expected_nmo_sha256='a' * 64)
        self.assertEqual(rep_alias['verdict'], VERDICT_FAIL, rep_alias)
        self.assertIn('forbidden', rep_alias['reason'])

    def test_all_four_decoy_classes_pass_and_reject_negative_controls(self):
        sha = 'c' * 64

        # --- 1. decoy_deadend ---
        deadend_probe = {
            'probe_id': 'de1',
            'role': 'decoy_deadend',
            'contract': {
                'entry_section': {
                    'section_id': 'de:in',
                    'center': [0.0, 0.0, 5.0],
                    'normal': [0.0, 0.0, 1.0],
                    'half_width': 4.0,
                    'y_min': -1.5,
                    'y_max': 5.5,
                },
                'terminal_region': {'center': [0.0, 0.0, 20.0], 'radius': 4.0, 'y_min': -1.5, 'y_max': 5.5},
                'return_section': {
                    'section_id': 'de:ret',
                    'center': [0.0, 0.0, 5.0],
                    'normal': [0.0, 0.0, -1.0],
                    'half_width': 4.0,
                    'y_min': -1.5,
                    'y_max': 5.5,
                },
                'end_wall_oob_section': {
                    'section_id': 'de:oob',
                    'center': [0.0, 0.0, 26.0],
                    'normal': [0.0, 0.0, 1.0],
                    'half_width': 5.0,
                    'y_min': -1.5,
                    'y_max': 5.5,
                },
            },
        }
        tr_de_ok = RouteRunTrace(
            nmo_sha256=sha,
            ball_trace=[
                (10, 'Wood', 0.0, 2.0, 0.0),
                (20, 'Wood', 0.0, 2.0, 10.0),
                (30, 'Wood', 0.0, 2.0, 20.0),
                (40, 'Wood', 0.0, 2.0, 10.0),
                (50, 'Wood', 0.0, 2.0, 0.0),
            ],
            last_frame=50,
        )
        self.assertEqual(evaluate_decoy_deadend(deadend_probe, tr_de_ok, expected_nmo_sha256=sha)['verdict'], VERDICT_PASS)

        # Negative control: never returns -> INCONCLUSIVE (non-zero!)
        tr_de_no_ret = RouteRunTrace(nmo_sha256=sha, ball_trace=tr_de_ok.ball_trace[:3], last_frame=30)
        rep_de_inc = evaluate_decoy_deadend(deadend_probe, tr_de_no_ret, expected_nmo_sha256=sha)
        self.assertEqual(rep_de_inc['verdict'], VERDICT_INCONCLUSIVE)
        self.assertNotEqual(routes_exit_code([rep_de_inc]), 0)

        # Negative control: end wall removed -> ball crosses OOB -> BREACHED!
        tr_de_oob = RouteRunTrace(
            nmo_sha256=sha,
            ball_trace=[(10, 'Wood', 0.0, 2.0, 0.0), (20, 'Wood', 0.0, 2.0, 20.0), (30, 'Wood', 0.0, 2.0, 28.0)],
            last_frame=30,
        )
        self.assertEqual(evaluate_decoy_deadend(deadend_probe, tr_de_oob, expected_nmo_sha256=sha)['verdict'], VERDICT_BREACHED)

        # --- 2. decoy_trap (death & stuck) ---
        death_trap_probe = {
            'probe_id': 'tr_death',
            'role': 'decoy_trap',
            'contract': {
                'trap_mode': 'death',
                'entry_section': deadend_probe['contract']['entry_section'],
                'expected_resetpoint': [0.0, 3.65, 0.0],
                'recovery_strategy': 'respawn',
            },
        }
        tr_death_ok = RouteRunTrace(
            nmo_sha256=sha,
            ball_trace=[(10, 'Wood', 0.0, 2.0, 0.0), (20, 'Wood', 0.0, 2.0, 10.0), (80, 'Wood', 0.0, 3.5, 0.0)],
            falls=[50],
            last_frame=80,
        )
        self.assertEqual(evaluate_decoy_trap(death_trap_probe, tr_death_ok, expected_nmo_sha256=sha)['verdict'], VERDICT_PASS)
        tr_death_wrong_pr = RouteRunTrace(
            nmo_sha256=sha,
            ball_trace=[(10, 'Wood', 0.0, 2.0, 0.0), (20, 'Wood', 0.0, 2.0, 10.0), (80, 'Wood', 50.0, 3.5, 50.0)],
            falls=[50],
            last_frame=80,
        )
        self.assertEqual(evaluate_decoy_trap(death_trap_probe, tr_death_wrong_pr, expected_nmo_sha256=sha)['verdict'], VERDICT_FAIL)

        stuck_trap_probe = {
            'probe_id': 'tr_stuck',
            'role': 'decoy_trap',
            'contract': {
                'trap_mode': 'stuck',
                'entry_section': deadend_probe['contract']['entry_section'],
                'trap_bounds': [-4.0, 4.0, -1.0, 6.0, 8.0, 16.0],
                'recovery_strategy': 'checkpoint_reset',
                'min_escape_frames': 20,
                'min_obs_frames': 100,
            },
        }
        tr_stuck_idle = RouteRunTrace(
            nmo_sha256=sha,
            ball_trace=[(10, 'Wood', 0.0, 2.0, 0.0)] + [(f, 'Wood', 0.0, 2.0, 12.0) for f in range(20, 150)],
            steer_inputs=[(f, 0, 0, 0, 0) for f in range(10, 150)],
            last_frame=150,
        )
        # Mere timeout with zero escape inputs -> INCONCLUSIVE!
        self.assertEqual(evaluate_decoy_trap(stuck_trap_probe, tr_stuck_idle, expected_nmo_sha256=sha)['verdict'], VERDICT_INCONCLUSIVE)

        tr_stuck_active = RouteRunTrace(
            nmo_sha256=sha,
            ball_trace=tr_stuck_idle.ball_trace,
            steer_inputs=[(f, 0, 1, 0, 0) for f in range(10, 150)],
            last_frame=150,
        )
        self.assertEqual(evaluate_decoy_trap(stuck_trap_probe, tr_stuck_active, expected_nmo_sha256=sha)['verdict'], VERDICT_PASS)

        # --- 3. decoy_loopback (stable landing vs mid-air AABB graze!) ---
        loop_probe = {
            'probe_id': 'lb1',
            'role': 'decoy_loopback',
            'contract': {
                'entry_section': {
                    'section_id': 'lb:up',
                    'center': [0.0, 12.0, 5.0],
                    'normal': [0.0, 0.0, 1.0],
                    'half_width': 4.0,
                    'y_min': 10.5,
                    'y_max': 17.5,
                },
                'landing_surface': {'center': [0.0, 0.0, 15.0], 'y': 0.0, 'radius': 4.5, 'min_stable_frames': 15},
                'post_landing_section': {
                    'section_id': 'lb:post',
                    'center': [8.0, 0.0, 15.0],
                    'normal': [1.0, 0.0, 0.0],
                    'half_width': 4.0,
                    'y_min': -1.5,
                    'y_max': 5.5,
                },
                'reverse_climb_forbidden_section': {
                    'section_id': 'lb:up',
                    'center': [0.0, 12.0, 5.0],
                    'normal': [0.0, 0.0, 1.0],
                    'half_width': 4.0,
                    'y_min': 10.5,
                    'y_max': 17.5,
                },
                'min_reverse_push_frames': 20,
                'min_reverse_obs_frames': 80,
            },
        }
        tr_lb_fwd_ok = RouteRunTrace(
            nmo_sha256=sha,
            ball_trace=(
                [(10, 'Wood', 0.0, 14.0, 0.0), (20, 'Wood', 0.0, 14.0, 10.0)]
                + [(f, 'Wood', 0.0, 2.0, 15.0) for f in range(40, 60)]
                + [(70, 'Wood', 6.0, 2.0, 15.0), (80, 'Wood', 12.0, 2.0, 15.0)]
            ),
            last_frame=80,
        )
        tr_lb_rev_ok = RouteRunTrace(
            nmo_sha256=sha,
            ball_trace=[(f, 'Wood', 0.0, 2.0, 15.0) for f in range(10, 120)],
            steer_inputs=[(f, 1, 0, 0, 0) for f in range(10, 120)],
            last_frame=120,
        )
        self.assertEqual(
            evaluate_decoy_loopback(loop_probe, tr_lb_fwd_ok, tr_lb_rev_ok, expected_nmo_sha256=sha)['verdict'],
            VERDICT_PASS,
        )
        # Negative control: ball merely grazes landing_surface in mid-air while continuing to fall (high vy!) -> FAIL!
        tr_lb_graze = RouteRunTrace(
            nmo_sha256=sha,
            ball_trace=[
                (10, 'Wood', 0.0, 14.0, 0.0),
                (20, 'Wood', 0.0, 14.0, 10.0),
                (30, 'Wood', 0.0, 2.5, 15.0),
                (31, 'Wood', 0.0, 1.8, 15.0),
                (32, 'Wood', 0.0, 1.0, 15.0),
                (40, 'Wood', 12.0, -5.0, 15.0),
            ],
            last_frame=40,
        )
        self.assertEqual(
            evaluate_decoy_loopback(loop_probe, tr_lb_graze, tr_lb_rev_ok, expected_nmo_sha256=sha)['verdict'],
            VERDICT_FAIL,
        )

        # --- 4. decoy_gate (dual-state same-door negative controls) ---
        gate_probe = {
            'probe_id': 'g1',
            'role': 'decoy_gate',
            'contract': {
                'gate': {'kind': 'ball_kind', 'blocked_ball': 'Wood', 'allowed_ball': 'Paper'},
                'near_section': {
                    'section_id': 'g:near',
                    'center': [0.0, 0.0, 10.0],
                    'normal': [0.0, 0.0, 1.0],
                    'half_width': 4.0,
                    'y_min': -1.5,
                    'y_max': 5.5,
                },
                'far_section': {
                    'section_id': 'g:far',
                    'center': [0.0, 0.0, 30.0],
                    'normal': [0.0, 0.0, 1.0],
                    'half_width': 4.0,
                    'y_min': -1.5,
                    'y_max': 5.5,
                },
                'locked': {'ball_kind': 'Wood', 'min_push_frames': 15, 'min_obs_frames': 80},
                'unlocked': {'ball_kind': 'Paper'},
            },
        }
        tr_locked_ok = RouteRunTrace(
            nmo_sha256=sha,
            ball_trace=[(10, 'Wood', 0.0, 2.0, 5.0)] + [(f, 'Wood', 0.0, 2.0, 12.0) for f in range(20, 120)],
            steer_inputs=[(f, 1, 0, 0, 0) for f in range(10, 120)],
            last_frame=120,
        )
        tr_unlocked_ok = RouteRunTrace(
            nmo_sha256=sha,
            ball_trace=[(10, 'Paper', 0.0, 2.0, 5.0), (30, 'Paper', 0.0, 2.0, 15.0), (60, 'Paper', 0.0, 2.0, 35.0)],
            last_frame=60,
        )
        self.assertEqual(
            evaluate_decoy_gate(gate_probe, tr_locked_ok, tr_unlocked_ok, expected_nmo_sha256=sha)['verdict'],
            VERDICT_PASS,
        )
        # Negative control 4a: locked stops BEFORE near_section -> INCONCLUSIVE!
        tr_locked_short = RouteRunTrace(
            nmo_sha256=sha,
            ball_trace=[(f, 'Wood', 0.0, 2.0, 5.0) for f in range(10, 120)],
            steer_inputs=[(f, 0, 0, 0, 0) for f in range(10, 120)],
            last_frame=120,
        )
        self.assertEqual(
            evaluate_decoy_gate(gate_probe, tr_locked_short, tr_unlocked_ok, expected_nmo_sha256=sha)['verdict'],
            VERDICT_INCONCLUSIVE,
        )
        # Negative control 4b: unlocked bypasses near_section and enters far_section from elsewhere -> FAIL!
        tr_unlocked_bypass = RouteRunTrace(
            nmo_sha256=sha,
            ball_trace=[(10, 'Paper', 20.0, 2.0, 25.0), (40, 'Paper', 0.0, 2.0, 28.0), (60, 'Paper', 0.0, 2.0, 35.0)],
            last_frame=60,
        )
        self.assertEqual(
            evaluate_decoy_gate(gate_probe, tr_locked_ok, tr_unlocked_bypass, expected_nmo_sha256=sha)['verdict'],
            VERDICT_FAIL,
        )
        # Negative control 4c: dead wall pretending to be a gate (unlocked fails to cross far_section) -> FAIL!
        tr_unlocked_deadwall = RouteRunTrace(
            nmo_sha256=sha,
            ball_trace=[(10, 'Paper', 0.0, 2.0, 5.0), (30, 'Paper', 0.0, 2.0, 15.0), (60, 'Paper', 0.0, 2.0, 15.0)],
            last_frame=60,
        )
        self.assertEqual(
            evaluate_decoy_gate(gate_probe, tr_locked_ok, tr_unlocked_deadwall, expected_nmo_sha256=sha)['verdict'],
            VERDICT_FAIL,
        )

    def test_death_zone_timing_budget_predicts_tunneling_vs_safe_slab(self):
        # M=35 thin slab (T=0.5u) after 14u fall: dwell << revisit -> MUST FAIL budget!
        thin_long = evaluate_death_slab_timing(box_count=35, slab_thickness=0.5, drop_height=14.0)
        self.assertFalse(thin_long.passes)
        self.assertLess(thin_long.dwell_frames, thin_long.revisit_frames)
        self.assertGreater(thin_long.horizontal_escape_pad, 20.0)

        # M=6 thick slab (T=12.0u) after 12u fall: dwell > revisit + safety -> MUST PASS budget!
        thick_short = evaluate_death_slab_timing(box_count=6, slab_thickness=12.0, drop_height=12.0)
        self.assertTrue(thick_short.passes)
        self.assertGreater(thick_short.dwell_frames, thick_short.revisit_frames + thick_short.safety_frames)


class Phase2ALiveIvpFixtureTests(unittest.TestCase):
    """Live retail Gameplay.nmo + IVP tests for:
      1. Minimum Phase 2A first map (2 distinct winning routes + dual-state same-door decoy_gate
         + decoy_deadend + negative mutations).
      2. Two-deck empirical DepthTestCubes (delay: 1) polling timing fixture.
    """

    @classmethod
    def setUpClass(cls) -> None:
        cls.nmo = _find_nmo()
        cls.elements = _find_dir('BALLANCE_ELEMENTS_DIR')
        cls.game = _find_dir('BALLANCE_GAME_DIR', 'BALLANCE_GAME')
        if cls.nmo is None or cls.elements is None or cls.game is None:
            raise unittest.SkipTest('requires NMO, BALLANCE_ELEMENTS_DIR, and BALLANCE_GAME_DIR')

    def _compile_route_to_nmo(self, route: dict, work_dir: Path, name: str) -> tuple[Path, dict]:
        rc = route_build.build(route, work_dir, self.elements, name)
        self.assertEqual(rc, 0)
        nmo_out = work_dir / f'{name}.nmo'
        core_project.pack_release(
            work_dir,
            nmo_out,
            Nmo(str(self.nmo)),
            compress=9,
            check=True,
            strict=False,
            block_codes=('shared_shadow_mesh', 'shadow_vertical_overlap', 'shadow_aabb_bleed'),
        )
        rw = json.loads((work_dir / 'routes_witness.json').read_text(encoding='utf-8'))
        return nmo_out, rw

    def test_minimum_first_map_two_routes_dual_state_gate_and_deadend_in_live_ivp(self):
        with tempfile.TemporaryDirectory(prefix='phase2a-first-') as tmp:
            root = Path(tmp)
            nmo_path, rw = self._compile_route_to_nmo(
                _make_phase2a_first_fixture(with_deadend_wall=True),
                root / 'good',
                'Phase2A_First',
            )
            nmo_sha = sha256_file(nmo_path)
            probes = {p['probe_id']: p for p in rw['planned_probes']}
            self.assertEqual(set(probes), {'main', 'alt_south', 'gate_plates', 'deadend_spur'})

            # 1. Winning route 1 (`main`) completes independently in live IVP
            tr_main = run_route_probe_ivp(
                nmo_path,
                probes['main']['steer_waypoints_3d'],
                frames=3000,
                nmo_bin=self.nmo,
                game_dir=self.game,
            )
            rep_main = evaluate_winning_route(probes['main'], tr_main, expected_nmo_sha256=nmo_sha)
            self.assertEqual(rep_main['verdict'], VERDICT_PASS, rep_main)

            # 2. Winning route 2 (`alt_south`) completes independently in live IVP
            tr_alt = run_route_probe_ivp(
                nmo_path,
                probes['alt_south']['steer_waypoints_3d'],
                frames=3500,
                nmo_bin=self.nmo,
                game_dir=self.game,
            )
            rep_alt = evaluate_winning_route(probes['alt_south'], tr_alt, expected_nmo_sha256=nmo_sha)
            self.assertEqual(rep_alt['verdict'], VERDICT_PASS, rep_alt)

            # 3. Live witness-swap anti-aliasing control: main's live trace MUST FAIL on alt_south!
            rep_swapped = evaluate_winning_route(probes['alt_south'], tr_main, expected_nmo_sha256=nmo_sha)
            self.assertEqual(rep_swapped['verdict'], VERDICT_FAIL, rep_swapped)

            # 4. Dual-state SAME-DOOR `decoy_gate` (`gate_plates`, P_Modul_29 hanging plates):
            #    - Locked run: Wood detours into stone_alcove -> becomes Stone -> drives into gate_plates
            #      -> falls through hanging plates (Ball Off), never crosses far_section!
            #    - Unlocked run: Wood skips stone_alcove -> drives straight through the EXACT SAME
            #      near_section & far_section cleanly!
            gate_probe = probes['gate_plates']
            gate_wps = gate_probe['steer_waypoints_3d']
            tr_gate_unlocked = run_route_probe_ivp(
                nmo_path,
                gate_wps,
                frames=2400,
                nmo_bin=self.nmo,
                game_dir=self.game,
            )
            lay_good = route_layout.Layout(_make_phase2a_first_fixture(with_deadend_wall=True))
            alcove_br = next(b for b in lay_good.branch_records if b['branch_id'] == 'stone_alcove')
            trafo_piece = next(p for p in alcove_br['pieces'] if p['what'] == 'trafo')
            alcove_entry = alcove_br['entry_pos']
            alcove_mid = [
                (trafo_piece['start_pos'][0] + trafo_piece['end_pos'][0]) / 2.0,
                trafo_piece['start_pos'][1],
                (trafo_piece['start_pos'][2] + trafo_piece['end_pos'][2]) / 2.0,
            ]
            pre_hub_mid = [
                (lay_good.main_segments[1]['start_pos'][0] + lay_good.main_segments[1]['end_pos'][0]) / 2.0,
                0.0,
                (lay_good.main_segments[1]['start_pos'][2] + lay_good.main_segments[1]['end_pos'][2]) / 2.0,
            ]
            after_pre = [wp for wp in gate_wps if wp[0] > pre_hub_mid[0] + 2.0]
            locked_wps = [
                gate_wps[0],
                pre_hub_mid,
                alcove_entry,
                alcove_mid,
                alcove_entry,
                pre_hub_mid,
                *after_pre,
            ]
            tr_gate_locked = run_route_probe_ivp(
                nmo_path,
                locked_wps,
                frames=3200,
                nmo_bin=self.nmo,
                game_dir=self.game,
            )
            rep_gate = evaluate_decoy_gate(
                gate_probe,
                tr_gate_locked,
                tr_gate_unlocked,
                expected_nmo_sha256=nmo_sha,
            )
            self.assertEqual(rep_gate['verdict'], VERDICT_PASS, rep_gate)

            # 4b. Negative live control: stopping before gate -> INCONCLUSIVE (non-zero)!
            stop_before_gate_wps = locked_wps[:7]  # Becomes Stone, stops on hub-split before gate-approach
            tr_gate_stop = run_route_probe_ivp(
                nmo_path,
                stop_before_gate_wps,
                frames=1800,
                nmo_bin=self.nmo,
                game_dir=self.game,
            )
            rep_gate_inc = evaluate_decoy_gate(
                gate_probe,
                tr_gate_stop,
                tr_gate_unlocked,
                expected_nmo_sha256=nmo_sha,
            )
            self.assertEqual(rep_gate_inc['verdict'], VERDICT_INCONCLUSIVE, rep_gate_inc)
            self.assertNotEqual(routes_exit_code([rep_gate_inc]), 0)

            # 5. `decoy_deadend`: enter -> reach terminal chamber -> return cleanly (0 falls, 0 OOB)
            de_probe = probes['deadend_spur']
            tr_de = run_route_probe_ivp(
                nmo_path,
                de_probe['steer_waypoints_3d'],
                frames=2600,
                nmo_bin=self.nmo,
                game_dir=self.game,
            )
            rep_de = evaluate_decoy_deadend(de_probe, tr_de, expected_nmo_sha256=nmo_sha)
            self.assertEqual(rep_de['verdict'], VERDICT_PASS, rep_de)

            # Bind full observed evidence and verify exit code == 0
            bound = bind_observed_evidence(rw, nmo_path, [rep_main, rep_alt, rep_gate, rep_de])
            self.assertTrue(bound['observed_evidence']['all_passed'])
            self.assertEqual(bound['observed_evidence']['nmo_sha256'], nmo_sha)

            # 5b. Negative live mutation: remove dead-end wall -> ball rolls past end-wall -> BREACHED!
            nmo_broken, rw_broken = self._compile_route_to_nmo(
                _make_phase2a_first_fixture(with_deadend_wall=False),
                root / 'broken_deadend',
                'Phase2A_BrokenDeadend',
            )
            de_broken_probe = next(p for p in rw_broken['planned_probes'] if p['probe_id'] == 'deadend_spur')
            term_c = de_broken_probe['contract']['terminal_region']['center']
            oob_c = de_broken_probe['contract']['end_wall_oob_section']['center']
            oob_far = [oob_c[0], oob_c[1], oob_c[2] + 8.0]
            inbound_wps = de_broken_probe['steer_waypoints_3d'][
                : de_broken_probe['steer_waypoints_3d'].index(term_c) + 1
            ]
            tr_de_broken = run_route_probe_ivp(
                nmo_broken,
                inbound_wps + [oob_far],
                frames=2400,
                nmo_bin=self.nmo,
                game_dir=self.game,
            )
            rep_de_broken = evaluate_decoy_deadend(
                de_broken_probe,
                tr_de_broken,
                expected_nmo_sha256=sha256_file(nmo_broken),
            )
            self.assertEqual(rep_de_broken['verdict'], VERDICT_BREACHED, rep_de_broken)
            self.assertNotEqual(routes_exit_code([rep_de_broken]), 0)

    def _build_two_deck_polling_fixture(
        self,
        work_dir: Path,
        *,
        box_count: int,
        slab_thickness: float,
        slab_top_y: float,
    ) -> Path:
        """Build a 2-deck drop test where Quader{M:02d} sits LAST in DepthTestCubes
        between Upper Deck (Y=0) and Lower Deck (Y=-28), preceded by M-1 distant cubes."""
        b = RoomBoard(f'PollingM{box_count}_T{slab_thickness}', start_ball='Wood')
        b.set_sector(1)
        b.add_tile('START', -13.64, 0.0, 0.0, size=14.78, native_pad='Floor_Start')
        b.add_tile('LAUNCH', -2.5, 0.0, 0.0, size=7.5, no_walls=True)
        # Keep a valid CP_1 far to the west/south? Easier: place CP_1 on a side arm (-z) so +x is an open drop cliff!
        b.add_tile('CP_ARM', -2.5, 0.0, -7.5, size=7.5, no_walls=True)
        b.add_checkpoint('CP_1', -2.5, 0.0, -16.17, '-z', sector_before=1, sector_after=2)
        b.set_sector(2)
        b.add_tile('GOAL', -2.5, 0.0, -23.59, size=5.0, top_mat='Floor_Top_Flat', no_walls=True)
        # Lower catch deck directly beneath the +x drop zone (x=10..30, y=-28.0)
        b.set_sector(1)
        b.add_tile('LOWER_1', 10.0, -28.0, 0.0, size=15.0, deck=0, no_walls=True)
        b.add_tile('LOWER_2', 25.0, -28.0, 0.0, size=15.0, deck=0, no_walls=True)

        b.set_start('START', '+x')
        b.set_goal('GOAL', '-z')
        b.connect('START', 'LAUNCH', '+x', 'open', sector=1)
        b.connect('LAUNCH', 'CP_ARM', '-z', 'open', sector=1)
        b.connect('CP_ARM', 'CP_1', '-z', 'open', sector=1)
        b.connect('CP_1', 'GOAL', '-z', 'open', sector=2)

        # Compile baseline board, then replace DepthTestCubes with exact M boxes (target LAST!) and repack.
        compile_board(b, work_dir, self.elements, self.nmo)
        mpath = work_dir / 'manifest.json'
        mdoc = json.loads(mpath.read_text(encoding='utf-8'))
        objs = [
            o for o in mdoc['scenes'][0]['objects'] if 'DepthTestCubes' not in o.get('groups', [])
        ]
        # Remove old quader files and emit exact controlled Quader01..Quader{M:02d}
        for qidx in range(1, box_count + 1):
            qm = Mesh()
            if qidx < box_count:
                # Distant dummy box never touched by the ball -> consumes 1 frame per box in Group Iterator!
                dx = 500.0 + qidx * 15.0
                add_textured_box(qm, dx, dx + 5.0, -100.0, -95.0, 500.0, 505.0)
            else:
                # Target inter-deck death slab at the TAIL of DepthTestCubes!
                add_textured_box(
                    qm,
                    -5.0,
                    45.0,
                    slab_top_y - slab_thickness,
                    slab_top_y,
                    -20.0,
                    20.0,
                )
            qfile = f'poll_quader_{qidx:02d}.obj'
            qm.write(work_dir / qfile)
            objs.append(
                {
                    'name': f'Quader{qidx:02d}',
                    'class': 'CK3dObject',
                    'mesh': {'obj': qfile},
                    'transform': {'position': [0.0, 0.0, 0.0]},
                    'groups': ['DepthTestCubes'],
                    'visible': False,
                }
            )
        mdoc['scenes'][0]['objects'] = objs
        mpath.write_text(json.dumps(mdoc, indent=2) + '\n', encoding='utf-8')
        out_nmo = work_dir / 'Polling_Level.nmo'
        core_project.pack_release(
            work_dir,
            out_nmo,
            Nmo(str(self.nmo)),
            compress=9,
            check=True,
            strict=False,
            block_codes=('shared_shadow_mesh', 'shadow_vertical_overlap', 'shadow_aabb_bleed'),
        )
        return out_nmo

    def test_empirical_retail_depthtestcubes_delay1_polling_tunneling_vs_budgeted_slab(self):
        """Empirically verify retail Gameplay.nmo Group Iterator (delay: 1) behavior in live IVP:
          1. A thin slab (T=0.5u) placed LAST among M=35 DepthTestCubes lets a falling ball
             tunnel cleanly through to the lower deck (Y=-28) without triggering Ball Off!
          2. A slab sized to satisfy `evaluate_death_slab_timing` (M=6, T=12.0u) catches the
             falling ball 100% of the time across a full iterator phase sweep BEFORE hitting Y=-28!
        """
        with tempfile.TemporaryDirectory(prefix='phase2a-poll-') as tmp:
            root = Path(tmp)

            # Case 1: Thin slab at tail of M=35 list (timing budget predicts FAIL -> tunneling!)
            budget_thin = evaluate_death_slab_timing(box_count=35, slab_thickness=0.5, drop_height=14.0)
            self.assertFalse(budget_thin.passes)
            nmo_thin = self._build_two_deck_polling_fixture(
                root / 'thin_m35',
                box_count=35,
                slab_thickness=0.5,
                slab_top_y=-14.0,
            )
            tunneled_phases = 0
            for start_f in (320, 323, 326, 329, 332):
                tr = run_route_probe_ivp(
                    nmo_thin,
                    [(20.0, 0.0)],
                    frames=start_f + 350,
                    start_frame=start_f,
                    nmo_bin=self.nmo,
                    game_dir=self.game,
                )
                # Did ball reach lower catch deck (y <= -24.5) WITHOUT Ball Off?
                reached_lower = any(y <= -24.5 for _, _, x, y, _ in tr.ball_trace if x > 2.0)
                if reached_lower and not tr.falls:
                    tunneled_phases += 1
            self.assertGreater(
                tunneled_phases,
                0,
                'expected thin 0.5u slab at tail of M=35 DepthTestCubes to reproduce retail delay:1 tunneling!',
            )

            # Case 2: Budgeted thick slab at tail of M=6 list (timing budget predicts PASS -> 100% catch!)
            budget_safe = evaluate_death_slab_timing(box_count=6, slab_thickness=12.0, drop_height=10.0)
            self.assertTrue(budget_safe.passes)
            nmo_safe = self._build_two_deck_polling_fixture(
                root / 'thick_m6',
                box_count=6,
                slab_thickness=12.0,
                slab_top_y=-10.0,
            )
            # Sweep 7 consecutive start frames (covering a complete M+1=7 iterator period!)
            for start_f in range(320, 327):
                tr = run_route_probe_ivp(
                    nmo_safe,
                    [(20.0, 0.0)],
                    frames=start_f + 350,
                    start_frame=start_f,
                    nmo_bin=self.nmo,
                    game_dir=self.game,
                )
                self.assertTrue(
                    tr.falls,
                    f'budgeted thick slab (M=6, T=12.0u) missed Ball Off at start_frame={start_f}!',
                )
                first_fall = tr.falls[0]
                min_y_before_fall = min(
                    (y for fr, _, x, y, _ in tr.ball_trace if fr <= first_fall and x > 2.0),
                    default=0.0,
                )
                self.assertGreater(
                    min_y_before_fall,
                    -25.0,
                    f'ball reached lower deck (min_y={min_y_before_fall:.2f}) before Ball Off at start_frame={start_f}',
                )


if __name__ == '__main__':
    unittest.main()
