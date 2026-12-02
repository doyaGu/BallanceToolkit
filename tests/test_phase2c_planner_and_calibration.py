"""Phase 2C verification suite:
  1. IVP empirically measured stable-traversal calibration table & identity.
  2. Deterministic 3D obstacle-avoiding A* router:
     - Single-bottleneck local undo/re-route fixture.
     - Explicit 3-class failure diagnostics (`invalid_constraint`,
       `priority_conflict`, `budget_exhausted`).
     - Non-2.5u grid port (X=12.39) + sloped incoming port zero-gap seam + live IVP.
  3. Input-order permutation determinism & override conflict rejection +
     `incremental.py` cache-key alignment.
  4. Pure-topology 3-deck (`0 / -20 / -40`) multi-branch + ALL 4 decoy classes
     (`decoy_deadend`, `decoy_trap`, `decoy_loopback`, `decoy_gate`) sample map
     compiled from `level_graph.json` -> `route.json` -> `.nmo` and verified end-to-end
     in live retail `Gameplay.nmo` + IVP.
"""

from __future__ import annotations

import copy
import json
import os
import random
import shutil
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ballance.core import project as core_project
from ballance.core.nmo import Nmo
from ballance.core.space import Space, Volume, overlap
from ballance.plan import (
    PLANNER_VERSION,
    PlanFailure,
    calibration_sha256,
    load_calibration,
    load_level_graph,
    plan_level_graph,
    planner_identity,
    route_free_segment,
)
from ballance.plan.calibration import validate_grade, validate_vertical_primitive
from ballance.plan.router import CorridorRequest, PortPose, plan_corridor_set
from ballance.route import build as route_build, incremental as route_incremental, layout as route_layout
from ballance.route.assets import Assets
from ballance.route.clashes import clashes
from ballance.verify.routes import (
    VERDICT_FAIL,
    VERDICT_PASS,
    bind_observed_evidence,
    evaluate_decoy_deadend,
    evaluate_decoy_gate,
    evaluate_decoy_loopback,
    evaluate_decoy_trap,
    evaluate_winning_route,
    routes_exit_code,
    run_route_probe_ivp,
    sha256_file,
)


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


def _make_pure_topology_3deck_all_decoys_graph() -> dict:
    """Pure-topology `level_graph.json` featuring:
      - 3 vertical decks: Deck 2 (Y=0), Deck 1 (Y=-20), Deck 0 (Y=-40)
      - 2 distinct intra-sector winning routes (`main`, `alt_south`)
      - ALL 4 decoy classes:
          * `decoy_gate` (`gate_plates_spur` using P_Modul_29 + optional `stone_alcove`)
          * `decoy_deadend` (`deadend_spur` walled blind chamber)
          * `decoy_loopback` (`loopback_drop_spur` one-way -20u vertical drop chute)
          * `decoy_trap` (`trap_rail_spur` open trap rail on Deck 1 -> Ball Off + PR respawn)
      - Layered timing-budgeted `DepthTestCubes` + 2 sectors with CP & Balloon.
    """
    return {
        'schema_version': 1,
        'name': 'Phase2C_PureTopology_3Deck_AllDecoys',
        'start': {'x': 0.0, 'z': 0.0, 'heading': '+x', 'ball': 'Wood'},
        'decks': [
            {'id': 2, 'y': 0.0},
            {'id': 1, 'y': -20.0},
            {'id': 0, 'y': -40.0},
        ],
        'obstacles': [],
        'death_zones': {'mode': 'layered', 'slab_order': 'first', 'strict_budget': True},
        'nodes': [
            {'id': 's1_start', 'sector': 1, 'deck': 2, 'kind': 'start', 'order': 1},
            {'id': 'pre_hub', 'sector': 1, 'deck': 2, 'kind': 'hub', 'order': 2, 'area': [15, 15], 'exit': 'straight'},
            {'id': 'hub_split', 'sector': 1, 'deck': 2, 'kind': 'hub', 'order': 3, 'area': [20, 20], 'exit': 'straight'},
            {'id': 'hub_join', 'sector': 1, 'deck': 2, 'kind': 'hub', 'order': 4, 'area': [20, 20], 'exit': 'straight'},
            {'id': 'hub_loop_top', 'sector': 1, 'deck': 2, 'kind': 'hub', 'order': 5, 'area': [20, 20], 'exit': 'straight'},
            {'id': 'hub_mid', 'sector': 1, 'deck': 1, 'kind': 'hub', 'order': 6, 'area': [20, 20], 'exit': 'straight'},
            {'id': 'hub_low', 'sector': 1, 'deck': 0, 'kind': 'hub', 'order': 7, 'area': [20, 20], 'exit': 'straight'},
            {'id': 's2_start', 'sector': 2, 'deck': 0, 'kind': 'start', 'order': 1},
        ],
        'edges': [
            # Sector 1 Main Spine (Deck 2 -> drop_shaft -20 -> Deck 1 -> drop_shaft -20 -> Deck 0 -> CP)
            {'id': 'e_entry', 'from': 's1_start', 'to': 'pre_hub', 'sector': 1, 'role': 'main', 'kind': 'road', 'priority': 1, 'params': {'length': 10.0}},
            {'id': 'e_pre_to_split', 'from': 'pre_hub', 'to': 'hub_split', 'sector': 1, 'role': 'main', 'kind': 'road', 'priority': 1, 'params': {'length': 10.0}},
            {'id': 'e_main_mid', 'from': 'hub_split', 'to': 'hub_join', 'sector': 1, 'role': 'main', 'kind': 'road', 'priority': 1, 'params': {'length': 25.0}},
            {'id': 'e_join_to_loop', 'from': 'hub_join', 'to': 'hub_loop_top', 'sector': 1, 'role': 'main', 'kind': 'road', 'priority': 1, 'params': {'length': 15.0}},
            {
                'id': 'e_drop_2_to_1',
                'from': 'hub_loop_top',
                'to': 'hub_mid',
                'sector': 1,
                'role': 'main',
                'kind': 'drop_shaft',
                'priority': 1,
                'params': {
                    'lip': 5.0,
                    'landing': [30, 20],
                    'landing_radius': 9.0,
                    'exit': 'straight',
                    'after_steps': [{'road': 10.0}],
                },
            },
            {
                'id': 'e_drop_1_to_0',
                'from': 'hub_mid',
                'to': 'hub_low',
                'sector': 1,
                'role': 'main',
                'kind': 'drop_shaft',
                'priority': 1,
                'params': {
                    'lip': 5.0,
                    'landing': [30, 20],
                    'landing_radius': 9.0,
                    'exit': 'straight',
                    'after_steps': [{'road': 10.0}],
                },
            },
            {'id': 'e_s1_exit', 'from': 'hub_low', 'to': None, 'sector': 1, 'role': 'main', 'kind': 'road', 'priority': 1, 'params': {'length': 15.0}},
            # Sector 2 Main Spine -> Balloon
            {'id': 'e_s2_run', 'from': 's2_start', 'to': None, 'sector': 2, 'role': 'main', 'kind': 'road', 'priority': 1, 'params': {'length': 20.0}},
            # Optional Stone trafo alcove off pre_hub (used by locked decoy_gate run)
            {
                'id': 'stone_alcove',
                'from': 'pre_hub',
                'to': None,
                'sector': 1,
                'role': 'optional',
                'kind': 'trafo_alcove',
                'side': 'left',
                'priority': 2,
                'params': {'trafo': 'Stone', 'approach': 5.0, 'turnaround': [15, 15]},
            },
            # Parallel intra-sector winning branch (`alt_main`)
            {
                'id': 'alt_south',
                'from': 'hub_split',
                'to': 'hub_join',
                'sector': 1,
                'role': 'alt_main',
                'kind': 'road',
                'side': 'right',
                'priority': 2,
                'params': {'out_length': 15.0, 'mid_length': 40.0, 'in_length': 15.0},
            },
            # Decoy Class 1: `decoy_gate` (same door P_Modul_29: Stone blocked, Wood allowed)
            {
                'id': 'gate_plates_spur',
                'from': 'hub_split',
                'to': None,
                'sector': 1,
                'role': 'decoy_gate',
                'kind': 'gate_plates',
                'side': 'left',
                'priority': 3,
                'params': {'module': 'P_Modul_29', 'blocked_ball': 'Stone', 'allowed_ball': 'Wood', 'approach': 10.0, 'far_length': 15.0},
            },
            # Decoy Class 2: `decoy_deadend` (walled blind chamber)
            {
                'id': 'deadend_spur',
                'from': 'hub_join',
                'to': None,
                'sector': 1,
                'role': 'decoy_deadend',
                'kind': 'deadend',
                'side': 'left',
                'priority': 3,
                'params': {'approach': 10.0, 'chamber': [25, 15], 'blocks': [[17.5, -2.5, 5.0], [17.5, 2.5, 5.0]], 'end_wall_offset': -3.0},
            },
            # Decoy Class 3: `decoy_loopback` (one-way vertical drop chute from Deck 2 -> Deck 1 level)
            {
                'id': 'loopback_drop_spur',
                'from': 'hub_loop_top',
                'to': 'hub_mid',
                'sector': 1,
                'role': 'decoy_loopback',
                'kind': 'loopback_drop',
                'side': 'right',
                'priority': 3,
                'params': {'approach': 10.0, 'lip': 5.0, 'landing_area': [25, 15], 'landing_radius': 7.0, 'post_length': 15.0},
            },
            # Decoy Class 4: `decoy_trap` (open rail trap on Deck 1 -> Ball Off + PR respawn)
            {
                'id': 'trap_rail_spur',
                'from': 'hub_mid',
                'to': None,
                'sector': 1,
                'role': 'decoy_trap',
                'kind': 'trap_rail',
                'side': 'left',
                'priority': 3,
                'params': {'trap_mode': 'death', 'approach': 5.0, 'rail_length': 15.0},
            },
        ],
    }


class Phase2CPlannerUnitTests(unittest.TestCase):
    def test_calibration_table_schema_identity_and_stone_vs_wood_bounds(self):
        cal = load_calibration()
        self.assertEqual(cal['classification'], 'empirically_measured_stable_range')
        self.assertAlmostEqual(cal['measurement_environment']['frame_ms'], 16.667, places=3)
        self.assertEqual(len(calibration_sha256()), 64)
        ident = planner_identity()
        self.assertEqual(ident['planner_version'], PLANNER_VERSION)
        self.assertEqual(ident['calibration_sha256'], calibration_sha256())

        # Empirically measured divergence: Wood climbs 0.35 cleanly, Stone fails at 0.35 (stable <= 0.30).
        self.assertIsNone(validate_grade('Wood', 'narrow_v_road', 0.35))
        self.assertIsNotNone(validate_grade('Stone', 'narrow_v_road', 0.35))
        self.assertIsNone(validate_grade('Stone', 'narrow_v_road', 0.30))

        # Paper rides fan_shaft up to 15u; Wood/Stone cannot.
        self.assertIsNone(validate_vertical_primitive('Paper', 'fan_shaft', rise=15.0))
        self.assertIsNotNone(validate_vertical_primitive('Wood', 'fan_shaft', rise=10.0))
        self.assertIsNotNone(validate_vertical_primitive('Stone', 'fan_shaft', rise=10.0))

    def test_single_bottleneck_local_undo_reroute_and_three_failure_classes(self):
        # Single-bottleneck arena:
        #   - Barrier wall at X in [32, 38] blocks Z in [-100, -5] and Z in [+5, +22] and Z in [+42, +100].
        #     -> Center narrow bottleneck: Z in [-5, +5] (10u gap -> fits ONLY ONE 5u road!)
        #     -> Wide bypass opening: Z in [+22, +42] (20u gap!)
        #   - Edge B is walled into a left chute Z in [-5, +5] at X in [10, 32] so B CANNOT reach
        #     the Z=+30 bypass; B MUST take the center bottleneck Z=0!
        #   - Edge A (priority 1) starts at X=0 (before B's chute) -> greedily takes Z=0 first!
        #   - Edge B (priority 2) fails because A occupied Z=0 -> deterministic 1-step local undo
        #     promotes B ahead of A, so B takes Z=0 and A routes cleanly through the Z=+30 bypass!
        obstacles = [
            ('wall_south', (32.0, 38.0, -10.0, 20.0, -100.0, -5.0)),
            ('wall_mid', (32.0, 38.0, -10.0, 20.0, 5.0, 22.0)),
            ('wall_north', (32.0, 38.0, -10.0, 20.0, 42.0, 100.0)),
            # Enclose B's start pocket (X in [14, 32], Z in [-5, +5]) so B can only exit through Z=0.
            ('chute_b_north', (12.0, 32.0, -10.0, 20.0, 5.0, 10.0)),
            ('chute_b_south', (12.0, 32.0, -10.0, 20.0, -10.0, -5.0)),
            ('chute_b_back', (10.0, 14.0, -10.0, 20.0, -10.0, 10.0)),
            # Similarly enclose B's target exit pocket on the right of the bottleneck (X in [38, 56])
            ('exit_b_north', (38.0, 58.0, -10.0, 20.0, 5.0, 10.0)),
            ('exit_b_south', (38.0, 58.0, -10.0, 20.0, -10.0, -5.0)),
            ('exit_b_back', (58.0, 62.0, -10.0, 20.0, -10.0, 10.0)),
        ]
        # Wait: Edge A starts at X=-15, Z=0 (can route north around chute_b_back to Z=+30 bypass!)
        # Wait: if A starts at (-15, 0, 0) and chute_b_back is at X=10..14, A can't go straight through Z=0!
        # To make A GREEDILY choose the Z=0 bottleneck when routed first, keep B's start at X=20, Z=0
        # with ONLY north/south walls at X=15..32 (open at X=15 so A CAN go straight through Z=0!).
        obstacles_open_chute = [
            ('wall_south', (32.0, 38.0, -10.0, 20.0, -100.0, -5.0)),
            ('wall_mid', (32.0, 38.0, -10.0, 20.0, 5.0, 22.0)),
            ('wall_north', (32.0, 38.0, -10.0, 20.0, 42.0, 100.0)),
            ('chute_north', (18.0, 32.0, -10.0, 20.0, 5.0, 10.0)),
            ('chute_south', (18.0, 32.0, -10.0, 20.0, -10.0, -5.0)),
            ('exit_north', (38.0, 52.0, -10.0, 20.0, 5.0, 10.0)),
            ('exit_south', (38.0, 52.0, -10.0, 20.0, -10.0, -5.0)),
        ]
        req_a = CorridorRequest(
            edge_id='edge_a_main',
            priority=1,
            start=PortPose(-10.0, 0.0, 0.0, (1.0, 0.0)),
            goal=PortPose(80.0, 0.0, 0.0, (1.0, 0.0)),
            grid_step=5.0,
        )
        req_b = CorridorRequest(
            edge_id='edge_b_side',
            priority=2,
            start=PortPose(22.0, 0.0, 0.0, (1.0, 0.0)),
            goal=PortPose(48.0, 0.0, 0.0, (1.0, 0.0)),
            grid_step=5.0,
        )
        # 1. Confirm A greedily claims Z=0 bottleneck when routed alone!
        sp_solo = Space()
        for oid, bx in obstacles_open_chute:
            sp_solo.add(Volume(f'obstacle:{oid}', 'obstacle', bx))
        solo_a = route_free_segment(req_a, sp_solo)
        self.assertTrue(all(abs(pt[2]) < 1.0 for pt in solo_a.world_points), 'expected A alone to take center bottleneck')

        # 2. Joint routing with [A (prio 1), B (prio 2)] -> 1-step local undo promotes B, A yields to bypass!
        corridors, reroute_log = plan_corridor_set([req_a, req_b], obstacles_open_chute, max_expansions=3000)
        self.assertEqual(set(corridors), {'edge_a_main', 'edge_b_side'})
        self.assertTrue(reroute_log, 'expected local_undo_swap_priority reroute log entry')
        self.assertEqual(reroute_log[0]['promoted_edge'], 'edge_b_side')
        self.assertEqual(reroute_log[0]['yielded_edge'], 'edge_a_main')
        # B holds center bottleneck (Z ~ 0); A detours through north bypass (Z > 20)!
        self.assertTrue(all(abs(pt[2]) < 2.0 for pt in corridors['edge_b_side'].world_points))
        self.assertTrue(any(pt[2] > 20.0 for pt in corridors['edge_a_main'].world_points))
        # Verify zero spatial overlap between A and B!
        for va in corridors['edge_a_main'].volumes:
            for vb in corridors['edge_b_side'].volumes:
                self.assertFalse(overlap(va.box, vb.box), f'overlap between {va.box} and {vb.box}')

        # 3. Failure class #1: `priority_conflict` — close the Z=+30 bypass so BOTH A and B work alone,
        #    yet NO joint non-overlapping solution exists! MUST report `priority_conflict`, NOT unsolvable!
        closed_bypass_obs = [
            ('wall_south', (32.0, 38.0, -10.0, 20.0, -100.0, -5.0)),
            ('wall_north_closed', (32.0, 38.0, -10.0, 20.0, 5.0, 100.0)),
        ]
        with self.assertRaises(PlanFailure) as ctx_pc:
            plan_corridor_set([req_a, req_b], closed_bypass_obs, max_expansions=1500)
        self.assertEqual(ctx_pc.exception.kind, 'priority_conflict')
        self.assertTrue(ctx_pc.exception.details.get('individually_feasible'))

        # 4. Failure class #2: `budget_exhausted` — tiny max_expansions on detoured corridor!
        detour_obs = [('blocker', (15.0, 25.0, -10.0, 20.0, -15.0, 15.0))]
        sp_det = Space()
        sp_det.add(Volume('obstacle:blocker', 'obstacle', detour_obs[0][1]))
        with self.assertRaises(PlanFailure) as ctx_be:
            route_free_segment(
                CorridorRequest(
                    edge_id='tiny_budget',
                    priority=1,
                    start=PortPose(0.0, 0.0, 0.0, (1.0, 0.0)),
                    goal=PortPose(50.0, 0.0, 0.0, (1.0, 0.0)),
                ),
                sp_det,
                max_expansions=4,
            )
        self.assertEqual(ctx_be.exception.kind, 'budget_exhausted')

        # 5. Failure class #3: `invalid_constraint` — Stone climb grade > 0.30, unknown node, or start in obstacle.
        bad_grade_graph = _make_pure_topology_3deck_all_decoys_graph()
        bad_grade_graph['edges'][0]['ball'] = 'Stone'
        bad_grade_graph['edges'][0]['params'] = {'length': 10.0, 'drop': -4.0}  # 0.40 climb > 0.30 Stone limit!
        with self.assertRaises(PlanFailure) as ctx_ic:
            plan_level_graph(bad_grade_graph)
        self.assertEqual(ctx_ic.exception.kind, 'invalid_constraint')

    def test_non_25u_grid_and_sloped_ports_zero_gap_seams(self):
        # Exact Floor_Start exit is X = 7.39 + 5.0 = 12.39 (NOT a multiple of 2.5u!).
        # Followed by a sloped 10u road dropping 2.0u (slope = -0.20) -> ends at (22.39, -2.7, 0.0) in V-datum!
        # Route around an obstacle at X in [32, 38], Z in [-5, +5] to an off-grid target (63.76, -5.2, 11.42)!
        # Note: track.h at Floor_Start exit is -RISE = -0.7, after drop=2.0 is -2.7.
        start_pose = PortPose(22.39, -2.7, 0.0, (1.0, 0.0), slope=-0.20)
        goal_pose = PortPose(68.76, -5.2, 11.42, (1.0, 0.0), slope=0.0)
        obs = Volume('obstacle:mid_pillar', 'obstacle', (38.0, 46.0, -15.0, 10.0, -4.0, 4.0))
        sp = Space()
        sp.add(obs)
        corridor = route_free_segment(
            CorridorRequest(
                edge_id='non_grid_sloped',
                priority=1,
                start=start_pose,
                goal=goal_pose,
                ball_kind='Wood',
                surface='floor_path',
                grid_step=5.0,
            ),
            sp,
            max_expansions=3000,
        )
        # Confirm corridor avoids the obstacle box completely.
        for v in corridor.volumes:
            self.assertFalse(overlap(v.box, obs.box), f'corridor volume {v.box} overlaps obstacle')

        # Embed directly into a standard route.json right after the sloped road at X=22.39 and compile via Layout!
        route = {
            'schema_version': 1,
            'name': 'NonGridSlopedSeamTest',
            'start': {'x': 0.0, 'z': 0.0, 'heading': '+x'},
            'sectors': [
                [
                    {'id': 'sloped-in', 'road': 10.0, 'drop': 2.0},
                    {
                        'id': 'routed-link',
                        'floor_path': {'segments': corridor.segments, 'width': 5.0, 'section': 'v'},
                    },
                    {'id': 'flat-out', 'road': 15.0},
                ],
                [{'id': 's2-run', 'road': 15.0}],
            ],
        }
        lay = route_layout.Layout(route)
        self.assertEqual(lay.open_connections, [], f'unexpected seam cracks: {lay.open_connections}')
        # Verify the exact non-2.5u goal coordinates were hit without snapping!
        routed_seg = next(s for s in lay.main_segments if s['entity_id'].endswith('/routed-link'))
        self.assertAlmostEqual(routed_seg['start_pos'][0], 22.39, places=4)
        self.assertAlmostEqual(routed_seg['end_pos'][0], 68.76, places=3)
        self.assertAlmostEqual(routed_seg['end_pos'][2], 11.42, places=3)
        with tempfile.TemporaryDirectory() as tmp:
            self.assertEqual(clashes(lay, Assets(Path(tmp), [], [], None)), [])

    def test_input_order_permutation_determinism_override_conflicts_and_cache_identity(self):
        base_graph = _make_pure_topology_3deck_all_decoys_graph()
        base_plan = plan_level_graph(base_graph, verify_exact=True)
        base_json = json.dumps(base_plan.route, sort_keys=True, separators=(',', ':'))

        # 1. Permutation determinism: shuffle ALL lists across 5 seeds -> byte-identical output!
        for seed in (11, 29, 47, 103, 999):
            rng = random.Random(seed)
            shuffled = copy.deepcopy(base_graph)
            rng.shuffle(shuffled['decks'])
            rng.shuffle(shuffled['nodes'])
            rng.shuffle(shuffled['edges'])
            res = plan_level_graph(shuffled, verify_exact=True)
            self.assertEqual(res.graph_sha256, base_plan.graph_sha256)
            self.assertEqual(
                json.dumps(res.route, sort_keys=True, separators=(',', ':')),
                base_json,
                f'output diverged on input permutation seed={seed}',
            )

        # 2. Valid override applies cleanly; orphan or kind-changing override MUST fail explicitly!
        with_ok_ov = copy.deepcopy(base_graph)
        with_ok_ov['overrides'] = {'e_s2_run': {'set': {'road': 25.0}}}
        res_ov = plan_level_graph(with_ok_ov, verify_exact=True)
        s2_piece = next(p for p in res_ov.route['sectors'][1] if p['id'] == 'e_s2_run')
        self.assertEqual(s2_piece['road'], 25.0)

        with_orphan_ov = copy.deepcopy(base_graph)
        with_orphan_ov['overrides'] = {'nonexistent_piece_id': {'set': {'road': 25.0}}}
        with self.assertRaises(PlanFailure) as ctx_or:
            plan_level_graph(with_orphan_ov)
        self.assertEqual(ctx_or.exception.kind, 'invalid_constraint')
        self.assertIn('override conflict', str(ctx_or.exception))

        with_bad_kind_ov = copy.deepcopy(base_graph)
        with_bad_kind_ov['overrides'] = {'e_s2_run': {'set': {'turn': 'left'}, 'remove': ['road']}}
        with self.assertRaises(PlanFailure) as ctx_bk:
            plan_level_graph(with_bad_kind_ov)
        self.assertEqual(ctx_bk.exception.kind, 'invalid_constraint')

        # 3. Planner version & calibration hash participate in incremental.py cache keys!
        k_orig = route_incremental.keys(base_plan.route, None)
        mutated_cal = copy.deepcopy(base_plan.route)
        mutated_cal['planner_meta']['calibration_sha256'] = '0' * 64
        k_mut = route_incremental.keys(mutated_cal, None)
        self.assertNotEqual(k_orig, k_mut, 'changing calibration_sha256 must invalidate incremental keys')


class Phase2CLiveIvpTests(unittest.TestCase):
    """Live retail Gameplay.nmo + IVP verification of Phase 2C planned maps."""

    @classmethod
    def setUpClass(cls) -> None:
        cls.nmo = _find_nmo()
        cls.elements = _find_dir('BALLANCE_ELEMENTS_DIR')
        cls.game = _find_dir('BALLANCE_GAME_DIR', 'BALLANCE_GAME')
        if cls.nmo is None or cls.elements is None or cls.game is None:
            raise unittest.SkipTest('requires NMO, BALLANCE_ELEMENTS_DIR, and BALLANCE_GAME_DIR')

    def _build_and_pack(self, route: dict, work_dir: Path, name: str) -> Path:
        self.assertEqual(route_build.build(route, work_dir, self.elements, name), 0)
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
        return nmo_out

    def test_non_grid_sloped_routed_corridor_traversable_in_live_ivp(self):
        start_pose = PortPose(22.39, -2.7, 0.0, (1.0, 0.0), slope=-0.20)
        goal_pose = PortPose(68.76, -5.2, 11.42, (1.0, 0.0), slope=0.0)
        sp = Space()
        sp.add(Volume('obstacle:mid_pillar', 'obstacle', (38.0, 46.0, -15.0, 10.0, -4.0, 4.0)))
        corridor = route_free_segment(
            CorridorRequest(
                edge_id='non_grid_sloped',
                priority=1,
                start=start_pose,
                goal=goal_pose,
                ball_kind='Wood',
                surface='floor_path',
                grid_step=5.0,
            ),
            sp,
        )
        route = {
            'schema_version': 1,
            'name': 'Phase2C_NonGridSloped_Live',
            'start': {'x': 0.0, 'z': 0.0, 'heading': '+x'},
            'sectors': [
                [
                    {'id': 'sloped-in', 'road': 10.0, 'drop': 2.0},
                    {
                        'id': 'routed-link',
                        'floor_path': {'segments': corridor.segments, 'width': 5.0, 'section': 'v'},
                    },
                    {'id': 'flat-out', 'road': 15.0},
                ],
                [{'id': 's2-run', 'road': 15.0}],
            ],
        }
        with tempfile.TemporaryDirectory(prefix='phase2c-nongrid-') as tmp:
            work = Path(tmp) / 'proj'
            nmo_path = self._build_and_pack(route, work, 'NonGridSloped')
            pts = json.loads((work / 'route_points.json').read_text(encoding='utf-8'))
            tr = run_route_probe_ivp(
                nmo_path,
                pts,
                frames=3200,
                nmo_bin=self.nmo,
                game_dir=self.game,
                native_waypoints=True,
            )
            self.assertIsNotNone(tr.finished_frame, f'non-grid sloped corridor failed to finish (falls={tr.falls})')
            self.assertEqual(tr.falls, [], f'non-grid sloped corridor suffered falls: {tr.falls}')

    def test_pure_topology_3deck_multibranch_all_4_decoys_in_live_ivp(self):
        graph = _make_pure_topology_3deck_all_decoys_graph()
        plan = plan_level_graph(graph, verify_exact=True)
        route = plan.route

        with tempfile.TemporaryDirectory(prefix='phase2c-3deck-all-') as tmp:
            work = Path(tmp) / 'planned_3deck'
            nmo_path = self._build_and_pack(route, work, 'Planned3DeckAllDecoys')
            nmo_sha = sha256_file(nmo_path)
            rw = json.loads((work / 'routes_witness.json').read_text(encoding='utf-8'))
            self.assertIsNone(rw['observed_evidence'])
            probes = {p['probe_id']: p for p in rw['planned_probes']}
            self.assertEqual(
                set(probes),
                {'main', 'alt_south', 'gate_plates_spur', 'deadend_spur', 'loopback_drop_spur', 'trap_rail_spur'},
            )

            # 1. Winning route 1 (`main`, across all 3 decks 0 -> -20 -> -40 -> CP -> Balloon)
            tr_main = run_route_probe_ivp(
                nmo_path,
                probes['main']['steer_waypoints_3d'],
                frames=4600,
                nmo_bin=self.nmo,
                game_dir=self.game,
            )
            rep_main = evaluate_winning_route(probes['main'], tr_main, expected_nmo_sha256=nmo_sha)
            self.assertEqual(rep_main['verdict'], VERDICT_PASS, rep_main)

            # 2. Winning route 2 (`alt_south`, parallel intra-sector loop -> all 3 decks -> Balloon)
            tr_alt = run_route_probe_ivp(
                nmo_path,
                probes['alt_south']['steer_waypoints_3d'],
                frames=5000,
                nmo_bin=self.nmo,
                game_dir=self.game,
            )
            rep_alt = evaluate_winning_route(probes['alt_south'], tr_alt, expected_nmo_sha256=nmo_sha)
            self.assertEqual(rep_alt['verdict'], VERDICT_PASS, rep_alt)
            # Witness-swap anti-aliasing control
            self.assertEqual(
                evaluate_winning_route(probes['alt_south'], tr_main, expected_nmo_sha256=nmo_sha)['verdict'],
                VERDICT_FAIL,
            )

            # 3. Decoy Class 1: `decoy_deadend` (`deadend_spur`)
            tr_de = run_route_probe_ivp(
                nmo_path,
                probes['deadend_spur']['steer_waypoints_3d'],
                frames=2800,
                nmo_bin=self.nmo,
                game_dir=self.game,
            )
            rep_de = evaluate_decoy_deadend(probes['deadend_spur'], tr_de, expected_nmo_sha256=nmo_sha)
            self.assertEqual(rep_de['verdict'], VERDICT_PASS, rep_de)

            # 4. Decoy Class 2: `decoy_trap` (`trap_rail_spur` on Deck 1 -> Ball Off + PR_Resetpoint_01)
            tr_trap = run_route_probe_ivp(
                nmo_path,
                probes['trap_rail_spur']['steer_waypoints_3d'],
                frames=3800,
                nmo_bin=self.nmo,
                game_dir=self.game,
            )
            rep_trap = evaluate_decoy_trap(probes['trap_rail_spur'], tr_trap, expected_nmo_sha256=nmo_sha)
            self.assertEqual(rep_trap['verdict'], VERDICT_PASS, rep_trap)

            # 5. Decoy Class 3: `decoy_loopback` (`loopback_drop_spur`: forward drop -> stable landing
            #    + post_landing crossing; reverse push back toward upper cliff cannot climb 20u!)
            lb_probe = probes['loopback_drop_spur']
            tr_lb_fwd = run_route_probe_ivp(
                nmo_path,
                lb_probe['steer_waypoints_3d'],
                frames=3400,
                nmo_bin=self.nmo,
                game_dir=self.game,
            )
            # Reverse climb-back run: drop onto landing surface, then push straight back toward entry_section!
            entry_c = lb_probe['contract']['entry_section']['center']
            land_c = lb_probe['contract']['landing_surface']['center']
            prefix_to_land = lb_probe['steer_waypoints_3d'][:-1]
            tr_lb_rev = run_route_probe_ivp(
                nmo_path,
                prefix_to_land + [land_c, entry_c],
                frames=3200,
                nmo_bin=self.nmo,
                game_dir=self.game,
            )
            # Filter reverse trace to frames AFTER the ball first settles on the lower landing pad
            # (simulating starting reverse climb pressure from the settled lower landing pad).
            land_y = lb_probe['contract']['landing_surface']['y']
            settle_f = next(
                (
                    fr
                    for fr, _, x, y, z in tr_lb_rev.ball_trace
                    if abs(x - land_c[0]) < 4.5 and abs(z - land_c[2]) < 4.5 and abs(y - (land_y + 2.0)) < 1.2
                ),
                None,
            )
            self.assertIsNotNone(settle_f, 'reverse climb run did not reach lower landing pad')
            from ballance.verify.routes import RouteRunTrace

            # Stop the reverse climb-back attempt at first Ball Off after settling so a
            # post-death respawn back to Sector 1's upper PR_Resetpoint_01 is not mistaken
            # for physically climbing the 20u cliff.
            end_f = next((f for f in tr_lb_rev.falls if f >= settle_f), tr_lb_rev.last_frame)
            rev_post_trace = RouteRunTrace(
                nmo_sha256=tr_lb_rev.nmo_sha256,
                ball_trace=[p for p in tr_lb_rev.ball_trace if settle_f <= p[0] <= end_f],
                steer_inputs=[inp for inp in tr_lb_rev.steer_inputs if settle_f <= inp[0] <= end_f],
                checkpoints=[c for c in tr_lb_rev.checkpoints if settle_f <= c <= end_f],
                falls=[f for f in tr_lb_rev.falls if settle_f <= f <= end_f],
                finished_frame=None,
                last_frame=end_f,
            )
            rep_lb = evaluate_decoy_loopback(lb_probe, tr_lb_fwd, rev_post_trace, expected_nmo_sha256=nmo_sha)
            self.assertEqual(rep_lb['verdict'], VERDICT_PASS, rep_lb)

            # 6. Decoy Class 4: `decoy_gate` (`gate_plates_spur`: Stone blocked vs Wood unlocked on SAME door!)
            gate_probe = probes['gate_plates_spur']
            gate_wps = gate_probe['steer_waypoints_3d']
            tr_gate_unlocked = run_route_probe_ivp(
                nmo_path,
                gate_wps,
                frames=2400,
                nmo_bin=self.nmo,
                game_dir=self.game,
            )
            lay = route_layout.Layout(route)
            alcove_br = next(b for b in lay.branch_records if b['branch_id'] == 'stone_alcove')
            trafo_p = next(p for p in alcove_br['pieces'] if p['what'] == 'trafo')
            alcove_mid = [
                (trafo_p['start_pos'][0] + trafo_p['end_pos'][0]) / 2.0,
                trafo_p['start_pos'][1],
                (trafo_p['start_pos'][2] + trafo_p['end_pos'][2]) / 2.0,
            ]
            pre_seg = next(s for s in lay.main_segments if s['name'] == 'pre_hub')
            pre_mid = [
                (pre_seg['start_pos'][0] + pre_seg['end_pos'][0]) / 2.0,
                pre_seg['start_pos'][1],
                (pre_seg['start_pos'][2] + pre_seg['end_pos'][2]) / 2.0,
            ]
            after_pre = [wp for wp in gate_wps if wp[0] > pre_mid[0] + 2.0]
            locked_wps = [
                gate_wps[0],
                pre_mid,
                alcove_br['entry_pos'],
                alcove_mid,
                alcove_br['entry_pos'],
                pre_mid,
                *after_pre,
            ]
            tr_gate_locked = run_route_probe_ivp(
                nmo_path,
                locked_wps,
                frames=3200,
                nmo_bin=self.nmo,
                game_dir=self.game,
            )
            rep_gate = evaluate_decoy_gate(gate_probe, tr_gate_locked, tr_gate_unlocked, expected_nmo_sha256=nmo_sha)
            self.assertEqual(rep_gate['verdict'], VERDICT_PASS, rep_gate)

            # Bind ALL 6 probe results (2 winning routes + all 4 decoy classes) to .nmo SHA-256!
            all_reports = [rep_main, rep_alt, rep_gate, rep_de, rep_lb, rep_trap]
            bound = bind_observed_evidence(rw, nmo_path, all_reports)
            self.assertTrue(bound['observed_evidence']['all_passed'], all_reports)
            self.assertEqual(routes_exit_code(all_reports, expected_probe_ids=list(probes)), 0)


if __name__ == '__main__':
    unittest.main()
