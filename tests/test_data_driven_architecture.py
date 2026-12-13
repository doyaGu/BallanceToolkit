"""Regression tests for the data-driven registries, declarative specs, and unified CLI."""

from __future__ import annotations

import io
import json
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ballance import cli
from ballance.core.diagnostics import Diagnostic, GateResult, overall_gate_status
from ballance.core.formula import FORMULAS
from ballance.core.path import SEGMENTS
from ballance.core.registry import list_spec_files, load_spec
from ballance.core.scripts import SCRIPT_EMITTERS, SCRIPT_SCHEDULERS, VISUAL_SCRIPT_KINDS
from ballance.core.types import BALL_KINDS, normalize_ball_kind
from ballance.extract.check import LEVEL_CHECK_RULES, Report
from ballance.game import death_zone_timing
from ballance.kit.sculpt import PRIMITIVES
from ballance.plan import (
    BRANCH_EMITTERS,
    MAIN_EDGE_EMITTERS,
    NODE_EMITTERS,
    PLAN_CATALOG,
    PlanFailure,
    load_calibration,
    load_level_graph,
    plan_level_graph,
)
from ballance.plan.calibration import validate_vertical_primitive
from ballance.rooms import LINK_EMITTERS, ROOM_CATALOG
from ballance.route import layered_falls, templates
from ballance.route.adapters.dispatch import PIECE_REGISTRY
from ballance.route.ir.specs import PIECE_CATALOG
from ballance.route.scripts import ROUTE_SCRIPT_COMPILERS
from ballance.verify.gates import VERIFICATION_GATES, to_gate_results
from ballance.verify.report import summary as verify_summary
from ballance.verify.scripts import VISUAL_SAMPLE_VERIFIERS
from ballance.view.diagnostic_export import ALL_DIAGNOSTIC_LAYERS, DIAGNOSTIC_LAYER_BUILDERS


class DataDrivenArchitectureTests(unittest.TestCase):
    def test_all_declarative_specs_load_and_drive_shared_defaults(self) -> None:
        spec_names = [p.stem for p in list_spec_files()]
        self.assertEqual(
            spec_names,
            [
                'game_rules',
                'gltf_rules',
                'mechanism_rules',
                'physics_calibration',
                'piece_catalog',
                'plan_archetypes',
                'room_catalog',
                'script_rules',
            ],
        )
        for name in spec_names:
            data = load_spec(name)
            self.assertEqual(data['schema_version'], 1)

        cal = load_calibration()['measurement_environment']
        self.assertAlmostEqual(
            death_zone_timing.DEFAULT_GRAVITY_PER_FRAME2,
            cal['gravity_per_frame2'],
        )
        self.assertAlmostEqual(
            death_zone_timing.DEFAULT_MAX_HORIZ_SPEED_PER_FRAME,
            cal['max_horiz_speed_per_frame'],
        )
        self.assertAlmostEqual(death_zone_timing.DEFAULT_FRAME_MS, cal['frame_ms'])
        self.assertEqual(BALL_KINDS, ('Wood', 'Stone', 'Paper'))
        self.assertEqual(normalize_ball_kind('Ball_Stone'), 'Stone')
        self.assertEqual(normalize_ball_kind('paper'), 'Paper')

    def test_registries_are_complete_and_consistent(self) -> None:
        self.assertEqual(set(FORMULAS.names()), {'wave', 'weave', 'eased_turn'})
        self.assertTrue(set(FORMULAS.names()).issubset(set(SEGMENTS.names())))
        self.assertEqual(
            set(PRIMITIVES.names()),
            {'box', 'cylinder', 'ring', 'bipyramid', 'arch', 'sweep', 'tunnel'},
        )
        self.assertEqual(set(PIECE_CATALOG.all_kinds()), set(PIECE_REGISTRY.names()))
        self.assertEqual(set(ROOM_CATALOG.link_kinds()), set(LINK_EMITTERS.names()))
        self.assertEqual(set(PLAN_CATALOG.node_kinds), set(NODE_EMITTERS.names()))
        self.assertEqual(set(PLAN_CATALOG.branch_archetype_names), set(BRANCH_EMITTERS.names()))
        self.assertGreaterEqual(len(MAIN_EDGE_EMITTERS), 7)
        self.assertGreaterEqual(len(LEVEL_CHECK_RULES), 12)
        self.assertGreaterEqual(len(VERIFICATION_GATES), 12)
        self.assertEqual(set(DIAGNOSTIC_LAYER_BUILDERS.names()), set(ALL_DIAGNOSTIC_LAYERS))
        self.assertEqual(
            set(SCRIPT_EMITTERS.names()),
            {'shuttle', 'waypoints', 'bob', 'rotate', 'physics_elevator', 'latch'},
        )
        self.assertEqual(set(SCRIPT_SCHEDULERS.names()), set(SCRIPT_EMITTERS.names()))
        self.assertEqual(set(ROUTE_SCRIPT_COMPILERS.names()), set(SCRIPT_EMITTERS.names()))
        self.assertEqual(set(VISUAL_SAMPLE_VERIFIERS.names()), set(VISUAL_SCRIPT_KINDS))

    def test_mirror_covers_helix_switchback_fan_shaft_and_room(self) -> None:
        mirrored_helix = templates.mirror(
            {'helix': {'radius': 14.0, 'turns': 1.0, 'pitch': -12.0, 'direction': 'right'}}
        )
        self.assertEqual(mirrored_helix['helix']['direction'], 'left')

        mirrored_sb = templates.mirror(
            {'switchback': {'legs': 3, 'leg_length': 25.0, 'leg_rise': 6.0, 'turn': 'left'}}
        )
        self.assertEqual(mirrored_sb['switchback']['turn'], 'right')

        mirrored_fan = templates.mirror(
            {'fan_shaft': {'area': [15, 15], 'rise': 15.0, 'fan_at': [7.5, 2.5]}, 'exit': 'left'}
        )
        self.assertEqual(mirrored_fan['fan_shaft']['fan_at'], [7.5, -2.5])
        self.assertEqual(mirrored_fan['exit'], 'right')

        mirrored_room = templates.mirror(
            {
                'room': {
                    'exit_dir': '+z',
                    'tiles': [{'id': 't0', 'gx': 0, 'gz': 2, 'open_sides': ['+z', '-x']}],
                    'links': [{'u': 't0', 'v': 't1', 'dir': '-z'}],
                    'stoppers': [{'tile': 't0', 'side': '+z'}],
                }
            }
        )
        self.assertEqual(mirrored_room['room']['exit_dir'], '-z')
        self.assertEqual(mirrored_room['room']['tiles'][0]['gz'], -2)
        self.assertEqual(mirrored_room['room']['tiles'][0]['open_sides'], ['-z', '-x'])
        self.assertEqual(mirrored_room['room']['links'][0]['dir'], '+z')
        self.assertEqual(mirrored_room['room']['stoppers'][0]['side'], '-z')

    def test_layered_falls_covers_log_and_trough_on_branches_consistently(self) -> None:
        class _DummyLayout:
            vertical_corridors = []
            main_segments = []
            branch_records = [
                {
                    'branch_id': 'br1',
                    'pieces': [
                        {
                            'entity_id': 'route/br1/log',
                            'what': 'log',
                            'start_pos': [0.0, 0.0, 0.0],
                            'end_pos': [10.0, 0.0, 0.0],
                            'width': 5.0,
                        },
                        {
                            'entity_id': 'route/br1/trough',
                            'what': 'trough',
                            'start_pos': [10.0, 0.0, 0.0],
                            'end_pos': [20.0, 0.0, 0.0],
                            'width': 5.0,
                        },
                    ],
                }
            ]

        corridors = layered_falls.collect_legal_corridors(_DummyLayout())
        kinds = {c['kind'] for c in corridors}
        self.assertIn('sloped:log', kinds)
        self.assertIn('sloped:trough', kinds)

    def test_plan_validates_switchback_clearance_role_kind_and_emits_chamber(self) -> None:
        # 1. Calibration validates switchback_min_pair_clearance (10.2u)
        self.assertIsNotNone(validate_vertical_primitive('Wood', 'switchback', leg_rise=4.0))
        self.assertIsNone(validate_vertical_primitive('Wood', 'switchback', leg_rise=6.0))

        base_graph = {
            'schema_version': 1,
            'start': {'x': 0, 'z': 0, 'heading': '+x', 'ball': 'Wood'},
            'decks': [{'id': 0, 'y': 0.0}],
            'nodes': [
                {'id': 's1_start', 'kind': 'start', 'sector': 1, 'deck': 0, 'order': 0},
                {'id': 's1_chamber', 'kind': 'chamber', 'sector': 1, 'deck': 0, 'order': 1, 'area': [20, 20]},
                {'id': 's1_cp', 'kind': 'checkpoint', 'sector': 1, 'deck': 0, 'order': 2},
                {'id': 's2_start', 'kind': 'start', 'sector': 2, 'deck': 0, 'order': 0},
                {'id': 's2_goal', 'kind': 'goal', 'sector': 2, 'deck': 0, 'order': 1},
            ],
            'edges': [
                {'id': 'e_in', 'from': 's1_start', 'to': 's1_chamber', 'sector': 1, 'role': 'main', 'kind': 'road', 'params': {'length': 15}},
                {'id': 'e_out', 'from': 's1_chamber', 'to': 's1_cp', 'sector': 1, 'role': 'main', 'kind': 'road', 'params': {'length': 15}},
                {'id': 'e_s2', 'from': 's2_start', 'to': 's2_goal', 'sector': 2, 'role': 'main', 'kind': 'road', 'params': {'length': 20}},
            ],
        }
        # Chamber node now emits a real area piece with railings instead of being dropped.
        planned = plan_level_graph(base_graph)
        chamber_pieces = [p for p in planned.route['sectors'][0] if p.get('id') == 's1_chamber']
        self.assertEqual(len(chamber_pieces), 1)
        self.assertEqual(chamber_pieces[0]['area'], [20.0, 20.0])
        self.assertEqual(chamber_pieces[0]['railings'], 'both')

        # 2. Switchback below pair clearance fails graph validation fast as invalid_constraint
        bad_sb = json.loads(json.dumps(base_graph))
        bad_sb['edges'][0] = {
            'id': 'e_sb',
            'from': 's1_start',
            'to': 's1_chamber',
            'sector': 1,
            'role': 'main',
            'kind': 'switchback',
            'params': {'legs': 3, 'leg_length': 25.0, 'leg_rise': 4.0},
        }
        with self.assertRaises(PlanFailure) as ctx:
            load_level_graph(bad_sb)
        self.assertEqual(ctx.exception.kind, 'invalid_constraint')
        self.assertEqual(ctx.exception.to_diagnostic().code, 'invalid_constraint')

        # 3. Mismatched (role, kind) fails graph validation fast
        bad_role = json.loads(json.dumps(base_graph))
        bad_role['edges'][0]['kind'] = 'trap_rail'
        with self.assertRaises(PlanFailure) as ctx2:
            load_level_graph(bad_role)
        self.assertEqual(ctx2.exception.kind, 'invalid_constraint')

    def test_diagnostics_report_and_gate_registry(self) -> None:
        rep = Report()
        rep.add('warning', 'sample_warn', 'something needs attention', count=2)
        diags = rep.diagnostics()
        self.assertEqual(len(diags), 1)
        self.assertIsInstance(diags[0], Diagnostic)
        self.assertEqual(diags[0].code, 'sample_warn')
        self.assertEqual(diags[0].details, {'count': 2})

        fake_report = {
            'status': 'passed',
            'checks': {
                'geometry': {'status': 'passed', 'findings': []},
                'connections': {'status': 'passed', 'count': 4, 'transitions': 1},
                'play': {'status': 'skipped', 'reason': 'Not requested.'},
            },
        }
        lines = verify_summary(fake_report)
        self.assertTrue(any('geometry: passed — 0 findings' in line for line in lines))
        self.assertTrue(any('connections: passed — 4 joints, 1 authored transitions' in line for line in lines))
        results = to_gate_results(fake_report)
        self.assertTrue(all(isinstance(r, GateResult) for r in results))
        self.assertEqual(overall_gate_status([r.status for r in results]), 'passed')

    def test_unified_cli_catalog_plan_build_and_pipeline(self) -> None:
        buf = io.StringIO()
        with redirect_stdout(buf):
            rc = cli.main(['catalog', 'pieces', '--json'])
        self.assertEqual(rc, 0)
        cat_out = json.loads(buf.getvalue())
        self.assertEqual(set(cat_out['pieces']['kinds']), set(PIECE_CATALOG.all_kinds()))

        graph = {
            'schema_version': 1,
            'start': {'x': 0, 'z': 0, 'heading': '+x', 'ball': 'Wood'},
            'decks': [{'id': 0, 'y': 0.0}],
            'nodes': [
                {'id': 's1_start', 'kind': 'start', 'sector': 1, 'deck': 0, 'order': 0},
                {'id': 's1_cp', 'kind': 'checkpoint', 'sector': 1, 'deck': 0, 'order': 1},
                {'id': 's2_start', 'kind': 'start', 'sector': 2, 'deck': 0, 'order': 0},
                {'id': 's2_goal', 'kind': 'goal', 'sector': 2, 'deck': 0, 'order': 1},
            ],
            'edges': [
                {'id': 'e1', 'from': 's1_start', 'to': 's1_cp', 'sector': 1, 'role': 'main', 'kind': 'road', 'params': {'length': 20}},
                {'id': 'e2', 'from': 's2_start', 'to': 's2_goal', 'sector': 2, 'role': 'main', 'kind': 'road', 'params': {'length': 20}},
            ],
        }
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            graph_path = root / 'graph.json'
            graph_path.write_text(json.dumps(graph), encoding='utf-8')
            pipe_path = root / 'pipeline.json'
            pipe_path.write_text(
                json.dumps({'graph': 'graph.json', 'out': 'out_level'}),
                encoding='utf-8',
            )
            out_buf = io.StringIO()
            with redirect_stdout(out_buf):
                rc_pipe = cli.main(['pipeline', str(pipe_path), '--json'])
            self.assertEqual(rc_pipe, 0)
            pipe_res = json.loads(out_buf.getvalue())
            self.assertEqual(pipe_res['status'], 'passed')
            self.assertTrue(Path(pipe_res['stages']['plan']['route']).is_file())
            self.assertTrue(Path(pipe_res['stages']['build']['manifest']).is_file())


if __name__ == '__main__':
    unittest.main()
