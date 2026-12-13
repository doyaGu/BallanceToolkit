"""Phase 4 unit and live IVP acceptance tests.

Covers:
  M4.1:
    - Declarative Stock-BB script spec (`specs/script_rules.json`) and whitelist
      registry (`game/scripts.py`) + release gate (`extract/check.py`) rejecting
      non-stock / unknown / custom-DLL building blocks & parameter operations.
    - Visual animation archetypes (`shuttle`, `waypoints`, `bob`, `rotate`) and
      analytical keyframe schedules (`script_keyframes.json`).
    - Stock mechanism decoupling (`mechanisms.detached`) independent of retail
      road plazas, integrated with `motions.py` and `spatial_constraints.json`.
    - Live controlled keyframe verification across all 4 visual archetypes and
      a negative counterexample .nmo rejected by `extract.check`.
  M4.2:
    - Declarative `physics_elevator` compilation into a single pure-Stock-BB
      Virtools 2.1 .nmo (0 external DLLs, 0 BML, 0 sidecars).
    - Live IVP ball-carrying ascent & clean exit across Wood, Stone, and Paper
      balls without clipping or bouncing off the platform.
    - Live IVP mid-ascent `"Ball Off"` reset returning the elevator cleanly to
      bottom rest pose so the respawned ball boards, rides up, and finishes.
    - Live IVP 2-sector `"Checkpoint reached"` handoff parking Sector 1's
      elevator at rest while cleanly activating Sector 2's elevator.
"""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ballance import cli
from ballance.core import libnmo
from ballance.extract import release
from ballance.core.nmo import Nmo
from ballance.core.obj import write_box
from ballance.core.scripts import (
    SCRIPT_EMITTERS,
    bob_legs,
    compile_keyframe_schedule,
    elevator_timing,
    evaluate_position_at,
    resolve_waypoint_legs,
    script_rules,
    shuttle_legs,
)
from ballance.extract.check import check as check_level
from ballance.game.scripts import (
    normalize_guid,
    script_catalog,
    stock_bb_whitelist,
    stock_operation_whitelist,
    validate_behavior_guids,
    validate_operation_guids,
)
from ballance.kit.floors import RISE
from ballance.route import build as route_build, incremental, motions
from ballance.route.assets import Assets
from ballance.route.clashes import clashes
from ballance.route.layout import Layout
from ballance.route.scripts import prepare_scripts
from ballance.runtime import harness as verify_harness
from ballance.verify.ivp import ALL_BALL_ENTITIES, FRAME_MS_STR, GAMEPLAY_EVENT_RE
from ballance.verify.scripts import (
    read_physics_entity_trace,
    signed_rotation_around_axis,
    summarize_elevator_trace,
    verify_visual_schedules,
)

NMO_BIN = os.environ.get('NMO_TEST_CLI') or os.environ.get('NMO')
GAME_DIR = os.environ.get('BALLANCE_GAME_DIR') or os.environ.get('BALLANCE')
ELEMENTS_DIR = os.environ.get('BALLANCE_ELEMENTS_DIR')


def _live_env_ready() -> bool:
    return bool(
        NMO_BIN
        and Path(NMO_BIN).is_file()
        and GAME_DIR
        and (Path(GAME_DIR) / '3D Entities/Gameplay.nmo').is_file()
        and ELEMENTS_DIR
        and (Path(ELEMENTS_DIR) / 'resource_index.json').is_file()
    )


def _nmo() -> Nmo:
    assert NMO_BIN is not None
    return Nmo(NMO_BIN)


def _parse_events(log_text: str) -> list[tuple[int, str]]:
    events: list[tuple[int, str]] = []
    for line in log_text.splitlines():
        m = GAMEPLAY_EVENT_RE.match(line)
        if m:
            events.append((int(m.group(1)), m.group(2)))
    return events


def _run_steered_ivp(
    level_nmo: Path,
    *,
    ball: str,
    sector: int,
    steer_spec: str,
    frames: int,
    physics_log: Path,
    steer_log: Path,
    run_log: Path,
    nmo: Nmo,
    game_dir: Path,
) -> list[tuple[int, str]]:
    """Run steered headless IVP gameplay on level_nmo and return gameplay events."""
    base = verify_harness.ensure(nmo, sector=sector, ball=ball)
    with tempfile.TemporaryDirectory(prefix='p4-ivp-steer-') as stage_str:
        stage = Path(stage_str)
        shutil.copyfile(level_nmo, stage / 'Level_01.NMO')
        proc = subprocess.run(
            [
                nmo.executable,
                'behavior',
                'run',
                '--physics',
                'ivp',
                '--delta',
                FRAME_MS_STR,
                '--seed',
                '1',
                '--write',
                str(stage),
                '--path',
                str(game_dir),
                '-n',
                str(frames),
                '--steer',
                steer_spec,
                '--steer-object',
                ALL_BALL_ENTITIES,
                '--steer-log',
                str(steer_log),
                '--physics-log',
                str(physics_log),
                str(base),
            ],
            cwd=game_dir,
            capture_output=True,
            text=True,
            timeout=180,
            check=False,
         encoding='utf-8', errors='replace')
    run_log.write_text(proc.stdout + '\n' + proc.stderr, encoding='utf-8')
    if proc.returncode != 0:
        raise RuntimeError(
            f'steered IVP exited {proc.returncode}:\n{proc.stdout[-800:]}\n{proc.stderr[-800:]}'
        )
    return _parse_events(proc.stdout)


def _run_controlled_ivp(
    level_nmo: Path,
    *,
    ball: str,
    sector: int,
    commands: list[str],
    physics_log: Path,
    steer_log: Path,
    run_log: Path,
    nmo: Nmo,
    game_dir: Path,
) -> list[dict]:
    """Run controlled headless IVP gameplay (multi-phase steering across lives)."""
    base = verify_harness.ensure(nmo, sector=sector, ball=ball)
    with tempfile.TemporaryDirectory(prefix='p4-ivp-ctrl-') as stage_str:
        stage = Path(stage_str)
        shutil.copyfile(level_nmo, stage / 'Level_01.NMO')
        proc = subprocess.run(
            [
                nmo.executable,
                'behavior',
                'run',
                '--control',
                '--physics',
                'ivp',
                '--delta',
                FRAME_MS_STR,
                '--seed',
                '1',
                '--write',
                str(stage),
                '--path',
                str(game_dir),
                '--observe',
                f'Ball_{ball}',
                '--steer-object',
                ALL_BALL_ENTITIES,
                '--steer-log',
                str(steer_log),
                '--physics-log',
                str(physics_log),
                str(base),
            ],
            cwd=game_dir,
            input='\n'.join(commands) + '\n',
            capture_output=True,
            text=True,
            timeout=180,
            check=False,
         encoding='utf-8', errors='replace')
    run_log.write_text(proc.stdout + '\n' + proc.stderr, encoding='utf-8')
    if proc.returncode != 0:
        raise RuntimeError(
            f'controlled IVP exited {proc.returncode}:\n{proc.stdout[-800:]}\n{proc.stderr[-800:]}'
        )
    replies: list[dict] = []
    for line in proc.stdout.splitlines():
        line = line.strip()
        if line.startswith('{'):
            replies.append(json.loads(line))
    return replies


def _single_elevator_route(
    *,
    rise: float = 12.0,
    bottom_dwell_ms: float = 4200.0,
    guide_walls: list[str] | None = None,
    death_zones: dict | None = None,
) -> dict:
    """Single-sector level with flat lower deck -> physics_elevator -> flat upper deck -> goal."""
    return {
        'schema_version': 1,
        'name': 'Phase4 Single Elevator',
        'start': {'x': -12.39, 'z': 0.0, 'heading': '+x'},
        'death_zones': (
            death_zones
            if death_zones is not None
            else {'tile': 20, 'clearance': 12, 'quantum': 5, 'depth': 25, 'margin': 40}
        ),
        'placements': {
            'route/id/upper_deck': {
                'position': [20.10, rise - RISE, 0.0],
                'heading': [1, 0],
            },
        },
        'elevators': [
            {
                'id': 'main_lift',
                'position': [17.55, -RISE, 0.0],
                'size': [5.0, 1.0, 5.0],
                'rise': rise,
                'sector': 1,
                'bottom_dwell_ms': bottom_dwell_ms,
                'top_dwell_ms': 3000.0,
                'guide_walls': ['left', 'right'] if guide_walls is None else guide_walls,
            }
        ],
        'sectors': [
            [
                {'road': 5},
                {
                    'floor_path': {
                        'width': 5,
                        'section': 'v',
                        'end_section': 'flat',
                        'segments': [{'line': [10, 0, 0]}],
                    }
                },
                {
                    'id': 'upper_deck',
                    'floor_path': {
                        'width': 5,
                        'section': 'flat',
                        'end_section': 'v',
                        'segments': [{'line': [10, 0, 0]}],
                    },
                },
                {'road': 5},
                {'trafo': 'wood'},
                {'road': 5},
            ]
        ],
    }


def _two_sector_elevator_route(*, rise: float = 12.0) -> dict:
    """Two-sector level with Sector 1 elevator -> CP1 -> Sector 2 elevator -> goal."""
    return {
        'schema_version': 1,
        'name': 'Phase4 Dual Sector Elevators',
        'start': {'x': -12.39, 'z': 0.0, 'heading': '+x'},
        'death_zones': {'tile': 20, 'clearance': 12, 'quantum': 5, 'depth': 25, 'margin': 40},
        'placements': {
            'route/id/s1_upper': {'position': [20.10, rise - RISE, 0.0], 'heading': [1, 0]},
            'route/id/s2_upper': {'position': [75.04, rise * 2.0 - RISE, 0.0], 'heading': [1, 0]},
        },
        'elevators': [
            {
                'id': 'lift_s1',
                'position': [17.55, -RISE, 0.0],
                'size': [5.0, 1.0, 5.0],
                'rise': rise,
                'sector': 1,
                'bottom_dwell_ms': 4200.0,
                'top_dwell_ms': 3000.0,
                'guide_walls': ['left', 'right'],
            },
            {
                'id': 'lift_s2',
                'position': [72.49, rise - RISE, 0.0],
                'size': [5.0, 1.0, 5.0],
                'rise': rise,
                'sector': 2,
                'bottom_dwell_ms': 4200.0,
                'top_dwell_ms': 3000.0,
                'guide_walls': ['left', 'right'],
            },
        ],
        'sectors': [
            # Sector 1: x=0..15 -> Elev1 (x=15.05..20.05) -> s1_upper (x=20.1..30.1) -> road 5 (x=30.1..35.1) -> CP1 (center ~40.1, exits ~45.1)
            [
                {'road': 5},
                {
                    'floor_path': {
                        'width': 5,
                        'section': 'v',
                        'end_section': 'flat',
                        'segments': [{'line': [10, 0, 0]}],
                    }
                },
                {
                    'id': 's1_upper',
                    'floor_path': {
                        'width': 5,
                        'section': 'flat',
                        'end_section': 'v',
                        'segments': [{'line': [10, 0, 0]}],
                    },
                },
                {'road': 5},
            ],
            # Sector 2: CP1 exits at x=45.1 -> road 5 (45.1..50.1) -> flat 10 (50.1..60.1) -> Elev2 (60.15..65.15) -> s2_upper (65.2..75.2) -> road 10 -> Balloon
            [
                {'road': 5},
                {
                    'floor_path': {
                        'width': 5,
                        'section': 'v',
                        'end_section': 'flat',
                        'segments': [{'line': [10, 0, 0]}],
                    }
                },
                {
                    'id': 's2_upper',
                    'floor_path': {
                        'width': 5,
                        'section': 'flat',
                        'end_section': 'v',
                        'segments': [{'line': [10, 0, 0]}],
                    },
                },
                {'road': 10},
            ],
        ],
    }



NEEDS_TABLES = "needs libnmo's Virtools tables: `ballance config set nmo ...` or LIBNMO_ROOT"

class Phase4UnitTests(unittest.TestCase):
    @unittest.skipUnless(libnmo.data_dir(), NEEDS_TABLES)
    def test_stock_bb_whitelist_and_negative_rejection(self) -> None:
        rules = script_rules()
        self.assertEqual(rules['schema_version'], 1)
        bb_wl = stock_bb_whitelist()
        op_wl = stock_operation_whitelist()
        self.assertGreater(len(bb_wl), 300)
        self.assertGreater(len(op_wl), 50)
        # Curated BBs, ops, and parameter types must all match libnmo's Virtools 2.1 tables.
        for name, info in rules['building_blocks'].items():
            guid = normalize_guid(info['guid'])
            self.assertIn(guid, bb_wl, f'curated BB {name} ({guid}) missing from whitelist')
        for op_name, raw_guid in rules['parameter_operations'].items():
            guid = normalize_guid(raw_guid)
            self.assertIn(guid, op_wl, f'curated op {op_name} ({guid}) missing from whitelist')
        tables = libnmo.data_dir()
        param_types_path = tables / 'virtools_parameter_types.json' if tables else None
        if param_types_path is not None and param_types_path.is_file():
            known_types = {
                normalize_guid(t.get('guid_hex'))
                for t in json.loads(param_types_path.read_text(encoding='utf-8'))
            }
            for t_name, raw_guid in rules['parameter_types'].items():
                self.assertIn(
                    normalize_guid(raw_guid),
                    known_types,
                    f'curated param type {t_name} ({raw_guid}) missing from virtools_parameter_types.json',
                )

        # Positive behaviors (container graph + stock BBs) pass cleanly.
        good_behaviors = [
            {'id': 1, 'name': 'Script', 'fields': [{'name': 'block_guid', 'value': '{00000000-00000000}'}]},
            {'id': 2, 'name': 'Prog', 'fields': [{'name': 'block_guid', 'value': '{FFF45680-AA512A39}'}]},
            {'id': 3, 'name': 'Slider', 'fields': [{'name': 'block_guid', 'value': '{2973360E-23D31AA7}'}]},
        ]
        self.assertEqual(validate_behavior_guids(good_behaviors), [])

        # Negative behaviors (custom/BML/unknown GUIDs) are strictly rejected.
        bad_behaviors = [
            *good_behaviors,
            {'id': 4, 'name': 'CustomModBB', 'fields': [{'name': 'block_guid', 'value': '{DEADBEEF-CAFEBABE}'}]},
            {'id': 5, 'name': 'FoldedCustom', 'fields': [{'name': 'block_guid', 'value': '{42414C07-10000007}'}]},
        ]
        violations = validate_behavior_guids(bad_behaviors)
        self.assertEqual(len(violations), 2)
        self.assertEqual({v['name'] for v in violations}, {'CustomModBB', 'FoldedCustom'})

        # Parameter operations: valid stock ops pass, custom ops fail.
        good_ops = [
            {'id': 10, 'name': 'Lookup', 'fields': [{'name': 'operation_guid', 'value': '{599203F6-23B06096}'}]},
            {'id': 11, 'name': 'Eq', 'fields': [{'name': 'operation_guid', 'value': '{6C62476B-7A922973}'}]},
        ]
        self.assertEqual(validate_operation_guids(good_ops), [])
        bad_ops = [
            *good_ops,
            {'id': 12, 'name': 'CustomOp', 'fields': [{'name': 'operation_guid', 'value': '{12345678-87654321}'}]},
        ]
        op_viols = validate_operation_guids(bad_ops)
        self.assertEqual(len(op_viols), 1)
        self.assertEqual(op_viols[0]['name'], 'CustomOp')

    @unittest.skipUnless(libnmo.data_dir(), NEEDS_TABLES)
    def test_extract_check_blocks_disallowed_bb_and_op(self) -> None:
        class _FakeNmo:
            def data(self, *args):
                if args[:2] == ('convert', 'version'):
                    return {'file_version': 8}
                if args[:2] == ('object', 'list'):
                    return {
                        'objects': [
                            {'id': 1, 'class_name': 'CK3dObject', 'name': 'PS_FourFlames_01'},
                            {'id': 2, 'class_name': 'CKBehavior', 'name': 'BadCustomBB'},
                            {'id': 3, 'class_name': 'CKParameterOperation', 'name': 'BadCustomOp'},
                        ]
                    }
                if args[:2] == ('group', 'list'):
                    return {'groups': []}
                if args[:2] == ('mesh', 'list'):
                    return {'meshes': []}
                if args[:4] == ('object', 'export', '--class', 'CK3dObject'):
                    return {'objects': []}
                if args[:4] == ('object', 'export', '--class', 'CKBehavior'):
                    return {
                        'objects': [
                            {
                                'id': 2,
                                'name': 'BadCustomBB',
                                'fields': [{'name': 'block_guid', 'value': '{BAD00001-BAD00002}'}],
                            }
                        ]
                    }
                if args[:4] == ('object', 'export', '--class', 'CKParameterOperation'):
                    return {
                        'objects': [
                            {
                                'id': 3,
                                'name': 'BadCustomOp',
                                'fields': [{'name': 'operation_guid', 'value': '{BAD00003-BAD00004}'}],
                            }
                        ]
                    }
                return {'objects': []}

        report = check_level(Path('fake.nmo'), _FakeNmo())  # type: ignore[arg-type]
        codes = {item['code'] for item in report.items if item['severity'] == 'error'}
        self.assertIn('disallowed_behavior_bb', codes)
        self.assertIn('disallowed_parameter_operation', codes)

    def test_visual_script_schedules_and_keyframe_evaluator(self) -> None:
        # Shuttle
        legs = shuttle_legs((0, 0, -50), (0, 0, 0), (0, 0, 50), cruise_speed=25.0, accel_dist=10.0)
        self.assertEqual(len(legs), 12)
        sched = compile_keyframe_schedule(
            {
                'kind': 'shuttle',
                'target': 'Train_A',
                'start': [0, 0, -50],
                'station': [0, 0, 0],
                'end': [0, 0, 50],
                'cruise_speed': 25.0,
                'accel_dist': 10.0,
                'station_dwell_ms': 1000.0,
                'end_dwell_ms': 500.0,
                'initial_delay_ms': 500.0,
            }
        )
        self.assertEqual(evaluate_position_at(sched, 0.0), (0.0, 0.0, -50.0))
        self.assertEqual(evaluate_position_at(sched, 400.0), (0.0, 0.0, -50.0))
        # Mid-motion moves toward station
        mid = evaluate_position_at(sched, 1500.0)
        self.assertGreater(mid[2], -50.0)
        self.assertLessEqual(mid[2], 0.0)

        # Waypoints (one-shot vs ping_pong)
        wp_sched = compile_keyframe_schedule(
            {
                'kind': 'waypoints',
                'target': 'Drone',
                'points': [[0, 5, 0], [10, 5, 0], [10, 15, 0]],
                'leg_ms': 1000.0,
                'closed': False,
                'loop': False,
            }
        )
        self.assertEqual(evaluate_position_at(wp_sched, 500.0), (5.0, 5.0, 0.0))
        self.assertEqual(evaluate_position_at(wp_sched, 1500.0), (10.0, 10.0, 0.0))
        self.assertEqual(evaluate_position_at(wp_sched, 9999.0), (10.0, 15.0, 0.0))
        pp_legs = resolve_waypoint_legs(
            {'points': [[0, 0, 0], [10, 0, 0]], 'speed': 10.0, 'ping_pong': True}
        )
        self.assertEqual(len(pp_legs), 2)
        self.assertEqual(pp_legs[-1]['end'], [0.0, 0.0, 0.0])

        # Bob
        b_legs = bob_legs((10, 5, -2), axis=(0, 1, 0), amplitude=2.0, period_ms=4000.0, segments=8)
        self.assertEqual(len(b_legs), 8)
        b_sched = compile_keyframe_schedule(
            {'kind': 'bob', 'target': 'Buoy', 'center': [10, 5, -2], 'amplitude': 2.0, 'period_ms': 4000.0}
        )
        self.assertAlmostEqual(evaluate_position_at(b_sched, 1000.0)[1], 7.0, places=3)
        self.assertAlmostEqual(evaluate_position_at(b_sched, 3000.0)[1], 3.0, places=3)

        # Rotate
        r_sched = compile_keyframe_schedule(
            {'kind': 'rotate', 'target': 'Turbine', 'axis': [0, 1, 0], 'deg_per_sec': 90.0}
        )
        self.assertAlmostEqual(r_sched['period_ms'], 4000.0, places=2)
        self.assertAlmostEqual(r_sched['angle_deg'], 360.0, places=2)

        # Physics elevator timing scaling
        t100 = elevator_timing({'rise': 12.0})
        t200 = elevator_timing({'rise': 12.0, 'mass': 200.0})
        self.assertAlmostEqual(t200['up_force'], t100['up_force'] * 2.0, places=3)

    def test_route_scripts_and_elevators_compilation_and_incremental_cache(self) -> None:
        route = {
            'schema_version': 1,
            'sectors': [[{'road': 10}]],
            'prop_defs': {
                'cube': {'parts': [{'box': {'center': [0, 0, 0], 'half': [1, 1, 1], 'material': 'Floor_Side'}}]}
            },
            'props': [
                {'name': 'Moving_Prop', 'def': 'cube', 'position': [10, 5, 10]},
                {'name': 'Spinning_Prop', 'def': 'cube', 'position': [15, 5, 10]},
            ],
            'scripts': [
                {'kind': 'bob', 'target': 'Moving_Prop', 'amplitude': 2.0, 'period_ms': 2000.0},
                {'kind': 'rotate', 'target': 'Spinning_Prop', 'deg_per_sec': 90.0},
            ],
            'elevators': [
                {
                    'id': 'lift_a',
                    'position': [20.0, 0.0, 0.0],
                    'rise': 10.0,
                    'sector': 1,
                    'guide_walls': ['left', 'right'],
                }
            ],
        }
        with tempfile.TemporaryDirectory() as td:
            out = Path(td) / 'lvl'
            rc = route_build.build(route, out, None, 'ScriptTest')
            self.assertEqual(rc, 0)
            self.assertTrue((out / 'scripts.json').is_file())
            self.assertTrue((out / 'script_keyframes.json').is_file())
            scripts_doc = json.loads((out / 'scripts.json').read_text(encoding='utf-8'))
            self.assertEqual(len(scripts_doc['scripts']), 3)
            self.assertEqual(
                [s['kind'] for s in scripts_doc['scripts']],
                ['physics_elevator', 'bob', 'rotate'],
            )
            # Bob center defaulted from Moving_Prop's manifest position!
            self.assertEqual(scripts_doc['scripts'][1]['center'], [10, 5, 10])

            manifest = json.loads((out / 'manifest.json').read_text(encoding='utf-8'))
            names = {o['name']: o for o in manifest['scenes'][0]['objects']}
            self.assertIn('Elev_lift_a_Platform', names)
            self.assertIn('Elev_lift_a_Anchor', names)
            self.assertIn('Elev_lift_a_Axis0', names)
            self.assertIn('Elev_lift_a_Axis1', names)
            self.assertIn('Elev_lift_a_Guide_01', names)
            self.assertIn('Elev_lift_a_Guide_02', names)
            # Top deck flush at y=0.0 => center at y=-0.5
            self.assertAlmostEqual(names['Elev_lift_a_Platform']['transform']['position'][1], -0.5)
            self.assertFalse(names['Elev_lift_a_Anchor'].get('visible', True))
            # Dynamic elevator platform must NOT be in static Phys_Floors
            self.assertNotIn('Phys_Floors', names['Elev_lift_a_Platform']['groups'])
            # Guide walls ARE in Phys_FloorRails
            self.assertIn('Phys_FloorRails', names['Elev_lift_a_Guide_01']['groups'])

            # Incremental sector mesh keys ignore script/elevator edits while build_info tracks scripts.json
            k1 = incremental.keys(route, None)
            route2 = json.loads(json.dumps(route))
            route2['scripts'][1]['deg_per_sec'] = 180.0
            k2 = incremental.keys(route2, None)
            self.assertEqual(k1, k2)
            binfo = json.loads((out / 'build_info.json').read_text(encoding='utf-8'))
            self.assertIn('scripts.json', binfo['files'])
            self.assertIn('script_keyframes.json', binfo['files'])

            # Unknown target fails fast!
            bad_route = json.loads(json.dumps(route))
            bad_route['scripts'].append({'kind': 'rotate', 'target': 'Does_Not_Exist'})
            with self.assertRaises(ValueError):
                prepare_scripts(bad_route, Layout(route), out, manifest_objects=manifest['scenes'][0]['objects'])

            # Duplicate elevator script_name fails fast (prevents global Cycle lookup aliasing)!
            dup_route = json.loads(json.dumps(route))
            dup_route['elevators'].append(
                {
                    'id': 'lift_b',
                    'script_name': 'Elev_lift_a',
                    'position': [35.0, 0.0, 0.0],
                    'rise': 8.0,
                    'sector': 1,
                }
            )
            with self.assertRaises(ValueError):
                prepare_scripts(dup_route, Layout(route), out, manifest_objects=manifest['scenes'][0]['objects'])

    def test_signed_rotation_detects_reversed_spin_and_wrong_axis(self) -> None:
        ident = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
        # Virtools +90 deg around +Y (nmo_matrix_from_rotation): row0=(0,0,1), row1=(0,1,0), row2=(-1,0,0)
        rot_y_pos90 = ((0.0, 0.0, 1.0), (0.0, 1.0, 0.0), (-1.0, 0.0, 0.0))
        rot_y_neg90 = ((0.0, 0.0, -1.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0))
        # +90 deg around +X: row0=(1,0,0), row1=(0,0,-1), row2=(0,1,0)
        rot_x_pos90 = ((1.0, 0.0, 0.0), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0))

        ang_pos, drift_pos = signed_rotation_around_axis(ident, rot_y_pos90, (0.0, 1.0, 0.0))
        self.assertAlmostEqual(ang_pos, 90.0, places=3)
        self.assertAlmostEqual(drift_pos, 0.0, places=5)

        ang_neg, drift_neg = signed_rotation_around_axis(ident, rot_y_neg90, (0.0, 1.0, 0.0))
        self.assertAlmostEqual(ang_neg, -90.0, places=3)
        self.assertAlmostEqual(drift_neg, 0.0, places=5)

        # Wrong axis (+X spin checked against +Y axis) produces large axis drift (sqrt(2))!
        _, drift_wrong = signed_rotation_around_axis(ident, rot_x_pos90, (0.0, 1.0, 0.0))
        self.assertGreater(drift_wrong, 1.0)

    def test_layered_death_zones_protect_elevator_shaft_corridor(self) -> None:
        route = _single_elevator_route(
            rise=12.0,
            death_zones={'mode': 'layered', 'tile': 20, 'clearance': 12, 'quantum': 5, 'depth': 25, 'margin': 40},
        )
        with tempfile.TemporaryDirectory() as td:
            out = Path(td) / 'layered_elev'
            rc = route_build.build(route, out, None, 'LayeredElev')
            self.assertEqual(rc, 0)
            dz = json.loads((out / 'death_zones.json').read_text(encoding='utf-8'))
            self.assertEqual(dz.get('mode'), 'layered')
            corridor_ids = {c['id'] for c in dz.get('corridors', [])}
            self.assertIn('elevator:main_lift', corridor_ids)

    def test_stock_mechanism_decoupling_detached(self) -> None:
        route = {
            'schema_version': 1,
            'sectors': [[{'road': 10}], [{'road': 10}]],
            'mechanisms': {
                'detached': [
                    {
                        'id': 'bridge_seesaw',
                        'kind': 'P_Modul_17',
                        'sector': 1,
                        'position': [15.0, 2.5, 8.0],
                        'yaw': 90.0,
                    },
                    {
                        'id': 'free_fan',
                        'kind': 'P_Modul_18',
                        'sector': 2,
                        'position': [30.0, -4.0, -5.0],
                        'yaw': 180.0,
                        'include_housing': False,
                    },
                    {
                        'id': 'crate_island',
                        'kind': 'P_Box',
                        'sector': 2,
                        'position': [35.0, 1.0, 0.0],
                        'yaw': 45.0,
                    },
                ]
            },
        }
        with tempfile.TemporaryDirectory() as td:
            out = Path(td) / 'detached_lvl'
            rc = route_build.build(route, out, None, 'DetachedTest')
            self.assertEqual(rc, 0)

            layout = Layout(route)
            self.assertEqual(len(layout.detached_mechanisms), 3)
            # Detached Part.step must match 0-based layout.parts index!
            for idx_p, part in enumerate(layout.parts):
                self.assertEqual(part.step, idx_p)
            # Default detached mechanisms emit zero external dynamics sidecars!
            self.assertFalse((out / 'native_dynamics.json').exists())
            self.assertFalse((out / '3D Entities').exists())
            # Zero retail plaza / module housing geometry emitted when include_housing=False!
            self.assertEqual(layout.module_floors, [])
            self.assertEqual(layout.housings, [])

            # Motions and spatial_constraints track detached P_Modul_* mechanisms with full sweeps!
            insts = motions.instances(layout)
            by_kind = {i['kind']: i for i in insts}
            self.assertIn('P_Modul_17', by_kind)
            self.assertIn('P_Modul_18', by_kind)
            self.assertEqual(by_kind['P_Modul_17']['position'], [15.0, 2.5, 8.0])
            self.assertEqual(by_kind['P_Modul_17']['yaw'], 90.0)
            self.assertEqual(by_kind['P_Modul_17']['sector'], 1)
            self.assertEqual(by_kind['P_Modul_18']['sector'], 2)

            manifest = json.loads((out / 'manifest.json').read_text(encoding='utf-8'))
            objs = {o['name']: o for o in manifest['scenes'][0]['objects']}
            self.assertIn('P_Modul_17_01', objs)
            self.assertIn('Sector_01', objs['P_Modul_17_01']['groups'])
            self.assertIn('P_Modul_17', objs['P_Modul_17_01']['groups'])
            self.assertEqual(objs['P_Modul_17_01']['transform']['position'], [15.0, 2.5, 8.0])
            self.assertEqual(objs['P_Modul_17_01']['transform']['rotation_euler_deg'], [0, 90.0, 0])
            self.assertIn('P_Modul_18_01', objs)
            self.assertIn('Sector_02', objs['P_Modul_18_01']['groups'])
            self.assertIn('P_Box_01', objs)
            self.assertEqual(objs['P_Box_01']['transform']['rotation_euler_deg'], [0, 45.0, 0])
            # Zero Floor_Modul_18 housing object emitted!
            self.assertFalse(any('Floor_Modul_18' in n for n in objs))

            constraints = json.loads((out / 'spatial_constraints.json').read_text(encoding='utf-8'))
            self.assertEqual(len(constraints['mechanisms']['instances']), 2)

            # Negative validation: invalid kind, sector, physics override (single-file redline), or host fail cleanly.
            bad = json.loads(json.dumps(route))
            bad['mechanisms']['detached'][0]['kind'] = 'P_Not_A_Mechanism'
            with self.assertRaises(ValueError):
                Layout(bad)
            bad2 = json.loads(json.dumps(route))
            bad2['mechanisms']['detached'][0]['sector'] = 99
            with self.assertRaises(ValueError):
                Layout(bad2)
            bad_phys = json.loads(json.dumps(route))
            bad_phys['mechanisms']['detached'][0]['physics'] = {'mass': 20.0}
            with self.assertRaises(ValueError):
                Layout(bad_phys)
            bad_host = json.loads(json.dumps(route))
            bad_host['mechanisms']['detached'][0]['host'] = 'route/id/nonexistent'
            with self.assertRaises(ValueError):
                Layout(bad_host)

            # Hosted detached mechanism on a road: zero false clashes against its host road,
            # while an unhosted overlapping mechanism still triggers a clash warning!
            hosted_route = {
                'schema_version': 1,
                'sectors': [[{'id': 'main_road', 'road': 20}]],
                'mechanisms': {
                    'detached': [
                        {
                            'id': 'hosted_box',
                            'kind': 'P_Box',
                            'sector': 1,
                            'position': [-22.0, 2.5, 0.0],
                            'host': 'route/id/main_road',
                        }
                    ]
                },
            }
            hosted_layout = Layout(hosted_route)
            hosted_part = next(p for p in hosted_layout.parts if p.what == 'detached_mechanism')
            main_road_part = next(
                p for p in hosted_layout.parts if p.origin and p.origin.entity_id == 'route/id/main_road'
            )
            self.assertEqual(hosted_part.after, main_road_part.step)
            clash_dir = Path(td) / 'clash_assets'
            clash_dir.mkdir()
            clash_assets = Assets(clash_dir, ['P_Box'], [], None)
            write_box(clash_dir / 'P_Box.obj', (-2.5, 2.5, -2.5, 2.5, -2.5, 2.5))
            clash_assets.meshes['P_Box'] = 'P_Box.obj'
            self.assertEqual(clashes(hosted_layout, clash_assets), [])

            unhosted_route = json.loads(json.dumps(hosted_route))
            del unhosted_route['mechanisms']['detached'][0]['host']
            unhosted_clashes = clashes(Layout(unhosted_route), clash_assets)
            self.assertTrue(
                any('detached_mechanism' in msg for msg in unhosted_clashes),
                f'expected clash warning for unhosted detached box on road, got {unhosted_clashes}',
            )

    @unittest.skipUnless(libnmo.data_dir(), NEEDS_TABLES)
    def test_cli_catalog_scripts(self) -> None:
        cat = script_catalog()
        self.assertEqual(
            set(cat['emitters']),
            {'shuttle', 'waypoints', 'bob', 'rotate', 'physics_elevator', 'latch'},
        )
        self.assertGreater(cat['stock_bb_whitelist_count'], 300)
        import io
        from contextlib import redirect_stdout

        buf = io.StringIO()
        with redirect_stdout(buf):
            rc = cli.main(['catalog', 'scripts', '--json'])
        self.assertEqual(rc, 0)
        payload = json.loads(buf.getvalue())
        self.assertIn('scripts', payload)
        self.assertEqual(payload['scripts']['emitters'], list(SCRIPT_EMITTERS.names()))


@unittest.skipUnless(
    _live_env_ready(),
    'Set NMO_TEST_CLI, BALLANCE_GAME_DIR, and BALLANCE_ELEMENTS_DIR for live IVP tests',
)
class Phase4LiveIvpTests(unittest.TestCase):
    def test_m41_live_visual_keyframes_and_whitelist_negative(self) -> None:
        nmo = _nmo()
        route = {
            'schema_version': 1,
            'name': 'Phase4 Visual Showcase',
            'sectors': [[{'road': 10}], [{'road': 10}]],
            'prop_defs': {
                'marker': {'parts': [{'box': {'center': [0, 0, 0], 'half': [1, 1, 1], 'material': 'Floor_Side'}}]}
            },
            'props': [
                {'name': 'Shuttle_Car', 'def': 'marker', 'position': [0, 8, -20]},
                {'name': 'Waypoint_Drone', 'def': 'marker', 'position': [10, 8, 0]},
                {'name': 'Bob_Buoy', 'def': 'marker', 'position': [20, 8, 0]},
                {'name': 'Spin_Rotor', 'def': 'marker', 'position': [30, 8, 0]},
            ],
            'scripts': {
                'dispatcher_name': 'Visual_Dispatcher',
                'items': [
                    {
                        'id': 'shuttle_1',
                        'kind': 'shuttle',
                        'target': 'Shuttle_Car',
                        'start': [0, 8, -20],
                        'station': [0, 8, 0],
                        'end': [0, 8, 20],
                        'cruise_speed': 20.0,
                        'accel_dist': 5.0,
                        'station_dwell_ms': 600.0,
                        'end_dwell_ms': 400.0,
                        'initial_delay_ms': 400.0,
                    },
                    {
                        'id': 'waypoints_1',
                        'kind': 'waypoints',
                        'target': 'Waypoint_Drone',
                        'points': [[10, 8, 0], [20, 8, 0], [20, 14, 0]],
                        'leg_ms': 1000.0,
                        'dwell_ms': 300.0,
                        'closed': False,
                        'loop': False,
                    },
                    {
                        'id': 'bob_1',
                        'kind': 'bob',
                        'target': 'Bob_Buoy',
                        'axis': [0, 1, 0],
                        'amplitude': 3.0,
                        'period_ms': 2400.0,
                        'segments': 8,
                    },
                    {
                        'id': 'rotate_1',
                        'kind': 'rotate',
                        'target': 'Spin_Rotor',
                        'axis': [0, 1, 0],
                        'deg_per_sec': 90.0,
                    },
                ],
            },
        }
        with tempfile.TemporaryDirectory(prefix='p4-vis-') as td:
            root = Path(td)
            proj = root / 'proj'
            out_nmo = root / 'Visual.nmo'
            rc = route_build.build(route, proj, Path(ELEMENTS_DIR), 'VisualShowcase')
            self.assertEqual(rc, 0)
            packed = release.pack_release(proj, out_nmo, nmo, compress=0, check=True, strict=True)
            self.assertEqual(packed['errors'], 0)
            self.assertEqual(packed['warnings'], 0)

            kf_doc = json.loads((proj / 'script_keyframes.json').read_text(encoding='utf-8'))
            result = verify_visual_schedules(
                out_nmo,
                kf_doc['schedules'],
                nmo,
                delta_ms=20.0,
                max_time_ms=6500.0,
                pos_tolerance=1.25,
                angle_tolerance_deg=6.0,
            )
            self.assertEqual(result['status'], 'passed', json.dumps(result, indent=2))
            self.assertGreater(result['checked_samples'], 25)
            self.assertLess(result['max_position_error'], 1.25)
            self.assertLess(result['max_angle_error_deg'], 6.0)

            # Negative counterexample 1: reversed spin direction fails signed verification!
            wrong_spin = json.loads(json.dumps(kf_doc['schedules']))
            for sched in wrong_spin:
                if sched['kind'] == 'rotate':
                    sched['angle_deg'] = -float(sched['angle_deg'])
            bad_spin_res = verify_visual_schedules(
                out_nmo,
                wrong_spin,
                nmo,
                delta_ms=20.0,
                max_time_ms=4000.0,
            )
            self.assertEqual(bad_spin_res['status'], 'failed')

            # Negative counterexample 2: corrupt a CKBehavior's block_guid to a non-stock GUID
            # and verify extract.check strictly rejects it with disallowed_behavior_bb!
            behs = nmo.data('object', 'export', '--class', 'CKBehavior', str(out_nmo))['objects']
            bb_id = next(
                b['id']
                for b in behs
                if any(
                    f['name'] == 'block_guid' and f.get('value') != '{00000000-00000000}'
                    for f in b['fields']
                )
            )
            bad_nmo = root / 'BadBB.nmo'
            nmo.run(
                'object',
                'set-field',
                '--id',
                str(bb_id),
                'block_guid',
                '{DEADBEEF-CAFEBABE}',
                str(out_nmo),
                '-o',
                str(bad_nmo),
            )
            bad_report = check_level(bad_nmo, nmo)
            self.assertGreater(bad_report.count('error'), 0)
            self.assertIn(
                'disallowed_behavior_bb',
                {item['code'] for item in bad_report.items if item['severity'] == 'error'},
            )

    def test_m42_live_elevator_carries_wood_stone_and_paper_balls(self) -> None:
        nmo = _nmo()
        game_dir = Path(GAME_DIR)
        route = _single_elevator_route(rise=12.0, bottom_dwell_ms=4200.0)
        with tempfile.TemporaryDirectory(prefix='p4-elev-balls-') as td:
            root = Path(td)
            proj = root / 'proj'
            level_nmo = root / 'ElevSingle.nmo'
            rc = route_build.build(route, proj, Path(ELEMENTS_DIR), 'ElevSingle')
            self.assertEqual(rc, 0)
            # Single-sector warning is expected (no_checkpoints); zero errors and zero BB/mesh warnings!
            packed = release.pack_release(proj, level_nmo, nmo, compress=0, check=True, strict=False)
            self.assertEqual(packed['errors'], 0)
            non_cp_warnings = [
                f for f in packed['findings'] if f['severity'] == 'warning' and f['code'] != 'no_checkpoints'
            ]
            self.assertEqual(non_cp_warnings, [], f'unexpected warnings: {non_cp_warnings}')

            manifest = json.loads((proj / 'manifest.json').read_text(encoding='utf-8'))
            balloon_x = next(
                o['transform']['position'][0]
                for o in manifest['scenes'][0]['objects']
                if o['name'] == 'PE_Balloon_01'
            )

            for ball in ('Wood', 'Stone', 'Paper'):
                with self.subTest(ball=ball):
                    phys_log = root / f'phys_{ball}.csv'
                    steer_log = root / f'steer_{ball}.csv'
                    run_log = root / f'run_{ball}.log'
                    # Waypoint sequence:
                    # 1. Roll onto elevator center (17.55, 0.0), wait until ball reaches top (y >= 13.1, since plat_top=11.3 + BALL_RADIUS=2.0 -> 13.3)!
                    # 2. Exit cleanly across flush upper deck (24.0, 0.0) -> (35.0, 0.0) -> trafo wood -> balloon!
                    steer_spec = f'10.0,0.0;17.55,0.0,13.1;24.0,0.0;35.0,0.0;{balloon_x:.2f},0.0@360'
                    events = _run_steered_ivp(
                        level_nmo,
                        ball=ball,
                        sector=1,
                        steer_spec=steer_spec,
                        frames=2200,
                        physics_log=phys_log,
                        steer_log=steer_log,
                        run_log=run_log,
                        nmo=nmo,
                        game_dir=game_dir,
                    )
                    finish_frames = [f for f, ev in events if ev == 'Level_Finish']
                    self.assertGreaterEqual(
                        len(finish_frames), 1, f'{ball} failed to finish; events={events}'
                    )
                    finish_f = finish_frames[0]
                    falls_before_finish = [
                        f for f, ev in events if ev == 'Ball Off' and f < finish_f
                    ]
                    self.assertEqual(
                        falls_before_finish, [], f'{ball} fell before finish; events={events}'
                    )

                    # Verify smooth platform carriage with zero clipping & negligible XZ drift
                    traces = read_physics_entity_trace(
                        phys_log, {'Elev_main_lift_Platform', f'Ball_{ball}'}
                    )
                    plat_summary = summarize_elevator_trace(
                        traces['Elev_main_lift_Platform'],
                        (17.55, -RISE - 0.5, 0.0),
                        12.0,
                        frame_range=(0, finish_f),
                    )
                    self.assertTrue(plat_summary['reached_bottom'], plat_summary)
                    self.assertTrue(plat_summary['reached_top'], plat_summary)
                    self.assertLess(plat_summary['max_xz_drift'], 0.05, plat_summary)
                    self.assertGreater(plat_summary['min_up_y'], 0.999, plat_summary)

                    # Verify ball never clipped into platform while riding (when x in [15.6, 19.5])
                    # AND exited cleanly onto upper deck (x > 25.0 at y > 11.5) as Ball_{ball}!
                    plat_by_frame = {
                        r['frame']: r['position'][1]
                        for r in traces['Elev_main_lift_Platform']
                        if r['frame'] <= finish_f
                    }
                    ride_gaps: list[float] = []
                    exited_upper = False
                    for br in traces[f'Ball_{ball}']:
                        if br['frame'] > finish_f:
                            continue
                        bx, by, bz = br['position']
                        if bx >= 25.0 and by >= 11.5:
                            exited_upper = True
                        if 15.6 <= bx <= 19.5 and abs(bz) <= 2.0 and br['frame'] in plat_by_frame:
                            plat_top = plat_by_frame[br['frame']] + 0.5
                            ride_gaps.append(by - plat_top)
                    self.assertTrue(exited_upper, f'{ball} never exited onto upper deck')
                    self.assertGreater(len(ride_gaps), 60, f'{ball}: too few riding frames')
                    # Ballance BALL_RADIUS is 2.0u: never penetrates platform (<1.80) and never launches (>2.35)
                    self.assertGreater(min(ride_gaps), 1.80, f'{ball} clipped platform: {min(ride_gaps)}')
                    self.assertLess(max(ride_gaps), 2.35, f'{ball} bounced off platform: {max(ride_gaps)}')

    def test_m42_live_mid_ride_ball_off_resets_elevator_and_recovers(self) -> None:
        nmo = _nmo()
        game_dir = Path(GAME_DIR)
        # Keep only the +z guide wall so the ball can intentionally roll off the open -z side
        # mid-ascent WHILE RIDING ON THE RISING PLATFORM, triggering a true mid-ride "Ball Off"!
        route = _single_elevator_route(
            rise=12.0,
            bottom_dwell_ms=4200.0,
            guide_walls=['right'],
        )
        with tempfile.TemporaryDirectory(prefix='p4-elev-reset-') as td:
            root = Path(td)
            proj = root / 'proj'
            level_nmo = root / 'ElevReset.nmo'
            rc = route_build.build(route, proj, Path(ELEMENTS_DIR), 'ElevReset')
            self.assertEqual(rc, 0)
            release.pack_release(proj, level_nmo, nmo, compress=0, check=True, strict=False)

            # Also live-verify disallowed_parameter_operation on a real .nmo containing CKParameterOperation!
            ops = nmo.data('object', 'export', '--class', 'CKParameterOperation', str(level_nmo))[
                'objects'
            ]
            self.assertGreater(len(ops), 0)
            bad_op_nmo = root / 'BadOp.nmo'
            nmo.run(
                'object',
                'set-field',
                '--id',
                str(ops[0]['id']),
                'operation_guid',
                '{CAFE0001-BEEF0002}',
                str(level_nmo),
                '-o',
                str(bad_op_nmo),
            )
            bad_op_report = check_level(bad_op_nmo, nmo)
            self.assertIn(
                'disallowed_parameter_operation',
                {item['code'] for item in bad_op_report.items if item['severity'] == 'error'},
            )

            manifest = json.loads((proj / 'manifest.json').read_text(encoding='utf-8'))
            balloon_x = next(
                o['transform']['position'][0]
                for o in manifest['scenes'][0]['objects']
                if o['name'] == 'PE_Balloon_01'
            )

            phys_log = root / 'phys_reset.csv'
            steer_log = root / 'steer_reset.csv'
            run_log = root / 'run_reset.log'
            # Life 1: Board elevator (17.55, 0.0), ride partway up to ball_y >= 6.0 ON THE RISING PLATFORM,
            # then intentionally steer off the open -z side (17.55, -6.0) into the void -> mid-ride Ball Off!
            # Life 2: After respawn, autopilot re-approaches (10.0, 0.0), boards the reset elevator at bottom,
            # rides all the way to y >= 13.1, exits flush onto upper deck, and finishes!
            replies = _run_controlled_ivp(
                level_nmo,
                ball='Wood',
                sector=1,
                commands=[
                    'step 360 0',
                    'steer 600 0 10.0,0.0;17.55,0.0,6.0;17.55,-6.0',
                    'step 260 0',
                    f'steer 1600 0 10.0,0.0;17.55,0.0,13.1;24.0,0.0;35.0,0.0;{balloon_x:.2f},0.0',
                    'quit',
                ],
                physics_log=phys_log,
                steer_log=steer_log,
                run_log=run_log,
                nmo=nmo,
                game_dir=game_dir,
            )
            # replies[0] is the initial frame-0 control greeting; commands correspond to replies[1..4].
            self.assertGreaterEqual(len(replies), 5, f'unexpected control replies: {replies}')
            after_fall_gp = replies[3]['gameplay']
            self.assertGreaterEqual(
                after_fall_gp['deaths'], 1, f'expected mid-ride Ball Off in Life 1; replies={replies}'
            )
            fall_f = int(after_fall_gp['death_frame'])
            self.assertGreater(fall_f, 360)
            life2_gp = replies[4]['gameplay']
            self.assertTrue(
                life2_gp['finished'], f'respawned ball failed to finish in Life 2; replies={replies}'
            )
            self.assertEqual(
                life2_gp['deaths'],
                after_fall_gp['deaths'],
                f'expected zero additional deaths in Life 2; replies={replies}',
            )
            finish_f = int(replies[4]['frame'])
            rest_y = -RISE - 0.5

            traces = read_physics_entity_trace(phys_log, {'Elev_main_lift_Platform', 'Ball_Wood'})
            plat_rows = traces['Elev_main_lift_Platform']
            ball_rows = traces['Ball_Wood']
            # Prove the ball genuinely boarded and rode partway up ON the elevator before rolling off!
            ball_on_lift_before_fall = [
                r['position'][1]
                for r in ball_rows
                if r['frame'] < fall_f
                and 15.6 <= r['position'][0] <= 19.5
                and abs(r['position'][2]) <= 2.2
            ]
            self.assertTrue(ball_on_lift_before_fall, 'ball never boarded elevator before Ball Off')
            self.assertGreater(
                max(ball_on_lift_before_fall),
                5.5,
                f'ball did not ride mid-ascent before jumping off (max y={max(ball_on_lift_before_fall)})',
            )
            before_fall = [r for r in plat_rows if fall_f - 40 <= r['frame'] <= fall_f]
            self.assertTrue(before_fall, 'no elevator physics rows before Ball Off')
            max_y_before_fall = max(r['position'][1] for r in before_fall)
            self.assertGreater(
                max_y_before_fall,
                rest_y + 3.0,
                f'elevator was not elevated before Ball Off (y={max_y_before_fall}, rest={rest_y})',
            )

            # Within 5 frames after Ball Off, elevator unphysicalizes (parking with 0 physics rows
            # until respawn) and on the very first physics frame after respawn resumes at exact rest_y!
            after_fall = [r for r in plat_rows if r['frame'] > fall_f + 5]
            self.assertTrue(after_fall, 'elevator never re-activated after respawn')
            first_after = after_fall[0]
            self.assertGreater(
                first_after['frame'] - fall_f,
                100,
                'elevator should park unphysicalized between Ball Off and respawn',
            )
            self.assertAlmostEqual(
                first_after['position'][1],
                rest_y,
                delta=0.15,
                msg=f'elevator did not reset to rest_y={rest_y}: got {first_after}',
            )
            # And after respawn it stays at bottom during bottom_dwell (no premature launch from stale force!)
            # and then climbs all the way to top to deliver the ball to Level_Finish!
            early_after = [r for r in after_fall if r['frame'] <= first_after['frame'] + 60]
            self.assertTrue(early_after)
            self.assertLess(
                max(r['position'][1] for r in early_after),
                rest_y + 0.25,
                'elevator launched prematurely after respawn (stale UpForce race!)',
            )
            post_summary = summarize_elevator_trace(
                plat_rows, (17.55, rest_y, 0.0), 12.0, frame_range=(first_after['frame'], finish_f)
            )
            self.assertTrue(post_summary['reached_top'], post_summary)

    def test_m42_live_sector_switch_resets_old_and_activates_new_elevator(self) -> None:
        nmo = _nmo()
        game_dir = Path(GAME_DIR)
        route = _two_sector_elevator_route(rise=12.0)
        with tempfile.TemporaryDirectory(prefix='p4-elev-sectors-') as td:
            root = Path(td)
            proj = root / 'proj'
            level_nmo = root / 'ElevDualSector.nmo'
            rc = route_build.build(route, proj, Path(ELEMENTS_DIR), 'ElevDualSector')
            self.assertEqual(rc, 0)
            packed = release.pack_release(proj, level_nmo, nmo, compress=0, check=True, strict=True)
            self.assertEqual(packed['errors'], 0)
            self.assertEqual(packed['warnings'], 0)

            phys_log = root / 'phys_dual.csv'
            steer_log = root / 'steer_dual.csv'
            run_log = root / 'run_dual.log'
            # Sector 1: Start -> Elev1 (17.55, wait y>=13.1) -> CP1 (45.02)
            # Sector 2: CP1 -> Elev2 (72.49, wait y>=25.1) -> Goal (122.12)
            steer_spec = (
                '10.0,0.0;17.55,0.0,13.1;25.0,0.0;45.02,0.0;'
                '63.0,0.0;72.49,0.0,25.1;80.0,0.0;95.0,0.0;122.12,0.0@360'
            )
            events = _run_steered_ivp(
                level_nmo,
                ball='Wood',
                sector=1,
                steer_spec=steer_spec,
                frames=3800,
                physics_log=phys_log,
                steer_log=steer_log,
                run_log=run_log,
                nmo=nmo,
                game_dir=game_dir,
            )
            finish_frames = [f for f, ev in events if ev == 'Level_Finish']
            self.assertGreaterEqual(len(finish_frames), 1, f'expected Level_Finish; events={events}')
            finish_f = finish_frames[0]
            cp_frames = [f for f, ev in events if ev == 'Checkpoint reached' and f < finish_f]
            fall_frames = [f for f, ev in events if ev == 'Ball Off' and f < finish_f]
            self.assertEqual(fall_frames, [], f'unexpected falls before finish: {events}')
            self.assertEqual(len(cp_frames), 1, f'expected 1 checkpoint; events={events}')

            cp_f = cp_frames[0]
            traces = read_physics_entity_trace(
                phys_log, {'Elev_lift_s1_Platform', 'Elev_lift_s2_Platform'}
            )
            s1_rows = traces['Elev_lift_s1_Platform']
            s2_rows = traces['Elev_lift_s2_Platform']

            # Before CP1: Sector 1 elevator active & climbs; Sector 2 elevator parked (0 physics rows)!
            s1_before = [r for r in s1_rows if r['frame'] < cp_f]
            s2_before = [r for r in s2_rows if r['frame'] < cp_f]
            self.assertGreater(len(s1_before), 100)
            self.assertEqual(len(s2_before), 0, 'Sector 2 elevator must stay parked before CP1')

            # After CP1 (+10 frame handoff margin): Sector 1 elevator is torn down & parked (0 rows);
            # Sector 2 elevator starts cleanly at its exact rest pose (12.0 - RISE - 0.5) and climbs to top!
            s1_after = [r for r in s1_rows if r['frame'] > cp_f + 10]
            s2_after = [r for r in s2_rows if r['frame'] > cp_f]
            self.assertEqual(len(s1_after), 0, 'Sector 1 elevator must park unphysicalized after CP1')
            self.assertGreater(len(s2_after), 100, 'Sector 2 elevator must activate after CP1')
            s2_rest_y = 12.0 - RISE - 0.5
            self.assertAlmostEqual(s2_after[0]['position'][1], s2_rest_y, delta=0.15)
            s2_summary = summarize_elevator_trace(s2_after, (72.49, s2_rest_y, 0.0), 12.0)
            self.assertTrue(s2_summary['reached_bottom'], s2_summary)
            self.assertTrue(s2_summary['reached_top'], s2_summary)
            self.assertLess(s2_summary['max_xz_drift'], 0.05, s2_summary)


if __name__ == '__main__':
    unittest.main()
