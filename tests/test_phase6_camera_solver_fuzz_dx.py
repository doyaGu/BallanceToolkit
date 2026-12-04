"""Phase 6 tests: First-class camera occlusion (M6.1), semantic solver & benchmark (M6.2),
automated anti-cheese fuzzing (M6.3), and unified authoring DX CLI (M6.4).
"""

from __future__ import annotations

from contextlib import redirect_stdout
import io
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np
from PIL import Image

REPO_ROOT = Path(__file__).resolve().parents[3]
APP_ROOT = Path(__file__).resolve().parents[1]
if str(APP_ROOT) not in sys.path:
    sys.path.insert(0, str(APP_ROOT))

from ballance import cli  # noqa: E402
from ballance.autoplay.sim import State  # noqa: E402
from ballance.core.nmo import Nmo  # noqa: E402
from ballance.core.space import Space  # noqa: E402
from ballance.plan import plan_level_graph  # noqa: E402
from ballance.plan.router import CorridorRequest, PortPose, plan_corridor_set, route_free_segment  # noqa: E402
from ballance.route import build as route_build  # noqa: E402
from ballance.verify.anti_cheese import (  # noqa: E402
    AntiCheeseInvariant,
    derive_anti_cheese_invariants,
    evaluate_invariant_breach,
    fuzz_anti_cheese,
)
from ballance.verify.camera_occlusion import (  # noqa: E402
    CameraSample,
    analyze_camera_occlusion,
    hotspot_points,
)
from ballance.verify.semantic_solver import (  # noqa: E402
    benchmark_room_solver_throughput,
    derive_semantic_subgoals,
    SemanticSubgoal,
    replay_commands_fresh_world,
    solve_level_hierarchical,
    supports_checkpoint_pool,
)
from ballance.view.preview import render_camera_pov_sheet  # noqa: E402
from ballance.view.scene import SceneObject, Triangle  # noqa: E402

NMO_BIN = os.environ.get('NMO_TEST_CLI')
GAME_DIR = os.environ.get('BALLANCE_GAME_DIR')
ELEMENTS_DIR = os.environ.get('BALLANCE_ELEMENTS_DIR')


def _live_ready() -> bool:
    return bool(
        NMO_BIN
        and GAME_DIR
        and ELEMENTS_DIR
        and Path(NMO_BIN).is_file()
        and (Path(GAME_DIR) / '3D Entities' / 'Gameplay.nmo').is_file()
        and (Path(ELEMENTS_DIR) / 'resource_index.json').is_file()
    )


def _box_triangles(
    x0: float, x1: float, y0: float, y1: float, z0: float, z1: float, material: str = 'Floor_Top_Flat'
) -> list[Triangle]:
    v = [
        (x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
        (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1),
    ]
    quads = [
        (v[3], v[2], v[6], v[7]),
        (v[0], v[4], v[5], v[1]),
        (v[0], v[1], v[2], v[3]),
        (v[4], v[7], v[6], v[5]),
        (v[0], v[3], v[7], v[4]),
        (v[1], v[5], v[6], v[2]),
    ]
    tris: list[Triangle] = []
    for a, b, c, d in quads:
        tris.append(Triangle(material, (a, b, c), None, None))
        tris.append(Triangle(material, (a, c, d), None, None))
    return tris


def _scene_box(
    name: str,
    x0: float,
    x1: float,
    y0: float,
    y1: float,
    z0: float,
    z1: float,
    *,
    groups: set[str] | None = None,
    visible: bool = True,
) -> SceneObject:
    return SceneObject(
        name=name,
        groups=groups or {'Phys_Floors'},
        triangles=_box_triangles(x0, x1, y0, y1, z0, z1),
        at=((x0 + x1) * 0.5, (y0 + y1) * 0.5, (z0 + z1) * 0.5),
        visible=visible,
    )


def _room_route():
    return {
        'schema_version': 1,
        'name': 'Phase6RoomUnit',
        'start': {'x': 0.0, 'z': 0.0, 'heading': '+x'},
        'sectors': [
            [
                {'road': 10},
                {
                    'id': 'r1',
                    'room': {
                        'tile_size': 7.5,
                        'entry_tile': 't0',
                        'exit_tile': 't2',
                        'tiles': [
                            {'id': 't0', 'gx': 0, 'gz': 0},
                            {'id': 't1', 'gx': 1, 'gz': 0},
                            {'id': 't2', 'gx': 2, 'gz': 0},
                            {'id': 't3', 'gx': 1, 'gz': 1},
                            {'id': 't4', 'gx': 1, 'gz': -1},
                        ],
                        'links': [
                            {'u': 't0', 'v': 't1', 'dir': '+x', 'kind': 'open'},
                            {'u': 't1', 'v': 't2', 'dir': '+x', 'kind': 'open'},
                            {'u': 't4', 'v': 't1', 'dir': '+z', 'kind': 'open'},
                            {'u': 't1', 'v': 't3', 'dir': '+z', 'kind': 'push_opening'},
                        ],
                        'stoppers': [{'id': 'stop_n', 'tile': 't1', 'side': '+z'}],
                        'boxes': [{'id': 'b1', 'tile': 't1'}],
                    },
                },
                {'road': 10},
            ],
            [{'road': 10}],
        ],
    }


class Phase6UnitTests(unittest.TestCase):
    def test_m61_forced_switch_continuity_lookahead_head_on_and_suggestions(self) -> None:
        # 1. Alternating-occlusion corridor:
        #    Point A (0,0,0): ONLY +X clear (+Z, -X, -Z blocked).
        #    Point B (5,0,0): ONLY -X clear (+X, +Z, -Z blocked).
        #    Single-point blind_spots == 0, YET forced_switches MUST be 1 -> status == 'failed'!
        floor = _scene_box('Lower_Floor', -5, 10, -1, 0, -5, 5)
        # Shared side walls blocking +Z and -Z at both x=0 and x=5 (rays at y~18.5 hit z=±11)
        wall_pz = _scene_box('Wall_PZ', -8, 14, 15, 22, 8, 14)
        wall_nz = _scene_box('Wall_NZ', -8, 14, 15, 22, -14, -8)
        # Thin horizontal baffles at y=[18.0, 19.0] (t=0.5 of ray -> dx=±11):
        #   A (x=0): -X ray crosses x=-11.0, +X ray crosses x=+11.0
        #   B (x=5): -X ray crosses x=-6.0,  +X ray crosses x=+16.0
        baffle_a_nx = _scene_box('Baffle_A_NX', -12.5, -9.5, 18.0, 19.0, -4.0, 4.0)
        baffle_b_px = _scene_box('Baffle_B_PX', 14.5, 17.5, 18.0, 19.0, -4.0, 4.0)

        samples = [
            CameraSample((0.0, 0.0, 0.0), 'seg_a', chain_id='main', heading=(1.0, 0.0)),
            CameraSample((5.0, 0.0, 0.0), 'seg_b', chain_id='main', heading=(1.0, 0.0)),
        ]
        rep = analyze_camera_occlusion(
            [floor, wall_pz, wall_nz, baffle_a_nx, baffle_b_px],
            sample_points=samples,
        )
        self.assertEqual(rep['blind_spots'], 0)
        self.assertEqual(rep['forced_switches'], 1, json.dumps(rep, indent=2))
        self.assertEqual(rep['status'], 'failed')
        self.assertEqual(rep['chains']['main']['forced_switches'], 1)
        self.assertGreaterEqual(rep['chains']['main']['min_switches'], 1)
        # At seg_a (heading=+X), ONLY +X (head-on!) is clear -> head_on_only & trailing_blocked!
        self.assertEqual(rep['head_on_only_samples'], 1)
        self.assertGreaterEqual(rep['trailing_blocked_samples'], 1)
        # Quantitative fix suggestions populated with lateral shift recommendations.
        self.assertGreater(len(rep['suggestions']), 0)
        self.assertTrue(rep['suggestions'][0]['recommended_actions'])
        self.assertIsNotNone(rep['suggestions'][0]['min_lateral_shift_x'])

        # 2. Lookahead road occlusion: ball at (0,0,0) clear from all 4 directions,
        #    but canopy right over the +5u lookahead point (5, 0, 0) blocks ALL 4 lookahead rays!
        canopy_ahead = _scene_box('Ahead_Canopy', 1.0, 9.0, 4.0, 5.0, -4.0, 4.0)
        rep_la = analyze_camera_occlusion(
            [floor, canopy_ahead],
            sample_points=[CameraSample((0.0, 0.0, 0.0), 'approach', chain_id='main', heading=(1.0, 0.0))],
        )
        self.assertEqual(rep_la['blind_spots'], 0)
        self.assertEqual(rep_la['lookahead_blocked_samples'], 1, json.dumps(rep_la, indent=2))
        self.assertEqual(rep_la['status'], 'review')

    def test_m61_perspective_pov_2x2_sheet_rendering(self) -> None:
        floor = _scene_box('Floor_Main', -10, 10, -1, 0, -10, 10)
        overhang = _scene_box('Upper_Slab', -8, 8, 12, 14, -8, 8)
        scene = [floor, overhang]
        rep = analyze_camera_occlusion(
            scene,
            sample_points=[CameraSample((0.0, 0.0, 0.0), 'under_slab', chain_id='main', heading=(1.0, 0.0))],
        )
        spots = hotspot_points(rep, limit=1)
        self.assertEqual(len(spots), 1)
        with tempfile.TemporaryDirectory(prefix='m61-pov-') as td:
            out_png = Path(td) / 'pov_01.png'
            render_camera_pov_sheet(
                scene,
                spots[0]['position'],
                out_png,
                label=spots[0]['label'],
                kind=spots[0]['kind'],
                details=spots[0].get('details'),
                heading=spots[0].get('heading'),
                panel_size=(160, 120),
            )
            self.assertTrue(out_png.is_file())
            with Image.open(out_png) as img:
                self.assertEqual(img.size, (160 * 2 + 4, 28 + (120 + 22) * 2 + 4))
                self.assertGreater(float(np.asarray(img).std()), 5.0)

    def test_m61_sightline_aware_3d_routing_avoids_lower_corridor(self) -> None:
        # Lower corridor sits across x=25..55 at y=0; upper corridor spans x=0..85 at y=15,
        # giving enough horizontal room (> 4*R) to detour laterally around the lower sightlines!
        lower_req = CorridorRequest(
            edge_id='lower_main',
            priority=1,
            start=PortPose(25.0, 0.0, 0.0, (1.0, 0.0)),
            goal=PortPose(55.0, 0.0, 0.0, (1.0, 0.0)),
        )
        upper_naive = CorridorRequest(
            edge_id='upper_deck',
            priority=2,
            start=PortPose(0.0, 15.0, 0.0, (1.0, 0.0)),
            goal=PortPose(85.0, 15.0, 0.0, (1.0, 0.0)),
            sightline_penalty=0.0,
        )
        upper_aware = CorridorRequest(
            edge_id='upper_deck',
            priority=2,
            start=PortPose(0.0, 15.0, 0.0, (1.0, 0.0)),
            goal=PortPose(85.0, 15.0, 0.0, (1.0, 0.0)),
            sightline_penalty=35.0,
        )

        routed_base, _ = plan_corridor_set([lower_req], [], max_expansions=1500)
        lower_targets = tuple(routed_base['lower_main'].world_points[::2])

        sp_naive = Space()
        for v in routed_base['lower_main'].volumes:
            sp_naive.add(v)
        naive_res = route_free_segment(
            CorridorRequest(
                edge_id='upper_naive',
                priority=2,
                start=upper_naive.start,
                goal=upper_naive.goal,
                sightline_penalty=0.0,
                sightline_targets=lower_targets,
            ),
            sp_naive,
            max_expansions=2500,
        )
        routed_aware, _ = plan_corridor_set([lower_req, upper_aware], [], max_expansions=4000)
        aware_res = routed_aware['upper_deck']

        self.assertGreater(naive_res.sightline_hits, 0)
        self.assertLess(aware_res.sightline_hits, naive_res.sightline_hits)
        # Both start and goal poses remain exact!
        self.assertAlmostEqual(aware_res.world_points[0][0], 0.0, places=3)
        self.assertAlmostEqual(aware_res.world_points[-1][0], 85.0, places=3)
        self.assertAlmostEqual(aware_res.world_points[-1][1], 15.0, places=3)
        # Aware path detoured laterally away from z=0 over the lower track!
        max_abs_z = max(abs(p[2]) for p in aware_res.world_points)
        self.assertGreater(max_abs_z, 4.0)

    def test_m62_and_m63_semantic_subgoals_and_invariants_derivation(self) -> None:
        route = _room_route()
        with tempfile.TemporaryDirectory(prefix='m62-sem-') as td:
            pdir = Path(td) / 'proj'
            self.assertEqual(route_build.build(route, pdir, None, 'Phase6RoomUnit'), 0)
            sem = json.loads((pdir / 'gameplay_semantics.json').read_text(encoding='utf-8'))
            rp = json.loads((pdir / 'route_points.json').read_text(encoding='utf-8'))

            subgoals = derive_semantic_subgoals(sem, route_points=rp)
            kinds = [sg.kind for sg in subgoals]
            self.assertIn('reach', kinds)
            self.assertIn('checkpoint', kinds)
            self.assertEqual(kinds[-1], 'finish')

            invs = derive_anti_cheese_invariants(sem)
            inv_kinds = {i.kind for i in invs}
            self.assertIn('blocked_push', inv_kinds)
            self.assertIn('early_finish', inv_kinds)

            # Verify invariant breach evaluator positive/negative cases.
            fz = AntiCheeseInvariant('fz', 'forbidden_zone', box=(10, 20, -2, 2, -3, 3))
            alive_inside = State(400, 0, 0, False, 'Wood', (15.0, 0.5, 0.0), (0, 0, 0), None, None)
            dead_inside = State(400, 1, 0, False, 'Wood', (15.0, 0.5, 0.0), (0, 0, 0), None, None)
            alive_outside = State(400, 0, 0, False, 'Wood', (5.0, 0.5, 0.0), (0, 0, 0), None, None)
            self.assertIsNotNone(evaluate_invariant_breach(fz, alive_inside))
            self.assertIsNone(evaluate_invariant_breach(fz, dead_inside))
            self.assertIsNone(evaluate_invariant_breach(fz, alive_outside))

            ef = AntiCheeseInvariant('ef', 'early_finish', min_checkpoints=1)
            early_win = State(500, 0, 0, True, 'Wood', (50.0, 0.5, 0.0), (0, 0, 0), None, None)
            legal_win = State(500, 0, 1, True, 'Wood', (50.0, 0.5, 0.0), (0, 0, 0), None, None)
            self.assertIsNotNone(evaluate_invariant_breach(ef, early_win))
            self.assertIsNone(evaluate_invariant_breach(ef, legal_win))

    def test_m64_dx_init_doctor_and_end_to_end_pipeline(self) -> None:
        with tempfile.TemporaryDirectory(prefix='m64-dx-') as td:
            root = Path(td)
            # 1. `doctor --json` runs cleanly even without external game assets.
            doc_buf = io.StringIO()
            with redirect_stdout(doc_buf):
                rc_doc = cli.main(['doctor', '--nmo', sys.executable, '--json'])
            self.assertEqual(rc_doc, 0)
            doc_out = json.loads(doc_buf.getvalue())
            self.assertIn(doc_out['status'], ('ready', 'partial'))
            self.assertIn('checkpoint_pool', doc_out)
            self.assertIn('nmo_native_bridge', doc_out)

            # 2. `init` scaffolds all 3 templates cleanly and protects existing files.
            for tmpl in ('route', 'graph', 'room'):
                tdir = root / f'proj_{tmpl}'
                buf = io.StringIO()
                with redirect_stdout(buf):
                    rc = cli.main(['init', str(tdir), '--template', tmpl, '--json'])
                self.assertEqual(rc, 0)
                init_out = json.loads(buf.getvalue())
                self.assertEqual(init_out['template'], tmpl)
                self.assertTrue((tdir / 'pipeline.json').is_file())
                # Re-running without --force must fail cleanly (exit 2).
                err_buf = io.StringIO()
                with redirect_stdout(err_buf):
                    rc_dup = cli.main(['init', str(tdir), '--template', tmpl])
                self.assertNotEqual(rc_dup, 0)

            # Verify graph scaffold compiles via plan_level_graph.
            planned = plan_level_graph(root / 'proj_graph' / 'level_graph.json')
            self.assertGreaterEqual(len(planned.route['sectors']), 2)

            # 3. End-to-end declarative `pipeline` (graph -> build -> camera -> preview) writes summary.
            pipe_path = root / 'proj_graph' / 'pipeline.json'
            pipe_spec = json.loads(pipe_path.read_text(encoding='utf-8'))
            pipe_spec.pop('verify', None)  # keep pure offline without real nmo
            pipe_spec['camera'] = {'step': 5.0, 'pov_top': 1}
            pipe_spec['preview'] = {'out': 'preview', 'iso_4way': False}
            pipe_path.write_text(json.dumps(pipe_spec, indent=2), encoding='utf-8')

            pbuf = io.StringIO()
            with redirect_stdout(pbuf):
                rc_pipe = cli.main(['pipeline', str(pipe_path), '--json'])
            self.assertEqual(rc_pipe, 0, pbuf.getvalue())
            pipe_out = json.loads(pbuf.getvalue())
            self.assertEqual(pipe_out['status'], 'passed')
            self.assertIn('plan', pipe_out['stages'])
            self.assertIn('build', pipe_out['stages'])
            self.assertIn('camera', pipe_out['stages'])
            self.assertIn('preview', pipe_out['stages'])
            self.assertTrue(Path(pipe_out['summary_file']).is_file())


@unittest.skipUnless(
    _live_ready(),
    'Set NMO_TEST_CLI, BALLANCE_GAME_DIR, and BALLANCE_ELEMENTS_DIR for live Phase 6 tests',
)
class Phase6LiveTests(unittest.TestCase):
    def test_room_body_binding_and_starting_in_second_sector(self) -> None:
        from ballance.runtime import resolve_run_input
        from ballance.verify.bodies import bind_box
        from ballance.runtime.control import replay_control_commands

        nmo, game = Nmo(NMO_BIN), Path(GAME_DIR)
        with tempfile.TemporaryDirectory() as td:
            folder = Path(td) / 'room'
            route = _room_route()
            route['sectors'][0][1]['room']['boxes'].append({'id': 'b2', 'tile': 't3'})
            route_build.build(route, folder, Path(ELEMENTS_DIR), 'TwoBoxes')
            world = resolve_run_input(folder, nmo, game)
            boxes = world.load_semantics()['rooms'][0]['boxes']
            initial = replay_control_commands(
                nmo, game, world.level_nmo, [], run_input=world
            ).opening_state
            ids = [bind_box(initial, b['native_name'], tuple(b['spawn_position'])) for b in boxes]
            self.assertNotIn(None, ids)
            self.assertEqual(len(set(ids)), 2)
            rules = derive_anti_cheese_invariants(world.load_semantics())
            blocked = [rule for rule in rules if rule.kind == 'blocked_push']
            self.assertEqual(
                {r.body_spawn for r in blocked}, {tuple(b['spawn_position']) for b in boxes}
            )
            self.assertEqual(
                derive_anti_cheese_invariants(world.load_semantics(), start_sector=2), []
            )
            coverage = fuzz_anti_cheese(
                world, nmo, game, invariants=blocked, episodes=1, steps_per_episode=1, step_frames=2
            )
            self.assertEqual(coverage['verdict'], 'CLEAN_UNDER_BUDGET', coverage)
            goal = SemanticSubgoal(
                'observed-box',
                'push_box',
                tuple(boxes[0]['spawn_position']),
                box_name=boxes[0]['native_name'],
                box_spawn=tuple(boxes[0]['spawn_position']),
            )
            solved = solve_level_hierarchical(
                world, nmo, game, subgoals=[goal], node_budget=0, require_finish=False
            )
            self.assertTrue(solved['replay']['replay_verified'])
            remaining = solve_level_hierarchical(folder, nmo, game, sector=2, node_budget=60)
            self.assertEqual(remaining['verdict'], 'PASS', remaining)
            self.assertEqual([sg['kind'] for sg in remaining['subgoals']], ['finish'])

    def test_m62_live_benchmark_hierarchical_solve_replay_and_budget_exhausted(self) -> None:
        assert NMO_BIN is not None and GAME_DIR is not None and ELEMENTS_DIR is not None
        os.environ.setdefault('NMO_DATA_DIR', str(REPO_ROOT / 'data'))
        nmo = Nmo(NMO_BIN)
        game = Path(GAME_DIR)
        elem = Path(ELEMENTS_DIR)
        has_pool = supports_checkpoint_pool(nmo)

        with tempfile.TemporaryDirectory(prefix='m62-live-') as td:
            root = Path(td)
            # 1. Solvable level -> PASS + independent fresh-world replay verified!
            pdir = root / 'solvable'
            route_ok = {
                'schema_version': 1,
                'name': 'M62Solvable',
                'start': {'x': 0.0, 'z': 0.0, 'heading': '+x'},
                'sectors': [[{'road': 15}]],
            }
            self.assertEqual(route_build.build(route_ok, pdir, elem, 'M62Solvable'), 0)
            res = solve_level_hierarchical(
                pdir, nmo, game, workers=2 if has_pool else 1, node_budget=120, max_frames=2000
            )
            self.assertEqual(res['status'], 'passed', json.dumps(res, indent=2))
            self.assertEqual(res['verdict'], 'PASS')
            self.assertTrue(res['replay']['replay_verified'])
            self.assertTrue(res['replay']['finished'])
            self.assertEqual(res['replay']['deaths'], 0)

            # 2. Tampered command sequence MUST fail fresh-world independent replay!
            tampered = replay_commands_fresh_world(
                nmo,
                game,
                Path(res['level']),
                ['step 20 0'],
                require_finish=True,
            )
            self.assertFalse(tampered['replay_verified'])
            self.assertTrue(tampered['reasons'])

            # 3. Single-room throughput benchmark (when checkpoint pool binary is provided).
            if has_pool:
                bench = benchmark_room_solver_throughput(
                    nmo, game, Path(res['level']), workers_list=(1, 4), batches=2, step_frames=20
                )
                self.assertEqual(len(bench['runs']), 2)
                for run in bench['runs']:
                    self.assertGreater(run['frames_per_sec'], 100.0)
                    self.assertGreater(run['nodes_per_sec'], 5.0)
                    self.assertGreater(run['median_restore_us'], 0.0)

            # 4. Unreachable goal behind solid wall -> INCONCLUSIVE (budget exhausted)!
            pdir_blocked = root / 'blocked'
            route_blocked = {
                'schema_version': 1,
                'name': 'M62Blocked',
                'start': {'x': 0.0, 'z': 0.0, 'heading': '+x'},
                'sectors': [[{'road': 15}]],
            }
            self.assertEqual(route_build.build(route_blocked, pdir_blocked, elem, 'M62Blocked'), 0)
            from ballance.verify.semantic_solver import SemanticSubgoal

            res_inc = solve_level_hierarchical(
                pdir_blocked,
                nmo,
                game,
                workers=2 if has_pool else 1,
                node_budget=18,
                max_frames=900,
                subgoals=[
                    SemanticSubgoal('unreachable/sky', 'reach', (200.0, 25.0, 0.0), radius=2.0)
                ],
                require_finish=False,
            )
            self.assertEqual(res_inc['status'], 'inconclusive', json.dumps(res_inc, indent=2))
            self.assertEqual(res_inc['verdict'], 'INCONCLUSIVE (budget exhausted)')
            self.assertIsNone(res_inc['replay'])

    def test_m63_live_anti_cheese_fuzz_catches_breach_and_clears_after_fix(self) -> None:
        assert NMO_BIN is not None and GAME_DIR is not None and ELEMENTS_DIR is not None
        os.environ.setdefault('NMO_DATA_DIR', str(REPO_ROOT / 'data'))
        nmo = Nmo(NMO_BIN)
        game = Path(GAME_DIR)
        elem = Path(ELEMENTS_DIR)
        has_pool = supports_checkpoint_pool(nmo)

        # Forbidden zone strictly beyond the guard_room masonry wall (wall sits at x ≈ 27.9):
        #   - vuln (`road: 35` spans x=12.39..47.39) enters x=30..46 freely -> BREACHED!
        #   - fixed (solid 6.5u room wall seals off +X at x=27.9) blocks entry -> CLEAN_UNDER_BUDGET!
        inv = AntiCheeseInvariant(
            invariant_id='cheese/forbidden_ahead',
            kind='forbidden_zone',
            description='Ball must not enter the guarded zone beyond x=30 without unlocking',
            box=(30.0, 46.0, -3.0, 5.0, -6.0, 6.0),
            attract_point=(36.0, 0.5, 0.0),
        )

        with tempfile.TemporaryDirectory(prefix='m63-fuzz-') as td:
            root = Path(td)
            # 1. Vulnerable level (open road straight into forbidden zone) -> BREACHED + replay confirmed!
            pdir_vuln = root / 'vuln'
            route_vuln = {
                'schema_version': 1,
                'name': 'M63Vuln',
                'start': {'x': 0.0, 'z': 0.0, 'heading': '+x'},
                'sectors': [[{'road': 35}]],
            }
            self.assertEqual(route_build.build(route_vuln, pdir_vuln, elem, 'M63Vuln'), 0)
            vuln_res = fuzz_anti_cheese(
                pdir_vuln,
                nmo,
                game,
                invariants=[inv],
                seed=7,
                episodes=8,
                steps_per_episode=5,
                step_frames=35,
                workers=2 if has_pool else 1,
            )
            self.assertEqual(vuln_res['status'], 'failed', json.dumps(vuln_res, indent=2))
            self.assertEqual(vuln_res['verdict'], 'BREACHED')
            self.assertGreaterEqual(len(vuln_res['breaches']), 1)
            self.assertTrue(vuln_res['breaches'][0]['replay_verified'])

            # 2. Fixed level (solid 6.5u room masonry wall sealing off +X before x=22) -> CLEAN_UNDER_BUDGET!
            pdir_fixed = root / 'fixed'
            route_fixed = {
                'schema_version': 1,
                'name': 'M63Fixed',
                'start': {'x': 0.0, 'z': 0.0, 'heading': '+x'},
                'sectors': [
                    [
                        {'road': 5},
                        {
                            'id': 'guard_room',
                            'room': {
                                'tile_size': 7.5,
                                'entry_tile': 't0',
                                'exit_tile': 't1',
                                'exit_dir': '+z',
                                'tiles': [
                                    {'id': 't0', 'gx': 0, 'gz': 0},
                                    {'id': 't1', 'gx': 0, 'gz': 1},
                                ],
                                'links': [{'u': 't0', 'v': 't1', 'dir': '+z', 'kind': 'open'}],
                            },
                        },
                        {'road': 10},
                    ]
                ],
            }
            self.assertEqual(route_build.build(route_fixed, pdir_fixed, elem, 'M63Fixed'), 0)
            fixed_res = fuzz_anti_cheese(
                pdir_fixed,
                nmo,
                game,
                invariants=[inv],
                seed=7,
                episodes=8,
                steps_per_episode=5,
                step_frames=35,
                workers=2 if has_pool else 1,
            )
            self.assertEqual(fixed_res['status'], 'passed', json.dumps(fixed_res, indent=2))
            self.assertEqual(fixed_res['verdict'], 'CLEAN_UNDER_BUDGET')
            self.assertEqual(fixed_res['breaches'], [])

    def test_m64_live_dx_doctor_and_solve_cli(self) -> None:
        assert NMO_BIN is not None and GAME_DIR is not None and ELEMENTS_DIR is not None
        os.environ.setdefault('NMO_DATA_DIR', str(REPO_ROOT / 'data'))
        buf = io.StringIO()
        with redirect_stdout(buf):
            rc = cli.main(
                ['doctor', '--nmo', NMO_BIN, '--game', GAME_DIR, '--elements', ELEMENTS_DIR, '--json']
            )
        self.assertEqual(rc, 0)
        doc = json.loads(buf.getvalue())
        self.assertTrue(doc['nmo_cli']['ok'])
        self.assertTrue(doc['game_dir']['ok'])
        self.assertTrue(doc['elements_dir']['ok'])

        with tempfile.TemporaryDirectory(prefix='m64-live-') as td:
            pdir = Path(td) / 'proj'
            route = {
                'schema_version': 1,
                'name': 'M64Cli',
                'start': {'x': 0.0, 'z': 0.0, 'heading': '+x'},
                'sectors': [[{'road': 15}]],
            }
            self.assertEqual(route_build.build(route, pdir, Path(ELEMENTS_DIR), 'M64Cli'), 0)
            sbuf = io.StringIO()
            with redirect_stdout(sbuf):
                rc_s = cli.main(
                    ['solve', str(pdir), '--nmo', NMO_BIN, '--game', GAME_DIR, '--budget', '100', '--json']
                )
            self.assertEqual(rc_s, 0, sbuf.getvalue())
            sout = json.loads(sbuf.getvalue())
            self.assertEqual(sout['verdict'], 'PASS')
            self.assertTrue(sout['replay']['replay_verified'])
            root = Path(td)
            (root / 'route.json').write_text(json.dumps(route), encoding='utf-8')
            spec = root / 'pipeline.json'
            spec.write_text(
                json.dumps(
                    {
                        'route': 'route.json',
                        'out': 'release',
                        'elements': ELEMENTS_DIR,
                        'pack': {'compress': 9},
                        'solve': {'node_budget': 120},
                        'fuzz': {'episodes': 1},
                    }
                ),
                encoding='utf-8',
            )
            packed = io.StringIO()
            with redirect_stdout(packed):
                cli.main(['pipeline', str(spec), '--nmo', NMO_BIN, '--game', GAME_DIR, '--json'])
            stages = json.loads(packed.getvalue())['stages']
            self.assertTrue(stages['solve']['replay_verified'], stages)
            for stage in ('solve', 'fuzz'):
                self.assertEqual(stages[stage]['nmo_sha256'], stages['pack']['nmo_sha256'])
            raw = io.StringIO()
            with redirect_stdout(raw):
                code = cli.main(
                    [
                        'solve',
                        str(root / 'release' / 'Level_01.NMO'),
                        '--nmo',
                        NMO_BIN,
                        '--game',
                        GAME_DIR,
                        '--budget',
                        '120',
                        '--json',
                    ]
                )
            self.assertEqual(code, 0, raw.getvalue())
            self.assertTrue(json.loads(raw.getvalue())['replay']['replay_verified'])


if __name__ == '__main__':
    unittest.main()
