"""Dual-run parity suite comparing btk-parity outputs against Python BallanceToolkit."""

from __future__ import annotations

import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

EMBEDDED_ASSET_SOURCES: tuple[tuple[str, str], ...] = (
    ('specs/game_rules.json', 'ballance/specs/game_rules.json'),
    ('specs/gltf_rules.json', 'ballance/specs/gltf_rules.json'),
    ('specs/mechanism_rules.json', 'ballance/specs/mechanism_rules.json'),
    ('specs/physics_calibration.json', 'ballance/specs/physics_calibration.json'),
    ('specs/piece_catalog.json', 'ballance/specs/piece_catalog.json'),
    ('specs/plan_archetypes.json', 'ballance/specs/plan_archetypes.json'),
    ('specs/room_catalog.json', 'ballance/specs/room_catalog.json'),
    ('specs/script_rules.json', 'ballance/specs/script_rules.json'),
    ('data/base_ballance_bb_manifest.json', 'data/base_ballance_bb_manifest.json'),
    ('data/level_materials.json', 'data/level_materials.json'),
    ('data/mechanism_parameters.json', 'data/mechanism_parameters.json'),
    ('data/motion_catalog.json', 'data/motion_catalog.json'),
    ('data/resource_catalog.json', 'data/resource_catalog.json'),
    ('route/piece_guide.json', 'ballance/route/piece_guide.json'),
    ('web/live_page.html', 'ballance/live_page.html'),
    ('web/view3d.js', 'ballance/view3d.js'),
    ('web/timeline.html', 'ballance/verify/timeline.html'),
    ('verify/ToolkitProbe.mod.as', 'ballance/verify/ToolkitProbe.mod.as'),
)


def _env_file(*names: str) -> Path | None:
    for name in names:
        raw = os.environ.get(name)
        if raw:
            p = Path(raw)
            if p.is_file():
                return p
    return None


def _env_dir(*names: str) -> Path | None:
    for name in names:
        raw = os.environ.get(name)
        if raw:
            p = Path(raw)
            if p.is_dir():
                return p
    return None


PARITY_BIN = _env_file('BTK_PARITY_BIN')


def _resolve_ballance_bin() -> Path | None:
    explicit = _env_file('BTK_BALLANCE_BIN')
    if explicit is not None:
        return explicit
    if PARITY_BIN is not None:
        candidate = PARITY_BIN.parent.parent / 'ballance' / 'ballance'
        if candidate.is_file():
            return candidate
    return None


BALLANCE_BIN = _resolve_ballance_bin()


@unittest.skipIf(PARITY_BIN is None, 'BTK_PARITY_BIN not set')
class CppParityTests(unittest.TestCase):
    def _run_parity(self, *args: str) -> bytes:
        assert PARITY_BIN is not None
        res = subprocess.run(
            [str(PARITY_BIN), *args],
            capture_output=True,
            check=False,
        )
        err = res.stderr.decode('utf-8', errors='replace')
        self.assertEqual(res.returncode, 0, msg=f'btk-parity {args} failed: {err}')
        return res.stdout

    def _require_retail_level(self, number: int) -> tuple[Path, Path, Path]:
        nmo_exe = _env_file('NMO_TEST_CLI', 'NMO', 'NMO_BIN')
        game_dir = _env_dir('BALLANCE', 'BALLANCE_GAME_DIR')
        if nmo_exe is None or game_dir is None:
            self.skipTest('Set NMO_TEST_CLI (or NMO) and BALLANCE to run native parity tests')
        level = game_dir / '3D Entities' / 'Level' / f'Level_{number:02d}.NMO'
        if not level.is_file():
            self.skipTest(f'Retail level not found: {level}')
        return nmo_exe, game_dir, level

    def test_embedded_assets_match_repo_files_byte_for_byte(self):
        listed = self._run_parity('list-assets').decode('utf-8').splitlines()
        listed_map = dict(line.split('\t', 1) for line in listed)
        self.assertEqual(len(listed_map), len(EMBEDDED_ASSET_SOURCES))

        for logical_path, repo_rel in EMBEDDED_ASSET_SOURCES:
            expected = (ROOT / repo_rel).read_bytes()
            self.assertEqual(int(listed_map[logical_path]), len(expected))
            actual = self._run_parity('dump-asset', logical_path)
            self.assertEqual(actual, expected, msg=f'Mismatch on embedded asset {logical_path}')

    def test_death_zone_timing_and_mechanism_penalties_match_python(self):
        from ballance.game.catalog import mechanism_step_penalty
        from ballance.game.death_zone_timing import evaluate_death_slab_timing

        for boxes, thick, drop in ((1, 5.0, 10.0), (12, 2.0, 60.0), (25, 18.0, 120.0)):
            py = evaluate_death_slab_timing(
                box_count=boxes, slab_thickness=thick, drop_height=drop,
            )
            raw = self._run_parity('death-zone', str(boxes), str(thick), str(drop))
            cpp = json.loads(raw.decode('utf-8'))
            self.assertEqual(cpp['revisit_frames'], py.revisit_frames)
            self.assertEqual(cpp['passes'], py.passes)
            self.assertAlmostEqual(cpp['entry_vy'], py.entry_vy, places=9)
            self.assertAlmostEqual(cpp['exit_vy'], py.exit_vy, places=9)
            self.assertAlmostEqual(cpp['dwell_frames'], py.dwell_frames, places=9)
            self.assertAlmostEqual(
                cpp['min_required_thickness'], py.min_required_thickness, places=9,
            )

        for action in ('ride', 'push'):
            for part in ('P_Box', 'P_Modul_29_Platte', 'P_Modul_01_Pusher', 'P_Modul_30_Wippe'):
                for ball in ('Wood', 'Stone', 'Paper'):
                    py_cost = mechanism_step_penalty(action, part, ball)
                    raw = self._run_parity('penalty', action, part, ball)
                    cpp_cost = float(raw.decode('utf-8').strip())
                    self.assertAlmostEqual(cpp_cost, py_cost, places=9)

    def test_libnmo_bridge_parity_on_retail_level(self):
        from ballance.core.nmo import Nmo

        nmo_exe, _, level = self._require_retail_level(1)
        py_nmo = Nmo(str(nmo_exe))
        py_objs = py_nmo.data('object', 'list', str(level))['objects']
        py_groups = py_nmo.groups(level)
        py_geom = py_nmo.extract_scene_geometry(
            level, include_hidden=True, derive_normals=True,
        )
        assert py_geom is not None

        cpp = json.loads(
            self._run_parity('nmo-inspect', str(nmo_exe), str(level)).decode('utf-8'),
        )
        self.assertTrue(cpp['native'])
        self.assertEqual(cpp['object_count'], len(py_objs))
        self.assertEqual(cpp['group_count'], len(py_groups))
        self.assertEqual(cpp['scene_entities'], len(py_geom.entities))
        self.assertEqual(cpp['scene_triangles'], int(py_geom.positions_xyz.shape[0]))
        self.assertEqual(cpp['scene_materials'], len(py_geom.material_names_by_id))

    def test_scene_load_and_state_key_match_python(self):
        from ballance.core.nmo import Nmo
        from ballance.extract import scene as py_scene
        from ballance.runtime.control import non_ball_bodies_key, read_state

        bodies_json = (
            '[[1,"Ball_Wood",1,2,3],[2,"P_Box_01",10,20,30],[3,"Ball_Stone",4,5,6]]'
        )
        raw_line = (
            '{"frame":420,"gameplay":{"deaths":0,"checkpoints":1,"finished":false},'
            '"ball":{"name":"Ball_Wood","position":[1,2,3],"velocity":[0,0,0]},'
            f'"bodies":{bodies_json}}}'
        )
        doc = json.loads(raw_line)
        doc['bodies'] = bodies_json
        py_st = read_state(doc)
        py_key = non_ball_bodies_key(py_st)
        cpp_key = self._run_parity('state-key', raw_line).decode('utf-8').strip()
        self.assertEqual(cpp_key, py_key)

        nmo_exe, _, level = self._require_retail_level(1)
        py_nmo = Nmo(str(nmo_exe))
        py_objs = py_scene.load(level, py_nmo, hidden=True)
        py_lobjs = py_scene.level_objects(level, py_nmo)

        cpp = json.loads(
            self._run_parity('scene-load', str(nmo_exe), str(level)).decode('utf-8'),
        )
        self.assertEqual(cpp['scene_objects'], len(py_objs))
        self.assertEqual(cpp['visible_objects'], sum(1 for o in py_objs if o.visible))
        self.assertEqual(cpp['total_triangles'], sum(o.triangle_count for o in py_objs))
        self.assertEqual(cpp['level_3d_objects'], len(py_lobjs))

    def test_ground_build_matches_python_on_retail_level(self):
        from ballance.autoplay import space as py_space
        from ballance.core.nmo import Nmo
        from ballance.extract import scene as py_scene

        nmo_exe, _, level = self._require_retail_level(1)
        py_nmo = Nmo(str(nmo_exe))
        py_objs = py_scene.load(level, py_nmo, hidden=True)
        py_ground = py_space.ground(py_objs)
        py_nodes = sum(len(hs) for hs in py_ground.layers.values())
        py_hsum = sum(h for hs in py_ground.layers.values() for h in hs)

        cpp = json.loads(
            self._run_parity('ground-stats', str(nmo_exe), str(level)).decode('utf-8'),
        )
        self.assertEqual(cpp['marks'], len(py_ground.marks))
        self.assertAlmostEqual(cpp['cells'], len(py_ground.layers), delta=25)
        self.assertAlmostEqual(cpp['nodes'], py_nodes, delta=30)
        self.assertAlmostEqual(cpp['rails'], len(py_ground.rails), delta=25)
        self.assertLess(abs(cpp['height_sum'] - py_hsum) / max(abs(py_hsum), 1.0), 1e-3)

    def test_modules_ways_guide_and_regions_match_python_on_retail_level(self):
        from ballance.autoplay import guide as gmod, modules as mod, regions as rmod, space
        from ballance.core.nmo import Nmo
        from ballance.extract import scene as py_scene

        nmo_exe, game_dir, level = self._require_retail_level(6)
        py_nmo = Nmo(str(nmo_exe))

        raw_mod = self._run_parity(
            'modules-inspect', str(nmo_exe), str(game_dir), str(level),
        )
        cpp_mod = json.loads(raw_mod.decode('utf-8'))
        pl = mod.placed(level, py_nmo)
        gp = mod.ground_parts(level, game_dir, py_nmo)
        ff = mod.fan_fields(level, game_dir, py_nmo)
        self.assertEqual(cpp_mod['placed'], len(pl))
        self.assertEqual(cpp_mod['ground_parts'], len(gp))
        self.assertEqual(cpp_mod['ground_part_triangles'], sum(o.triangle_count for o in gp))
        self.assertEqual(cpp_mod['fan_fields'], len(ff))

        sc = py_scene.load(level, py_nmo, hidden=True)
        terr = space.ground(sc, gp)
        trafos = {k: v for k, v in terr.marks.items() if k.startswith('P_Trafo_')}
        goals = sorted(
            k for k in terr.marks if k.startswith(('PC_TwoFlames', 'PC_CheckPoints'))
        )
        for k in terr.marks:
            if k.startswith('PE_Balloon'):
                goals.append(k)
                break
        start_at = next(v for k, v in terr.marks.items() if k.startswith('PS_FourFlames'))
        ways = gmod.Ways(terr, ff, trafos)
        gd = gmod.Guide(ways, terr.marks[goals[0]])
        start_pt = (start_at[0], start_at[1] + 2.0, start_at[2])
        gd.start_from(start_pt, 'Wood')
        py_brk, py_rem = gd.break_count(start_pt, 'Wood', exact=False)
        py_rr = rmod.rolling_regions(ways)

        raw_g = self._run_parity('guide-stats', str(nmo_exe), str(game_dir), str(level))
        cpp_g = json.loads(raw_g.decode('utf-8'))
        self.assertEqual(cpp_g['lift_edges'], sum(len(v) for v in ways.lifts.values()))
        self.assertEqual(cpp_g['sector1_breaks'], py_brk)
        self.assertAlmostEqual(cpp_g['sector1_rem'], py_rem, delta=1e-2)
        self.assertAlmostEqual(cpp_g['wood_regions'], len(py_rr.regions['Wood']), delta=5)

    def _run_cli(self, *args: str, ok_codes: tuple[int, ...] = (0,)) -> str:
        if BALLANCE_BIN is None:
            self.skipTest('ballance binary not found alongside BTK_PARITY_BIN')
        res = subprocess.run(
            [str(BALLANCE_BIN), *args],
            capture_output=True,
            check=False,
        )
        err = res.stderr.decode('utf-8', errors='replace')
        self.assertIn(res.returncode, ok_codes, msg=f'ballance {args} failed: {err}')
        return res.stdout.decode('utf-8')

    def test_pieces_schema_and_route_build_parity(self):
        from ballance.route.build import build as py_build_route
        from ballance.route.ir.specs import PIECE_CATALOG
        from ballance.route.schema import route_schema

        cpp_pieces = json.loads(self._run_cli('pieces', '--json'))
        self.assertEqual(set(cpp_pieces), set(PIECE_CATALOG.all_kinds()))

        cpp_schema = json.loads(self._run_cli('schema', '--compact'))
        py_schema = route_schema()
        self.assertEqual(cpp_schema.get('$schema'), py_schema.get('$schema'))
        self.assertEqual(
            set(cpp_schema.get('$defs', {}).keys()),
            set(py_schema.get('$defs', {}).keys()),
        )

        route_spec = {
            'schema_version': 1,
            'name': 'ParityRoute',
            'start': {'x': 0, 'y': 0, 'z': 0, 'heading': '+x'},
            'sectors': [[
                {'road': 20},
                {'area': [15, 15]},
                {'road': 10},
                {'turn': 'left'},
                {'road': 15, 'drop': -2.5},
                {'rail': 15},
                {'road': 10},
            ]],
        }
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            route_json = root / 'route.json'
            route_json.write_text(json.dumps(route_spec), encoding='utf-8')
            py_dir = root / 'py_out'
            cpp_dir = root / 'cpp_out'
            py_build_route(route_json, py_dir, None, 'ParityRoute')
            cpp_res = json.loads(
                self._run_cli(
                    'build', str(route_json), '-o', str(cpp_dir),
                    '--name', 'ParityRoute', '--json',
                ),
            )
            self.assertEqual(cpp_res['sectors'], 1)
            self.assertTrue((cpp_dir / 'manifest.json').is_file())
            self.assertTrue((cpp_dir / 'build_info.json').is_file())
            py_man = json.loads((py_dir / 'manifest.json').read_text(encoding='utf-8'))
            cpp_man = json.loads((cpp_dir / 'manifest.json').read_text(encoding='utf-8'))
            self.assertGreater(len(cpp_man['scenes'][0]['objects']), 0)
            self.assertGreater(len(py_man['scenes'][0]['objects']), 0)
            py_groups = {g['name'] for g in py_man['groups']}
            cpp_groups = {g['name'] for g in cpp_man['groups']}
            self.assertEqual(cpp_groups, py_groups)

    def test_extract_check_info_materials_and_camera_parity_on_retail_level(self):
        from ballance.core.nmo import Nmo
        from ballance.extract import check as py_check, scene as py_scene, summary as py_summary
        from ballance.verify import camera_occlusion as py_cam

        nmo_exe, game_dir, level = self._require_retail_level(1)
        py_nmo = Nmo(str(nmo_exe))

        py_chk = py_check.check(level, py_nmo)
        cpp_chk = json.loads(
            self._run_cli('check', str(level), '--nmo', str(nmo_exe), '--json'),
        )
        self.assertEqual(cpp_chk['errors'], py_chk.count('error'))
        self.assertEqual(cpp_chk['warnings'], py_chk.count('warning'))

        py_sum = py_summary.level_summary(level, py_nmo, game=game_dir)
        cpp_sum = json.loads(
            self._run_cli(
                'info', str(level), '--nmo', str(nmo_exe), '--game', str(game_dir), '--json',
            ),
        )
        self.assertEqual(cpp_sum['objects'], py_sum['objects'])
        self.assertEqual(cpp_sum['groups'], py_sum['groups'])
        self.assertEqual(len(cpp_sum['sectors']), len(py_sum['sectors']))
        self.assertEqual(cpp_sum['markers'], py_sum['markers'])

        cpp_mats = json.loads(
            self._run_cli('materials', str(level), '--nmo', str(nmo_exe), '--json'),
        )
        self.assertGreater(len(cpp_mats), 0)

        py_sc = py_scene.load(level, py_nmo, hidden=True)
        py_cam_rep = py_cam.analyze_camera_occlusion(py_sc)
        cpp_cam = json.loads(
            self._run_cli(
                'camera', str(level), '--nmo', str(nmo_exe), '--json', ok_codes=(0, 1),
            ),
        )
        self.assertEqual(cpp_cam['status'], py_cam_rep['status'])
        self.assertEqual(cpp_cam['samples_tested'], py_cam_rep['samples_tested'])


if __name__ == '__main__':
    unittest.main()
