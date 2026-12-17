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
    ('templates/graph.json', 'cpp/assets/templates/graph.json'),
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
    ('web/editor.html', 'cpp/assets/web/editor.html'),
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

    def test_connect_preview_and_legacy_route_output(self):
        from ballance.plan.returns import plan_return
        from ballance.route.layout import Layout
        from tests.test_return_and_client import example

        route = example()
        expected, summary = plan_return(route, 'B', 'A', edge_id='Loop')
        with tempfile.TemporaryDirectory() as td:
            src = Path(td) / 'input.json'
            dst = Path(td) / 'output.json'
            src.write_text(json.dumps(route))
            args = ('connect', str(src), '--from', 'B', '--to', 'A', '--id', 'Loop')
            preview = json.loads(self._run_cli(*args))
            self.assertFalse(dst.exists())
            self.assertEqual(preview.keys(), summary.keys())
            self.assertAlmostEqual(preview['length'], summary['length'])
            self.assertEqual(len(preview['points']), len(summary['points']))
            for point, ref in zip(preview['points'], summary['points']):
                for value, target in zip(point, ref):
                    self.assertAlmostEqual(value, target)
            self._run_cli(*args, '--out', str(dst))
            actual = json.loads(dst.read_text())
            self.assertEqual(actual, expected)
            self.assertEqual(len(Layout(actual).branch_records), 1)
            self.assertEqual(json.loads(src.read_text()), route)
            self._run_cli(*args, '--out', str(dst), ok_codes=(1, 2))
            self.assertEqual(json.loads(dst.read_text()), actual)

    def test_retail_resource_cuts_and_materials_match_python(self):
        from ballance.core.nmo import Nmo
        from ballance.extract.elements import Levels
        from ballance.extract.resources import export_elements

        nmo, game, _ = self._require_retail_level(1)
        with tempfile.TemporaryDirectory() as td:
            native, reference = Path(td) / 'native', Path(td) / 'reference'
            reference.mkdir()
            export_elements(Levels(game, Nmo(str(nmo))), reference)
            self._run_cli('elements', '--game', str(game), '--nmo', str(nmo), '-o', str(native))
            for ext in ('obj', 'mtl'):
                names = {f.name for f in reference.glob(f'*.{ext}')}
                self.assertTrue(names)
                self.assertEqual({f.name for f in native.glob(f'*.{ext}')}, names)
                for filename in sorted(names):
                    with self.subTest(asset=filename):
                        self.assertEqual((native / filename).read_bytes(), (reference / filename).read_bytes())

    def test_bounded_solve_respects_limits_and_replays_across_backends(self):
        nmo, game, _ = self._require_retail_level(1)
        with tempfile.TemporaryDirectory() as td:
            folder = Path(td) / 'route'
            self._run_cli('new', str(folder), '--template', 'route')
            conf = ('--nmo', str(nmo), '--game', str(game), '--json')
            self._run_cli('pipeline', str(folder), *conf, ok_codes=(0, 1))
            args = ('solve', str(folder / 'build' / 'project'), '--step-frames', '20', *conf)
            no_nodes = json.loads(self._run_cli(*args, '--budget', '0', ok_codes=(1,)))
            self.assertEqual(no_nodes['nodes_expanded'], 0)
            self.assertFalse(no_nodes['finished'])
            early = json.loads(self._run_cli(*args, '--max-frames', '362', ok_codes=(1,)))
            self.assertFalse(early['finished'])
            self.assertLessEqual(early['frame'], 362)
            traces = []
            for backend in (('pool', 'fork') if os.name == 'posix' else ('pool',)):
                trace = folder / f'{backend}.csv'
                result = json.loads(self._run_cli(
                    *args, '--backend', backend, '--budget', '240', '--max-frames', '3600',
                    '--trace-csv', str(trace)))
                self.assertTrue(result['finished'] and result['replay_ok'])
                self.assertEqual(result['frame'], result['replay_frame'])
                self.assertLessEqual(result['nodes_expanded'], 240)
                traces.append(trace.read_bytes())
            self.assertTrue(traces[0])
            self.assertEqual(traces[0], traces[-1])

    def test_trace_html_includes_selected_bodies_and_signals(self):
        with tempfile.TemporaryDirectory() as td:
            run = Path(td)
            (run / 'steer.csv').write_text(
                'frame,x,y,z,up,down,left,right,object_name\n1,0,2,0,1,0,0,0,Wood\n2,1,2,0,0,0,0,1,Wood\n')
            (run / 'motion.csv').write_text(
                'frame,name,m12,m13,m14\n1,Box,1,2,3\n1,Gate,4,5,6\n1,Other,7,8,9\n')
            (run / 'result.json').write_text('{"signals":[[2,"start"]]}')
            html = run / 'timeline.html'
            self._run_cli('trace', td, '--body', 'Box', '--body', 'Gate', '--html', str(html))
            data, _ = json.JSONDecoder().raw_decode(html.read_text().split('report,tracks}=', 1)[1])
            self.assertEqual(data['tracks'], {'Box': [[1, [1, 2, 3]]], 'Gate': [[1, [4, 5, 6]]]})
            self.assertEqual(data['events'], [[2, 'start']])

    def test_native_editor_keeps_drafts_separate_and_rewinds(self):
        import copy
        import re
        from urllib.error import HTTPError
        from urllib.request import Request, urlopen

        nmo, game, _ = self._require_retail_level(1)
        with tempfile.TemporaryDirectory() as td:
            folder = Path(td) / 'route'
            self._run_cli('new', str(folder), '--template', 'route')
            src = folder / 'route.json'
            with subprocess.Popen(
                [str(BALLANCE_BIN), 'editor', str(src), str(folder / 'workspace'),
                 '--nmo', str(nmo), '--game', str(game)],
                stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
            ) as server:
                try:
                    url = server.stdout.readline().strip()
                    if not url:
                        self.fail(server.stderr.read())
                    with urlopen(url, timeout=15) as r:
                        token = re.search("token='([^']+)'", r.read().decode())[1]

                    def post(path, **params):
                        request = Request(url + path, json.dumps(params).encode(),
                                          {'Content-Type': 'application/json', 'X-Editor-Token': token})
                        with urlopen(request, timeout=30) as response:
                            return json.load(response)

                    with urlopen(url + 'state', timeout=15) as r:
                        initial = json.load(r)
                    self.assertGreater(initial['triangles'], 0)
                    route = copy.deepcopy(initial['route'])
                    route['sectors'][0][0]['road'] += 5
                    applied = post('apply', revision=initial['revision'], route=route)
                    self.assertEqual(json.loads(src.read_text()), initial['route'])
                    with self.assertRaises(HTTPError) as stale:
                        post('save', revision=initial['revision'])
                    self.assertEqual(stale.exception.code, 409)
                    stale.exception.close()
                    undo = post('edit', revision=applied['revision'], action='undo')
                    self.assertEqual(undo['route'], initial['route'])
                    rev = undo['revision']
                    play = post('local-play', action='start', revision=rev)
                    session = dict(revision=rev, session=play['session'])
                    saved = post('local-play', action='save', **session)
                    move = dict(action='step', frames=35, keys=1, **session)
                    before = post('local-play', **move)
                    restored = post('local-play', action='restore', node=saved['node'], **session)
                    self.assertEqual(restored['frame'], play['frame'])
                    after = post('local-play', **move)
                    self.assertEqual(after['position'], before['position'])
                    self.assertEqual(after['frame'], play['frame'] + 35)
                    post('close', revision=rev)
                    self.assertEqual(server.wait(timeout=5), 0)
                finally:
                    if server.poll() is None:
                        server.terminate()

    def test_checkpoint_benchmark_widths(self):
        nmo, game, level = self._require_retail_level(2)
        with tempfile.TemporaryDirectory() as temp:
            raw = self._run_cli('solve', str(level), '--game', str(game), '--nmo', str(nmo),
                                '--work', temp, '--benchmark', '--bench-workers', '1,4',
                                '--step-frames', '20', '--json')
            runs = json.loads(raw)['runs']
            self.assertEqual([r['workers'] for r in runs], [1, 4])
            for run in runs:
                self.assertEqual((run['nodes_expanded'], run['probes_run'], run['total_frames']), (24, 12, 720))
                self.assertGreater(run['frames_per_sec'], 0)

    def test_history_only_prunes_verified_snapshots(self):
        import zipfile
        from ballance.core.history import compact_history

        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            project = root / 'map'
            history = project / '.history'
            (history / 'other').mkdir(parents=True)
            (project / 'build_info.json').write_text('{}')
            for name in ('a' * 32, 'b' * 32):
                snapshot = history / name
                snapshot.mkdir()
                for f in ('build_info.json', 'route.json', 'manifest.json', 'binary data'):
                    (snapshot / f).write_bytes(bytes(range(256)))
            args = ('history', str(project), '--keep', '1', '--json')
            report = compact_history(project, keep=1)
            self.assertEqual(json.loads(self._run_cli(*args)), report)
            self._run_cli(*args, '--prune', ok_codes=(1, 2))
            self._run_cli(*args, '--prune', '--archive', str(project / 'bad.zip'), ok_codes=(1, 2))
            archive = root / 'old.zip'
            archive.write_text('keep')
            self._run_cli(*args, '--prune', '--archive', str(archive), ok_codes=(1, 2))
            self.assertEqual(archive.read_text(), 'keep')
            self.assertEqual(compact_history(project, keep=1), report)
            archive = root / 'new.zip'
            result = json.loads(self._run_cli(*args, '--prune', '--archive', str(archive)))
            self.assertEqual(result['pruned'], 1)
            self.assertEqual(result['selected'], report['selected'])
            self.assertFalse((history / report['selected'][0]).exists())
            self.assertTrue((history / 'other').exists())
            with zipfile.ZipFile(archive) as saved:
                self.assertEqual(len(saved.namelist()), 4)
                for name in saved.namelist():
                    self.assertEqual(saved.read(name), bytes(range(256)))

    def test_native_texture_round_trip(self):
        nmo, game, level = self._require_retail_level(1)
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            args = ('--game', str(game), '--nmo', str(nmo), '--json')
            exports = json.loads(self._run_cli('textures', str(level), '--export', temp, *args))
            found = [x for x in exports if x['png']]
            self.assertGreaterEqual(len(found), 2)
            changes = [arg for x in found[:2] for arg in ('--set', f'{x["name"]}={x["png"]}')]
            for item in found:
                self.assertTrue(Path(item['png']).read_bytes().startswith(b'\x89PNG'))
            dest = root / 'changed.nmo'
            result = json.loads(self._run_cli('textures', str(level), *changes, '-o', str(dest), *args))
            self.assertEqual(result['replaced'], sorted(x['name'] for x in found[:2]))
            textures = json.loads(self._run_cli('textures', str(dest), *args))
            self.assertEqual(sorted(x['name'] for x in textures if x['embedded'] and x['name'] in result['replaced']),
                             result['replaced'])
            old = dest.read_bytes()
            self._run_cli('textures', str(dest), *changes, '-o', str(dest), *args, ok_codes=(1, 2))
            self.assertEqual(dest.read_bytes(), old)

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

            def resetpoints(manifest):
                return sorted(
                    obj['name'] for obj in manifest['scenes'][0]['objects']
                    if 'PR_Resetpoints' in obj.get('groups', [])
                )

            self.assertEqual(resetpoints(py_man), ['PR_Resetpoint_01'])
            self.assertEqual(resetpoints(cpp_man), resetpoints(py_man))

    def test_native_templates_pack_with_checkpoint_members_and_camera(self):
        nmo, game, _ = self._require_retail_level(1)
        with tempfile.TemporaryDirectory() as td:
            for template in ('route', 'graph', 'room'):
                folder = Path(td) / template
                self._run_cli('new', str(folder), '--template', template, '--name', template)
                result = subprocess.run(
                    [str(BALLANCE_BIN), 'pipeline', str(folder), '--nmo', str(nmo),
                     '--game', str(game), '--json'],
                    text=True, capture_output=True, check=False,
                )
                self.assertEqual(result.returncode, 1 if template == 'room' else 0, result.stderr)
                data = json.loads((folder / 'build/pipeline_summary.json').read_text())
                self.assertIn('camera', data['stages'])
                self.assertEqual(data['status'], 'review' if template == 'room' else 'passed')
                manifest = json.loads((folder / 'build/project/manifest.json').read_text())
                resets = sorted(
                    obj['name'] for obj in manifest['scenes'][0]['objects']
                    if 'PR_Resetpoints' in obj.get('groups', [])
                )
                count = data['stages']['build']['sectors']
                self.assertEqual(resets, [f'PR_Resetpoint_{n:02}' for n in range(1, count + 1)])
                subprocess.run(
                    [str(nmo), 'validate', 'all', str(folder / 'build' / (template + '.nmo'))],
                    capture_output=True, check=True,
                )

    def test_native_edit_sector_changes_actual_membership(self):
        nmo, game, level = self._require_retail_level(1)
        with tempfile.TemporaryDirectory() as td:
            out = Path(td) / 'edited.nmo'
            opts = ('--nmo', str(nmo), '--game', str(game), '--json')
            report = json.loads(self._run_cli(
                'edit', str(level), '--sector', 'P_Box_01=4', '-o', str(out), *opts,
            ))
            self.assertTrue(report['done'])
            self.assertEqual(report['new_problems'], [])
            info = json.loads(self._run_cli('info', str(out), *opts))
            self.assertEqual([s['holds'].get('P_Box', 0) for s in info['sectors']], [2, 3, 0, 1])

    @unittest.skipUnless(os.environ.get('NMO_TEST_PHYSICS'), 'Requires native IVP checkpoints')
    def test_native_route_requires_replay_and_exports_every_frame(self):
        from ballance.runtime.control import extract_ball_trace_csv

        nmo, game, _ = self._require_retail_level(1)
        with tempfile.TemporaryDirectory() as td:
            work = Path(td)
            opts = ('--nmo', str(nmo), '--game', str(game), '--json')
            (work / 'route.ctl').write_text('bodies 2\nstep 360 0\nstep 1 0\nstep 300 0\n')
            result = json.loads(self._run_cli(
                'seek', '1', '--route', '--refine', '0', '--workers', '1', '--work', td, *opts,
                ok_codes=(1,),
            ))
            self.assertFalse(result['finished'])
            self.assertFalse(result['replay_ok'])
            self.assertEqual(result['frame'], 361)
            project = work / 'demo'
            self._run_cli('new', str(project))
            self._run_cli('pipeline', str(project), *opts)
            route = work / 'verified.json'
            trace = work / 'trace.csv'
            result = json.loads(self._run_cli(
                'solve', str(project / 'build/project'), '--workers', '1', '--tries', '4000',
                '--quick', '--route-out', str(route), '--trace-csv', str(trace), '--work', td, *opts,
            ))
            self.assertTrue(result['finished'] and result['replay_ok'])
            self.assertTrue(json.loads(route.read_text())['replay_verified'])
            expected = work / 'expected.csv'
            rows = extract_ball_trace_csv(work / 'verified-physics.csv', expected, min_frame=276)
            self.assertEqual(rows, result['trace_rows'])
            self.assertGreater(rows, len(result['commands']))
            self.assertEqual(trace.read_bytes(), expected.read_bytes())

    @unittest.skipUnless(os.environ.get('NMO_TEST_PHYSICS'), 'Requires native IVP checkpoints')
    def test_pool_search_reclaims_branches_and_obeys_budget(self):
        nmo, game, _ = self._require_retail_level(2)
        with tempfile.TemporaryDirectory() as td:
            report = Path(td) / 'pool.json'
            args = ('verify-pool-search', '--level', '2', '--sector', '1', '--workers', '1', '4', '8',
                    '--game', str(game), '--nmo', str(nmo), '-o', str(report), '--tries')
            self._run_cli(*args, '1', ok_codes=(1,))
            self.assertFalse(json.loads(report.read_text())['passed'])
            self._run_cli(*args, '3500')
            data = json.loads(report.read_text())
            self.assertTrue(data['passed'])
            self.assertEqual(set(data['workers']), {'1', '4', '8'})
            runs = list(data['workers'].values())
            self.assertEqual(len({r['replay_digest'] for r in runs}), 1)
            for run in runs:
                self.assertEqual(run['replay_frame'], run['frame'])
                self.assertGreater(run['rounds'], 3)
                self.assertGreater(run['candidates'], run['rounds'])
                if run['workers'] > 1:
                    self.assertGreater(run['migrations_requested'], 0)
                    self.assertEqual(run['after']['handles'], 0)
                    self.assertEqual(run['after']['cache_bytes'], 0)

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
