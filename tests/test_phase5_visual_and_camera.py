"""Phase 5 verification tests: headless shadow differential regression, 4-way camera
occlusion analysis, and automated preview workflow.

Offline tests cover:
  - Declarative camera & shadow_regression specs grounded in retail Camera.nmo / Balls.nmo.
  - Independent 4-direction (+X/+Z/-X/-Z) overhead camera occlusion, rotational symmetry,
    4-way blind-spot failure, invisible-object ignoring, and zero false floor self-occlusion.
  - Exact Virtools horizontal-FOV perspective projection (`project_world_point`).
  - Positive-control shadow differential evaluator (active pass, bleed fail, shadow-off fail).
  - Automated preview bundle (`panorama.png`, `overview.png`, `iso_4way.png`, manifest) & CLI.

Live headless tests (when NMO_TEST_CLI, BALLANCE_GAME_DIR, BALLANCE_ELEMENTS_DIR are set):
  - M5.1: Old dipping/merged double-deck maps FAIL with `shadow_bleed_detected` (> threshold),
    fixed isolated double-deck map PASSES (active shadow > min, upper bleed < max),
    and disabling the shadow system MUST FAIL with `shadow_system_inactive`.
  - M5.2: Live 4-way camera occlusion on packed `.nmo` levels (clean & single-direction blocker).
  - M5.3: Live automated preview CLI with `--iso-4way --camera-overlay --headless-frames 400`.
"""

from __future__ import annotations

from contextlib import redirect_stdout
import io
import json
import math
import os
from pathlib import Path
import shutil
import sys
import tempfile
import unittest

import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ballance import cli
from ballance.core.nmo import Nmo
from ballance.core.obj import Triangle
from ballance.game.catalog import CAMERA_DIRECTIONS, CAMERA_RULES, SHADOW_REGRESSION_RULES
from ballance.route import build as route_build
from ballance.verify.camera_occlusion import (
    CAMERA_DIRECTION_ORDER,
    CameraSample,
    analyze_camera_occlusion,
)
from ballance.verify.gates import VERIFICATION_GATES
from ballance.verify.shadow_render import (
    compare_shadow_regression,
    evaluate_shadow_differential,
    project_world_point,
    verify_shadow_render,
)
from ballance.view.scene import SceneObject

REPO_ROOT = Path(__file__).resolve().parents[3]
NMO_BIN = os.environ.get('NMO_TEST_CLI') or os.environ.get('NMO')
GAME_DIR = os.environ.get('BALLANCE_GAME_DIR') or os.environ.get('BALLANCE')
ELEMENTS_DIR = os.environ.get('BALLANCE_ELEMENTS_DIR')


def _live_ready() -> bool:
    return bool(
        NMO_BIN
        and Path(NMO_BIN).is_file()
        and GAME_DIR
        and (Path(GAME_DIR) / '3D Entities' / 'Gameplay.nmo').is_file()
        and ELEMENTS_DIR
        and (Path(ELEMENTS_DIR) / 'resource_index.json').is_file()
    )


def _box_triangles(
    x0: float,
    x1: float,
    y0: float,
    y1: float,
    z0: float,
    z1: float,
    material: str = 'Floor_Top_Flat',
) -> list[Triangle]:
    v = [
        (x0, y0, z0),
        (x1, y0, z0),
        (x1, y1, z0),
        (x0, y1, z0),
        (x0, y0, z1),
        (x1, y0, z1),
        (x1, y1, z1),
        (x0, y1, z1),
    ]
    quads = [
        (3, 2, 6, 7),  # +Y top
        (0, 4, 5, 1),  # -Y bottom
        (0, 1, 2, 3),  # -Z
        (4, 7, 6, 5),  # +Z
        (0, 3, 7, 4),  # -X
        (1, 5, 6, 2),  # +X
    ]
    tris: list[Triangle] = []
    for a, b, c, d in quads:
        tris.append(Triangle(material, [v[a], v[b], v[c]], None, None))
        tris.append(Triangle(material, [v[a], v[c], v[d]], None, None))
    return tris


def _write_box_obj(path: Path, boxes: list[tuple[float, float, float, float, float, float]]) -> None:
    verts: list[tuple[float, float, float]] = []
    faces: list[tuple[int, int, int]] = []
    for x0, x1, y0, y1, z0, z1 in boxes:
        base = len(verts) + 1
        verts.extend(
            [
                (x0, y0, z0),
                (x1, y0, z0),
                (x1, y1, z0),
                (x0, y1, z0),
                (x0, y0, z1),
                (x1, y0, z1),
                (x1, y1, z1),
                (x0, y1, z1),
            ]
        )
        for a, b, c, d in (
            (base + 3, base + 2, base + 6, base + 7),
            (base + 0, base + 4, base + 5, base + 1),
            (base + 0, base + 1, base + 2, base + 3),
            (base + 4, base + 7, base + 6, base + 5),
            (base + 0, base + 3, base + 7, base + 4),
            (base + 1, base + 5, base + 6, base + 2),
        ):
            faces.append((a, b, c))
            faces.append((a, c, d))
    lines = ['mtllib A01_Floor_01.mtl', 'usemtl Floor_Top_Flat']
    for x, y, z in verts:
        lines.append(f'v {x} {y} {z}')
    lines.append('vt 0 0')
    lines.append('vn 0 1 0')
    for a, b, c in faces:
        lines.append(f'f {a}/1/1 {b}/1/1 {c}/1/1')
    path.write_text('\n'.join(lines) + '\n', encoding='utf-8')


class Phase5UnitTests(unittest.TestCase):
    def test_camera_and_shadow_specs_and_gate_registration(self) -> None:
        self.assertEqual(CAMERA_DIRECTION_ORDER, ('+X', '+Z', '-X', '-Z'))
        self.assertEqual(CAMERA_DIRECTIONS['+X'], (22.0, 35.0, 0.0))
        self.assertEqual(CAMERA_DIRECTIONS['+Z'], (0.0, 35.0, 22.0))
        self.assertEqual(CAMERA_DIRECTIONS['-X'], (-22.0, 35.0, 0.0))
        self.assertEqual(CAMERA_DIRECTIONS['-Z'], (0.0, 35.0, -22.0))
        self.assertAlmostEqual(float(CAMERA_RULES['fov_deg']), 58.0, places=3)  # type: ignore[arg-type]
        self.assertAlmostEqual(float(SHADOW_REGRESSION_RULES['shadow_max_height']), 20.0, places=3)  # type: ignore[arg-type]
        self.assertIn('camera_occlusion', VERIFICATION_GATES)

        buf = io.StringIO()
        with redirect_stdout(buf):
            rc = cli.main(['catalog', 'camera', '--json'])
        self.assertEqual(rc, 0)
        cat = json.loads(buf.getvalue())
        self.assertEqual(set(cat['camera']['directions'].keys()), {'+X', '+Z', '-X', '-Z'})

    def test_four_way_camera_occlusion_independent_directions_and_blind_spot(self) -> None:
        floor = SceneObject(
            name='A01_Floor_01',
            groups=['Phys_Floors', 'Shadow'],
            triangles=_box_triangles(-20.0, 20.0, -1.0, 0.0, -20.0, 20.0),
            at=(0.0, 0.0, 0.0),
            visible=True,
        )
        probe = [CameraSample((0.0, 0.0, 0.0), 'origin')]

        # 1. Clear open floor -> ZERO occlusion in all 4 directions (no false floor self-hit).
        clear_rep = analyze_camera_occlusion([floor], sample_points=probe)
        self.assertEqual(clear_rep['status'], 'passed')
        self.assertEqual(clear_rep['occluded_samples'], 0)
        self.assertEqual(clear_rep['blind_spots'], 0)
        for d in CAMERA_DIRECTION_ORDER:
            self.assertEqual(clear_rep['per_direction'][d]['occluded_samples'], 0)
            self.assertEqual(clear_rep['per_direction'][d]['clear_ratio'], 1.0)

        # 2. Place a single-direction pillar halfway along each of the 4 camera rays independently.
        for target_dir, (ox, oy, oz) in CAMERA_DIRECTIONS.items():
            # Midpoint along sightline from ball center (0, 1, 0) to eye (ox, 1 + oy, oz).
            mx, my, mz = ox * 0.5, 1.0 + oy * 0.5, oz * 0.5
            blocker = SceneObject(
                name=f'Blocker_{target_dir}',
                groups=['Sector_01'],
                triangles=_box_triangles(mx - 3.0, mx + 3.0, my - 2.0, my + 2.0, mz - 3.0, mz + 3.0),
                at=(mx, my, mz),
                visible=True,
            )
            rep = analyze_camera_occlusion([floor, blocker], sample_points=probe)
            self.assertEqual(rep['status'], 'review', f'dir={target_dir}')
            self.assertEqual(rep['blind_spots'], 0, f'dir={target_dir}')
            self.assertEqual(rep['occluded_samples'], 1, f'dir={target_dir}')
            finding = rep['findings'][0]
            self.assertEqual(finding['occluded_directions'], [target_dir])
            self.assertEqual(
                set(finding['clear_directions']),
                set(CAMERA_DIRECTION_ORDER) - {target_dir},
            )
            self.assertEqual(finding['details'][target_dir]['primary_occluder'], f'Blocker_{target_dir}')
            for other_dir in CAMERA_DIRECTION_ORDER:
                expected = 1 if other_dir == target_dir else 0
                self.assertEqual(rep['per_direction'][other_dir]['occluded_samples'], expected)

            # Strict mode turns single-direction occlusion into failure.
            strict_rep = analyze_camera_occlusion([floor, blocker], sample_points=probe, strict=True)
            self.assertEqual(strict_rep['status'], 'failed')

            # Invisible blocker on the exact same sightline MUST be ignored.
            hidden_blocker = SceneObject(
                name='A01_Stopper_01',
                groups=['Phys_FloorStopper'],
                triangles=blocker.triangles,
                at=(mx, my, mz),
                visible=False,
            )
            hidden_rep = analyze_camera_occlusion([floor, hidden_blocker], sample_points=probe)
            self.assertEqual(hidden_rep['status'], 'passed')
            self.assertEqual(hidden_rep['occluded_samples'], 0)

        # 3. Full overhead canopy directly above the ball -> ALL 4 directions blocked -> blind_spot FAIL.
        canopy = SceneObject(
            name='A01_LowRoof_01',
            groups=['Phys_Floors'],
            triangles=_box_triangles(-12.0, 12.0, 6.0, 7.0, -12.0, 12.0),
            at=(0.0, 6.5, 0.0),
            visible=True,
        )
        blind_rep = analyze_camera_occlusion([floor, canopy], sample_points=probe)
        self.assertEqual(blind_rep['status'], 'failed')
        self.assertEqual(blind_rep['blind_spots'], 1)
        self.assertEqual(blind_rep['findings'][0]['kind'], 'blind_spot')
        self.assertEqual(blind_rep['findings'][0]['severity'], 'error')
        self.assertEqual(blind_rep['findings'][0]['occluded_directions'], list(CAMERA_DIRECTION_ORDER))
        self.assertEqual(blind_rep['findings'][0]['clear_directions'], [])

    def test_virtools_camera_projection_matches_engine_axes(self) -> None:
        # Camera at (+22, +35, 0) looking directly at (0, 0, 0).
        eye = np.array([22.0, 35.0, 0.0])
        fwd = -eye / np.linalg.norm(eye)
        world_up = np.array([0.0, 1.0, 0.0])
        right = np.cross(world_up, fwd)
        right /= np.linalg.norm(right)
        up = np.cross(fwd, right)
        cam_mat = [
            float(right[0]), float(right[1]), float(right[2]), 0.0,
            float(up[0]), float(up[1]), float(up[2]), 0.0,
            float(fwd[0]), float(fwd[1]), float(fwd[2]), 0.0,
            float(eye[0]), float(eye[1]), float(eye[2]), 1.0,
        ]
        center = project_world_point((0.0, 0.0, 0.0), cam_mat, 640, 480)
        self.assertIsNotNone(center)
        assert center is not None
        self.assertAlmostEqual(center[0], 320.0, places=2)
        self.assertAlmostEqual(center[1], 240.0, places=2)
        self.assertAlmostEqual(center[2], math.sqrt(22.0**2 + 35.0**2), places=2)

        upper = project_world_point((0.0, 6.0, 0.0), cam_mat, 640, 480)
        self.assertIsNotNone(upper)
        assert upper is not None
        self.assertLess(upper[1], 240.0)

        behind = project_world_point((40.0, 60.0, 0.0), cam_mat, 640, 480)
        self.assertIsNone(behind)

    def test_shadow_differential_evaluator_enforces_three_controls(self) -> None:
        h, w = 120, 160
        base = np.full((h, w, 3), 180.0, dtype=np.float32)
        lower_mask = np.zeros((h, w), dtype=bool)
        lower_mask[70:100, 65:95] = True  # 900 px
        upper_mask = np.zeros((h, w), dtype=bool)
        upper_mask[20:50, 65:95] = True  # 900 px

        # 1. Clean fixed render: strong shadow in lower ROI, zero diff in upper ROI -> PASS
        clean = base.copy()
        clean[78:92, 72:88] -= 65.0  # 224 px darkened by 65
        res_clean = evaluate_shadow_differential(clean, base, lower_mask, upper_mask)
        self.assertEqual(res_clean['status'], 'passed')
        self.assertTrue(res_clean['active_shadow_ok'])
        self.assertFalse(res_clean['bleed_detected'])

        # 2. Old/broken render: shadow in lower ROI PLUS bleed in upper ROI -> FAIL shadow_bleed_detected
        bleed = clean.copy()
        bleed[28:42, 72:88] -= 70.0
        res_bleed = evaluate_shadow_differential(bleed, base, lower_mask, upper_mask)
        self.assertEqual(res_bleed['status'], 'failed')
        self.assertIn('shadow_bleed_detected', res_bleed['codes'])

        # 3. Disabled shadow system: zero diff anywhere -> FAIL shadow_system_inactive
        res_off = evaluate_shadow_differential(base.copy(), base, lower_mask, upper_mask)
        self.assertEqual(res_off['status'], 'failed')
        self.assertIn('shadow_system_inactive', res_off['codes'])

    def test_automated_preview_bundle_and_cli_camera_and_preview(self) -> None:
        route = {
            'schema_version': 1,
            'name': 'PreviewUnit',
            'start': {'x': 0.0, 'z': 0.0, 'heading': '+x'},
            'sectors': [[{'road': 20}], [{'road': 15}]],
        }
        with tempfile.TemporaryDirectory(prefix='phase5-preview-') as td:
            root = Path(td)
            proj = root / 'proj'
            rc = route_build.build(route, proj, None, 'PreviewUnit')
            self.assertEqual(rc, 0)

            cam_buf = io.StringIO()
            with redirect_stdout(cam_buf):
                rc_cam = cli.main(['camera', str(proj), '--json'])
            self.assertEqual(rc_cam, 0)
            cam_out = json.loads(cam_buf.getvalue())
            self.assertEqual(cam_out['status'], 'passed')
            self.assertGreater(cam_out['samples_tested'], 0)

            out_dir = root / 'previews'
            pre_buf = io.StringIO()
            with redirect_stdout(pre_buf):
                rc_pre = cli.main(
                    ['preview', str(proj), '-o', str(out_dir), '--iso-4way', '--camera-overlay', '--json']
                )
            self.assertEqual(rc_pre, 0)
            manifest = json.loads(pre_buf.getvalue())
            self.assertIn('panorama', manifest['files'])
            self.assertIn('overview', manifest['files'])
            self.assertIn('iso_4way', manifest['files'])
            self.assertTrue((out_dir / 'preview_manifest.json').is_file())
            for key in ('panorama', 'overview', 'iso_4way'):
                png_path = Path(manifest['files'][key])
                self.assertTrue(png_path.is_file(), key)
                with Image.open(png_path) as img:
                    self.assertGreater(img.width, 64)
                    self.assertGreater(img.height, 64)
                    self.assertGreater(float(np.asarray(img).std()), 1.0)


@unittest.skipUnless(
    _live_ready(),
    'Set NMO_TEST_CLI, BALLANCE_GAME_DIR, and BALLANCE_ELEMENTS_DIR for live Phase 5 headless tests',
)
class Phase5LiveHeadlessTests(unittest.TestCase):
    def _build_double_deck_variants(self, root: Path, nmo: Nmo) -> tuple[Path, Path, Path]:
        """Build 3 real packed `.nmo` levels over the same spawn (-12.39, 0, 0):
        1. `old_dip_nmo`: upper deck `Shadow` mesh dips to y=-1.0 (`shadow_aabb_bleed`).
        2. `old_merged_nmo`: lower floor + upper deck merged into one `Shadow` mesh (`shadow_vertical_overlap`).
        3. `new_fixed_nmo`: upper deck isolated in its own `Shadow` mesh (`fmin.y=5.5 > ball wmax.y`).
        """
        assert ELEMENTS_DIR is not None
        route = {
            'schema_version': 1,
            'name': 'Phase5Shadow',
            'start': {'x': -12.39, 'z': 0.0, 'heading': '+x'},
            'sectors': [[{'road': 20}]],
        }
        base_proj = root / 'base_proj'
        self.assertEqual(route_build.build(route, base_proj, Path(ELEMENTS_DIR), 'Phase5Shadow'), 0)

        def _pack_with_upper(
            tag: str,
            upper_boxes: list[tuple[float, float, float, float, float, float]],
            *,
            merge_into_floor: bool = False,
        ) -> Path:
            pdir = root / f'proj_{tag}'
            shutil.copytree(base_proj, pdir)
            mf = json.loads((pdir / 'manifest.json').read_text(encoding='utf-8'))
            if merge_into_floor:
                # Append upper deck geometry directly into the primary Shadow floor mesh (intra-mesh overlap).
                floor_entry = next(
                    obj
                    for obj in mf['scenes'][0]['objects']
                    if 'Shadow' in (obj.get('groups') or [])
                    and isinstance(obj.get('mesh'), dict)
                    and obj['mesh'].get('obj')
                )
                floor_obj = pdir / str(floor_entry['mesh']['obj'])
                orig_text = floor_obj.read_text(encoding='utf-8')
                v_count = sum(1 for ln in orig_text.splitlines() if ln.startswith('v '))
                vt_count = sum(1 for ln in orig_text.splitlines() if ln.startswith('vt '))
                vn_count = sum(1 for ln in orig_text.splitlines() if ln.startswith('vn '))
                vt_idx = vt_count + 1
                vn_idx = vn_count + 1
                extra_lines: list[str] = [
                    '\n# Merged upper deck (unfixed intra-mesh overlap)',
                    'vt 0 0',
                    'vn 0 1 0',
                ]
                for x0, x1, y0, y1, z0, z1 in upper_boxes:
                    b = v_count + 1
                    pts = [
                        (x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
                        (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1),
                    ]
                    for x, y, z in pts:
                        extra_lines.append(f'v {x} {y} {z}')
                    v_count += 8
                    for a, b_, c, d in (
                        (b + 3, b + 2, b + 6, b + 7),
                        (b + 0, b + 4, b + 5, b + 1),
                        (b + 0, b + 1, b + 2, b + 3),
                        (b + 4, b + 7, b + 6, b + 5),
                        (b + 0, b + 3, b + 7, b + 4),
                        (b + 1, b + 5, b + 6, b + 2),
                    ):
                        extra_lines.append(f'f {a}/{vt_idx}/{vn_idx} {b_}/{vt_idx}/{vn_idx} {c}/{vt_idx}/{vn_idx}')
                        extra_lines.append(f'f {a}/{vt_idx}/{vn_idx} {c}/{vt_idx}/{vn_idx} {d}/{vt_idx}/{vn_idx}')
                floor_obj.write_text(orig_text + '\n'.join(extra_lines) + '\n', encoding='utf-8')
            else:
                _write_box_obj(pdir / 'UpperDeck.obj', upper_boxes)
                mf['scenes'][0]['objects'].append(
                    {
                        'name': 'A01_UpperDeck_01',
                        'class': 'CK3dObject',
                        'mesh': {'obj': 'UpperDeck.obj'},
                        'visible': True,
                        'groups': ['Shadow', 'Sector_01'],
                        'transform': {
                            'position': [0.0, 0.0, 0.0],
                            'rotation_euler_deg': [0.0, 0.0, 0.0],
                            'scale': [1.0, 1.0, 1.0],
                        },
                    }
                )
            (pdir / 'manifest.json').write_text(json.dumps(mf), encoding='utf-8')
            out_nmo = root / f'{tag}.nmo'
            nmo.run('patch', 'apply', '--project', str(pdir / 'manifest.json'), '-o', str(out_nmo))
            return out_nmo

        old_dip = _pack_with_upper(
            'old_dip', [(-16.0, -9.0, 5.5, 6.0, -4.0, 4.0), (-20.0, -19.0, -1.0, 6.0, -4.0, -3.0)]
        )
        old_merged = _pack_with_upper(
            'old_merged', [(-16.0, -9.0, 5.5, 6.0, -4.0, 4.0)], merge_into_floor=True
        )
        new_fixed = _pack_with_upper('new_fixed', [(-16.0, -9.0, 5.5, 6.0, -4.0, 4.0)])
        return old_dip, old_merged, new_fixed

    def test_m51_live_positive_control_shadow_differential_regression(self) -> None:
        assert NMO_BIN is not None and GAME_DIR is not None
        os.environ.setdefault('NMO_DATA_DIR', str(REPO_ROOT / 'data'))
        nmo = Nmo(NMO_BIN)
        game = Path(GAME_DIR)

        with tempfile.TemporaryDirectory(prefix='phase5-shadow-live-') as td:
            root = Path(td)
            old_dip, old_merged, new_fixed = self._build_double_deck_variants(root, nmo)
            diff_dir = root / 'diffs'

            # 1. 3-way regression: old dipping (> threshold FAIL), new split (< threshold PASS),
            #    shadow system disabled (FAIL shadow_system_inactive)!
            reg = compare_shadow_regression(old_dip, new_fixed, nmo, game, diff_dir=diff_dir)
            self.assertEqual(reg['status'], 'passed', json.dumps(reg, indent=2))
            self.assertTrue(reg['old_bleed_caught'])
            self.assertTrue(reg['new_clean_passed'])
            self.assertTrue(reg['shadow_off_caught'])
            self.assertGreater(reg['old']['upper_bleed']['changed_pixels'], 100)
            self.assertEqual(reg['new']['upper_bleed']['changed_pixels'], 0)
            self.assertGreater(reg['new']['active_shadow']['changed_pixels'], 100)
            self.assertEqual(reg['shadow_disabled']['active_shadow']['changed_pixels'], 0)
            self.assertTrue((diff_dir / 'shadow_old_diff.png').is_file())
            self.assertTrue((diff_dir / 'shadow_new_diff.png').is_file())
            self.assertTrue((diff_dir / 'shadow_disabled_diff.png').is_file())

            # 2. Intra-mesh merged double-deck (`shadow_vertical_overlap`) also caught (> threshold FAIL)!
            merged_res = verify_shadow_render(old_merged, nmo, game)
            self.assertEqual(merged_res['status'], 'failed', json.dumps(merged_res, indent=2))
            self.assertIn('shadow_bleed_detected', merged_res['codes'])
            self.assertGreater(merged_res['upper_bleed']['changed_pixels'], 100)

    def test_m52_and_m53_live_camera_occlusion_and_headless_preview_cli(self) -> None:
        assert NMO_BIN is not None and GAME_DIR is not None and ELEMENTS_DIR is not None
        os.environ.setdefault('NMO_DATA_DIR', str(REPO_ROOT / 'data'))
        nmo = Nmo(NMO_BIN)

        with tempfile.TemporaryDirectory(prefix='phase5-live-preview-') as td:
            root = Path(td)
            _old_dip, _old_merged, new_fixed = self._build_double_deck_variants(root, nmo)

            # M5.2: Live packed `.nmo` with an overhang directly above spawn (-12.39, 0, 0)
            # MUST detect occlusion on the packed `.nmo` via in-process NativeMeshView!
            cam_buf = io.StringIO()
            with redirect_stdout(cam_buf):
                rc_cam = cli.main(['camera', str(new_fixed), '--nmo', NMO_BIN, '--json'])
            cam_out = json.loads(cam_buf.getvalue())
            self.assertIn(rc_cam, (0, 1))
            self.assertGreater(cam_out['samples_tested'], 0)
            self.assertGreater(cam_out['occluded_samples'], 0)

            # M5.3: Full preview bundle including textured panorama, annotated overview,
            # 4-way isometric sheet, camera occlusion overlay, AND live headless screenshot!
            out_dir = root / 'preview_out'
            pre_buf = io.StringIO()
            with redirect_stdout(pre_buf):
                rc_pre = cli.main(
                    [
                        'preview',
                        str(new_fixed),
                        '-o',
                        str(out_dir),
                        '--game',
                        GAME_DIR,
                        '--nmo',
                        NMO_BIN,
                        '--iso-4way',
                        '--camera-overlay',
                        '--headless-frames',
                        '400',
                        '--json',
                    ]
                )
            self.assertEqual(rc_pre, 0)
            manifest = json.loads(pre_buf.getvalue())
            self.assertTrue(manifest['textured'])
            self.assertIn('camera_occlusion', manifest)
            self.assertIn('headless_f400', manifest['files'])
            shot_path = Path(manifest['files']['headless_f400'])
            self.assertTrue(shot_path.is_file())
            self.assertTrue(Path(str(shot_path) + '.evidence.json').is_file())
            with Image.open(shot_path) as img:
                self.assertEqual(img.size, (640, 480))
                self.assertGreater(float(np.asarray(img).std()), 10.0)


if __name__ == '__main__':
    unittest.main()
