"""Architecture boundary, layering, and edge-case regression guards for ballance."""

from __future__ import annotations

import ast
import collections
import math
import unittest
from pathlib import Path

from ballance.core import project
from ballance.game import death_zone_timing as game_timing
from ballance.rooms import slice as rooms_slice
from ballance.route import editing, freeform, layout, pieces, placement, room_slice, vertical
from ballance.verify import death_zone_timing as verify_timing

PKG_ROOT = Path(__file__).resolve().parents[1] / 'ballance'


def _scan_package_imports():
    """Return (pkg_edges, mod_edges, private_imports, unused_imports)."""
    pkg_edges: dict[str, set[tuple[str, str, str]]] = collections.defaultdict(set)
    mod_edges: dict[str, set[str]] = collections.defaultdict(set)
    private_imports: list[tuple[str, int, str, str]] = []
    unused_imports: list[tuple[str, int, str]] = []

    for path in sorted(PKG_ROOT.rglob('*.py')):
        rel = path.relative_to(PKG_ROOT)
        src_pkg = rel.parts[0] if len(rel.parts) > 1 else '__root__'
        src_mod = '.'.join(rel.with_suffix('').parts)
        if src_mod.endswith('.__init__'):
            src_mod = src_mod[:-9] or '__root__'
        tree = ast.parse(path.read_text(encoding='utf-8'), filename=str(path))

        used_names: set[str] = set()
        exported_all: set[str] = set()
        for stmt in tree.body:
            if isinstance(stmt, ast.Assign):
                for tgt in stmt.targets:
                    if isinstance(tgt, ast.Name) and tgt.id == '__all__' and isinstance(
                        stmt.value, (ast.List, ast.Tuple)
                    ):
                        for elt in stmt.value.elts:
                            if isinstance(elt, ast.Constant) and isinstance(elt.value, str):
                                exported_all.add(elt.value)

        class _Collector(ast.NodeVisitor):
            def visit_Name(self, node: ast.Name) -> None:
                used_names.add(node.id)

            def visit_Constant(self, node: ast.Constant) -> None:
                if isinstance(node.value, str):
                    for tok in (
                        node.value.replace('|', ' ')
                        .replace('[', ' ')
                        .replace(']', ' ')
                        .replace(',', ' ')
                        .split()
                    ):
                        used_names.add(tok)

        _Collector().visit(tree)

        if path.name != '__init__.py':
            for node in tree.body:
                if isinstance(node, ast.Import):
                    for alias in node.names:
                        bound = alias.asname or alias.name.split('.')[0]
                        if bound not in used_names and bound not in exported_all:
                            unused_imports.append((str(rel), node.lineno, bound))
                elif isinstance(node, ast.ImportFrom) and node.module != '__future__':
                    for alias in node.names:
                        if alias.name == '*':
                            continue
                        bound = alias.asname or alias.name
                        if bound not in used_names and bound not in exported_all:
                            unused_imports.append((str(rel), node.lineno, bound))

        for node in ast.walk(tree):
            if isinstance(node, ast.ImportFrom):
                mod = node.module or ''
                level = node.level
                if level > 0:
                    base_parts = list(rel.parts[:-1])
                    up = level - 1
                    if up > len(base_parts):
                        continue
                    target_parts = base_parts[: len(base_parts) - up] + (
                        [p for p in mod.split('.') if p] if mod else []
                    )
                    if not target_parts:
                        continue
                    dst_pkg = target_parts[0]
                    dst_mod = '.'.join(target_parts)
                elif mod.startswith('ballance.'):
                    target_parts = mod.split('.')[1:]
                    dst_pkg = target_parts[0]
                    dst_mod = '.'.join(target_parts)
                else:
                    continue

                if dst_pkg != src_pkg:
                    pkg_edges[src_pkg].add((src_mod, dst_pkg, dst_mod))
                if dst_mod != src_mod:
                    mod_edges[src_mod].add(dst_mod)
                for alias in node.names:
                    if alias.name.startswith('_') and not (
                        alias.name.startswith('__') and alias.name.endswith('__')
                    ):
                        private_imports.append((src_mod, node.lineno, dst_mod, alias.name))

    return pkg_edges, mod_edges, private_imports, unused_imports


def _find_sccs(edges: dict[str, set[str]]) -> list[list[str]]:
    index = 0
    indices: dict[str, int] = {}
    lowlink: dict[str, int] = {}
    stack: list[str] = []
    on_stack: set[str] = set()
    sccs: list[list[str]] = []
    nodes = sorted(set(edges.keys()) | {d for ds in edges.values() for d in ds})

    def strongconnect(v: str) -> None:
        nonlocal index
        indices[v] = lowlink[v] = index
        index += 1
        stack.append(v)
        on_stack.add(v)
        for w in sorted(edges.get(v, ())):
            if w not in indices:
                strongconnect(w)
                lowlink[v] = min(lowlink[v], lowlink[w])
            elif w in on_stack:
                lowlink[v] = min(lowlink[v], indices[w])
        if lowlink[v] == indices[v]:
            scc: list[str] = []
            while True:
                w = stack.pop()
                on_stack.remove(w)
                scc.append(w)
                if w == v:
                    break
            if len(scc) > 1:
                sccs.append(sorted(scc))

    for n in nodes:
        if n not in indices:
            strongconnect(n)
    return sccs


class ArchitectureBoundaryTests(unittest.TestCase):
    def test_zero_cross_module_private_imports(self) -> None:
        _, _, private_imports, _ = _scan_package_imports()
        self.assertEqual(
            private_imports,
            [],
            f'Cross-module private imports must be promoted to public APIs: {private_imports}',
        )

    def test_zero_unused_top_level_imports(self) -> None:
        _, _, _, unused_imports = _scan_package_imports()
        self.assertEqual(
            unused_imports,
            [],
            f'Unused top-level imports found: {unused_imports}',
        )

    def test_strict_layer_dependencies(self) -> None:
        pkg_edges, _, _, _ = _scan_package_imports()

        # Allowed package-level dependencies (downward only).
        allowed_pkg_deps = {
            'core': set(),
            'game': {'core'},
            'kit': {'core'},
            'extract': {'core', 'game'},
            'view': {'core', 'game'},
            'route': {'core', 'game', 'kit'},
            'rooms': {'core', 'game', 'kit', 'route'},
            'plan': {'core', 'game', 'kit', 'route'},
            'verify': {'core', 'game', 'kit', 'extract', 'view', 'route', 'rooms', 'plan', 'autoplay'},
            'autoplay': {'core', 'game', 'kit', 'extract', 'view', 'route', 'verify'},
        }
        # Only two intentional post-build validation hooks are exempted.
        exempt_edges = {
            ('core.project', 'extract', 'extract.check'),
            ('route.build', 'view', 'view.scene'),
            ('route.build', 'verify', 'verify.scenery'),
        }

        violations: list[tuple[str, str, str]] = []
        for src_pkg, edges in sorted(pkg_edges.items()):
            if src_pkg == '__root__':
                continue
            allowed = allowed_pkg_deps[src_pkg]
            for src_mod, dst_pkg, dst_mod in sorted(edges):
                if dst_pkg in allowed:
                    continue
                if (src_mod, dst_pkg, dst_mod) in exempt_edges:
                    continue
                violations.append((src_mod, dst_pkg, dst_mod))

        self.assertEqual(
            violations,
            [],
            f'Upward or forbidden cross-package imports detected: {violations}',
        )

    def test_acyclic_core_game_kit_plan_rooms_and_cleaned_route_modules(self) -> None:
        _, mod_edges, _, _ = _scan_package_imports()
        sccs = _find_sccs(mod_edges)
        forbidden_in_cycles = {
            'core.',
            'game.',
            'kit.',
            'rooms.',
            'plan.',
            'route.falls',
            'route.layered_falls',
            'route.editing',
            'route.templates',
            'route.shadow_split',
            'route.room_slice',
            'route.witness',
            'route.vertical',
        }
        bad_sccs = [
            scc
            for scc in sccs
            if any(
                m == prefix or (prefix.endswith('.') and m.startswith(prefix))
                for m in scc
                for prefix in forbidden_in_cycles
            )
        ]
        self.assertEqual(
            bad_sccs,
            [],
            f'Unexpected cyclic module group(s) detected: {bad_sccs}',
        )


class BoundaryFixRegressionTests(unittest.TestCase):
    def test_piece_kind_tables_are_in_sync_across_compiler(self) -> None:
        all_piece_keys = set(pieces.PIECES) | set(freeform.KINDS) | set(vertical.KINDS) | {'room'}
        self.assertEqual(set(editing.EDIT_FIELDS), all_piece_keys)
        self.assertEqual(
            set(placement.ARBITRARY_HEADING_KINDS),
            set(freeform.KINDS) - {'beam_path'},
        )

    def test_piece_kind_is_independent_of_dict_key_order(self) -> None:
        self.assertEqual(layout._piece_kind({'width': 'wide', 'road': 20}), 'road')
        self.assertEqual(layout._piece_kind({'drop': 5, 'rail': 25}), 'rail')
        self.assertEqual(layout._piece_kind({'turn': 'left', 'trough': 20}), 'trough')
        self.assertEqual(layout._piece_kind({'turn': 'right', 'log': 20}), 'log')
        self.assertEqual(layout._piece_kind({'count': 2, 'module': 'P_Modul_01'}), 'P_Modul_01')

    def test_log_and_trough_with_turn_option_do_not_trigger_multi_kind_error(self) -> None:
        route = {
            'schema_version': 1,
            'start': {'x': 0, 'z': 0, 'heading': '+x'},
            'sectors': [
                [
                    {'road': 20},
                    {'rail': 15},
                    {'fall': 10},
                    {'log': 100},
                    {'log': 100, 'turn': 'left', 'drop': 10},
                    {'fall': 10},
                    {'area': [15, 15], 'exit': 'straight'},
                    {'road': 20},
                ]
            ],
        }
        lay = layout.Layout(route)
        log_parts = [p for p in lay.parts if p.what == 'log']
        self.assertEqual(len(log_parts), 2)
        self.assertEqual(editing.piece_kind({'trough': 100, 'turn': 'left'}), 'trough')

    def test_freeform_placement_heading_contract(self) -> None:
        diag = math.sqrt(0.5)
        route_floor = {
            'schema_version': 1,
            'start': {'x': 0, 'z': 0, 'heading': '+x'},
            'placements': {
                'route/id/fp1': {'position': [60.0, 0.0, 0.0], 'heading': [diag, diag]},
            },
            'sectors': [
                [
                    {'id': 'r0', 'road': 20},
                    {
                        'id': 'fp1',
                        'floor_path': {
                            'segments': [
                                {'line': [15.0, 0.0, 0.0]},
                                {'arc': {'radius': 15.0, 'angle': 45.0}},
                            ]
                        },
                    },
                ]
            ],
        }
        lay = layout.Layout(route_floor)
        self.assertIn('route/id/fp1', lay.entry_poses)
        self.assertAlmostEqual(lay.entry_poses['route/id/fp1']['heading'][0], diag, places=6)

        route_beam = {
            'schema_version': 1,
            'start': {'x': 0, 'z': 0, 'heading': '+x'},
            'placements': {
                'route/id/bp1': {'position': [60.0, 0.0, 0.0], 'heading': [diag, diag]},
            },
            'sectors': [
                [
                    {'id': 'r0', 'road': 20},
                    {'id': 'rl0', 'rail': 15},
                    {'id': 'bp1', 'beam_path': {'segments': [{'line': [25.0, 0.0, 0.0]}]}},
                ]
            ],
        }
        with self.assertRaises(ValueError):
            layout.Layout(route_beam)

    def test_tools_identity_covers_calibration_and_bb_manifest(self) -> None:
        ident = project.tools_identity()
        self.assertIn('ballance/plan/physics_calibration.json', ident)
        self.assertIn('data/base_ballance_bb_manifest.json', ident)

    def test_compatibility_reexports_match_canonical_homes(self) -> None:
        self.assertIs(verify_timing.evaluate_death_slab_timing, game_timing.evaluate_death_slab_timing)
        self.assertIs(verify_timing.DeathZoneTimingBudget, game_timing.DeathZoneTimingBudget)
        self.assertIs(rooms_slice.lay_room, room_slice.lay_room)
        self.assertIs(rooms_slice.compile_gameplay_semantics, room_slice.compile_gameplay_semantics)
        self.assertIs(rooms_slice.solve_room_semantics, room_slice.solve_room_semantics)


if __name__ == '__main__':
    unittest.main()
