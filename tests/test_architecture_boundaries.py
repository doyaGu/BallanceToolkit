"""Architecture boundary, layering, and edge-case regression guards for ballance."""

from __future__ import annotations

import ast
import collections
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ballance.core import project
from ballance.route import editing, freeform, layout, placement, vertical
from ballance.route.adapters.primitives import PIECES

PKG_ROOT = Path(__file__).resolve().parents[1] / 'ballance'

# Which packages each package may import (README "Layers"):
# core < game < (kit, runtime, extract) < (view, route) < (rooms, plan) < autoplay < verify.
LAYER_DEPENDENCIES = {
    'core': set(),
    'game': {'core'},
    'kit': {'core'},
    'runtime': {'core', 'game'},
    'extract': {'core', 'game'},
    'view': {'core', 'game', 'extract'},
    'route': {'core', 'game', 'kit', 'extract'},
    'rooms': {'core', 'game', 'kit', 'extract', 'route'},
    'plan': {'core', 'game', 'kit', 'route'},
    'autoplay': {'core', 'game', 'kit', 'runtime', 'extract'},
    'verify': {'core', 'game', 'runtime', 'extract', 'route', 'autoplay'},
}


def _discover_modules() -> dict[str, Path]:
    modules: dict[str, Path] = {}
    for path in sorted(PKG_ROOT.rglob('*.py')):
        rel = path.relative_to(PKG_ROOT)
        mod = '.'.join(rel.with_suffix('').parts)
        if mod.endswith('.__init__'):
            mod = mod[:-9] or '__root__'
        modules[mod] = path
    return modules


def _resolve_target(
    rel: Path,
    level: int,
    mod: str,
    name: str | None,
    all_mods: dict[str, Path],
) -> tuple[str | None, str | None]:
    """Return (dst_pkg, dst_mod) resolving relative imports and submodule/subpackage names."""
    if level > 0:
        base_parts = list(rel.parts[:-1])
        up = level - 1
        if up > len(base_parts):
            return None, None
        target_parts = base_parts[: len(base_parts) - up] + (
            [part for part in mod.split('.') if part] if mod else []
        )
    elif mod.startswith('ballance'):
        rest = mod[len('ballance') :].lstrip('.')
        target_parts = rest.split('.') if rest else []
    else:
        return None, None

    if name and name != '*':
        candidate_parts = [*target_parts, name]
        candidate_mod = '.'.join(candidate_parts)
        if candidate_mod in all_mods:
            return candidate_parts[0], candidate_mod
    if not target_parts:
        return None, None
    return target_parts[0], '.'.join(target_parts)


def _collect_annotation_names(ann: ast.AST | None, used_names: set[str]) -> None:
    if ann is None:
        return
    for node in ast.walk(ann):
        if isinstance(node, ast.Name):
            used_names.add(node.id)
        elif isinstance(node, ast.Constant) and isinstance(node.value, str):
            cleaned = (
                node.value.replace('|', ' ')
                .replace('[', ' ')
                .replace(']', ' ')
                .replace(',', ' ')
                .replace('(', ' ')
                .replace(')', ' ')
            )
            for tok in cleaned.split():
                used_names.add(tok.split('.')[0])


def _scan_package_imports():
    """Return (pkg_edges, mod_edges, private_imports, private_attrs, unused_imports)."""
    all_mods = _discover_modules()
    pkg_edges: dict[str, set[tuple[str, str, str]]] = collections.defaultdict(set)
    mod_edges: dict[str, set[str]] = collections.defaultdict(set)
    private_imports: list[tuple[str, int, str, str]] = []
    private_attrs: list[tuple[str, int, str, str]] = []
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

        class _StrictUsageCollector(ast.NodeVisitor):
            def visit_Name(self, node: ast.Name) -> None:
                used_names.add(node.id)

            def visit_arg(self, node: ast.arg) -> None:
                _collect_annotation_names(node.annotation, used_names)
                self.generic_visit(node)

            def visit_FunctionDef(self, node: ast.FunctionDef) -> None:
                _collect_annotation_names(node.returns, used_names)
                self.generic_visit(node)

            def visit_AsyncFunctionDef(self, node: ast.AsyncFunctionDef) -> None:
                _collect_annotation_names(node.returns, used_names)
                self.generic_visit(node)

            def visit_AnnAssign(self, node: ast.AnnAssign) -> None:
                _collect_annotation_names(node.annotation, used_names)
                self.generic_visit(node)

        _StrictUsageCollector().visit(tree)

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

        mod_aliases: dict[str, str] = {}
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    if alias.name.startswith('ballance.'):
                        dst_mod = alias.name[len('ballance.') :]
                        dst_pkg = dst_mod.split('.')[0]
                        if dst_pkg != src_pkg:
                            pkg_edges[src_pkg].add((src_mod, dst_pkg, dst_mod))
                        if dst_mod != src_mod:
                            mod_edges[src_mod].add(dst_mod)
                        mod_aliases[alias.asname or alias.name] = dst_mod
            elif isinstance(node, ast.ImportFrom):
                mod = node.module or ''
                for alias in node.names:
                    dst_pkg, dst_mod = _resolve_target(rel, node.level, mod, alias.name, all_mods)
                    if dst_pkg is None or dst_mod is None:
                        continue
                    if dst_pkg != src_pkg:
                        pkg_edges[src_pkg].add((src_mod, dst_pkg, dst_mod))
                    if dst_mod != src_mod:
                        mod_edges[src_mod].add(dst_mod)
                    if dst_mod in all_mods and dst_mod != src_mod:
                        mod_aliases[alias.asname or alias.name] = dst_mod
                    if alias.name.startswith('_') and not (
                        alias.name.startswith('__') and alias.name.endswith('__')
                    ):
                        private_imports.append((src_mod, node.lineno, dst_mod, alias.name))

        for node in ast.walk(tree):
            if isinstance(node, ast.Attribute) and isinstance(node.value, ast.Name):
                target_mod = mod_aliases.get(node.value.id)
                if (
                    target_mod is not None
                    and node.attr.startswith('_')
                    and not (node.attr.startswith('__') and node.attr.endswith('__'))
                ):
                    private_attrs.append((src_mod, node.lineno, target_mod, node.attr))

    return pkg_edges, mod_edges, private_imports, private_attrs, unused_imports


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
    def test_zero_cross_module_private_imports_and_attr_accesses(self) -> None:
        _, _, private_imports, private_attrs, _ = _scan_package_imports()
        self.assertEqual(
            private_imports,
            [],
            f'Cross-module private imports must be promoted to public APIs: {private_imports}',
        )
        self.assertEqual(
            private_attrs,
            [],
            f'Cross-module private attribute calls must be promoted to public APIs: {private_attrs}',
        )

    def test_zero_unused_top_level_imports(self) -> None:
        _, _, _, _, unused_imports = _scan_package_imports()
        self.assertEqual(
            unused_imports,
            [],
            f'Unused top-level imports found: {unused_imports}',
        )

    def test_strict_layer_dependencies(self) -> None:
        pkg_edges, _, _, _, _ = _scan_package_imports()
        violations = [
            (src_mod, dst_pkg, dst_mod)
            for src_pkg, edges in sorted(pkg_edges.items())
            if src_pkg != '__root__'
            for src_mod, dst_pkg, dst_mod in sorted(edges)
            if dst_pkg not in LAYER_DEPENDENCIES[src_pkg]
        ]
        self.assertEqual(violations, [], f'Upward or forbidden cross-package imports: {violations}')

    def test_layer_table_matches_the_imports(self) -> None:
        # The table is the documented boundary (README "Layers"): an allowance no
        # module uses is a boundary the code no longer needs, so it is removed.
        pkg_edges, _, _, _, _ = _scan_package_imports()
        used = {src: {dst for _, dst, _ in edges} for src, edges in pkg_edges.items()}
        unused = {
            src: sorted(allowed - used.get(src, set()))
            for src, allowed in LAYER_DEPENDENCIES.items()
            if allowed - used.get(src, set())
        }
        self.assertEqual(unused, {}, f'Layer allowances no module uses: {unused}')
        packages = {path.name for path in PKG_ROOT.iterdir() if (path / '__init__.py').is_file()}
        self.assertEqual(packages - {'specs'}, set(LAYER_DEPENDENCIES))

    def test_no_forwarding_modules(self) -> None:
        # A module that only imports names from elsewhere is a second address
        # for them; callers import from the module that defines them.
        forwarding = []
        for path in sorted(PKG_ROOT.rglob('*.py')):
            if path.name in ('__init__.py', '__main__.py'):
                continue
            tree = ast.parse(path.read_text(encoding='utf-8'))
            body = [
                node
                for node in tree.body
                if not (isinstance(node, ast.Expr) and isinstance(node.value, ast.Constant))
                and not (isinstance(node, ast.ImportFrom) and node.module == '__future__')
            ]
            imports = [node for node in body if isinstance(node, (ast.Import, ast.ImportFrom))]
            rest = [
                node
                for node in body
                if node not in imports
                and not (
                    isinstance(node, ast.Assign)
                    and any(isinstance(t, ast.Name) and t.id == '__all__' for t in node.targets)
                )
            ]
            if imports and not rest:
                forwarding.append(str(path.relative_to(PKG_ROOT)))
        self.assertEqual(forwarding, [], f'Modules that only re-export other modules: {forwarding}')

    def test_no_aliases_of_imported_toolchain_names(self) -> None:
        # `X = module.X` or `_X = X` for a name imported from the package is a
        # second spelling of it; use the name where it is defined.
        aliases = []
        for path in sorted(PKG_ROOT.rglob('*.py')):
            tree = ast.parse(path.read_text(encoding='utf-8'))
            local = set()
            for node in tree.body:
                if isinstance(node, ast.ImportFrom) and (node.level or (node.module or '').startswith('ballance')):
                    local.update(alias.asname or alias.name for alias in node.names)
            for node in tree.body:
                if not (isinstance(node, ast.Assign) and len(node.targets) == 1):
                    continue
                target, value = node.targets[0], node.value
                if not isinstance(target, ast.Name):
                    continue
                if (
                    isinstance(value, ast.Attribute)
                    and isinstance(value.value, ast.Name)
                    and value.value.id in local
                    and value.attr == target.id
                ) or (
                    isinstance(value, ast.Name)
                    and value.id in local
                    and target.id != value.id
                    and target.id.lstrip('_') == value.id.lstrip('_')
                ):
                    aliases.append(f'{path.relative_to(PKG_ROOT)}:{node.lineno} {target.id}')
        self.assertEqual(aliases, [], f'Aliases of imported toolchain names: {aliases}')

    def test_acyclic_modules(self) -> None:
        _, mod_edges, _, _, _ = _scan_package_imports()
        sccs = _find_sccs(mod_edges)
        forbidden_in_cycles = {
            'core.',
            'game.',
            'kit.',
            'runtime.',
            'extract.',
            'view.',
            'route.',
            'rooms.',
            'plan.',
            'autoplay.',
            'verify.',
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
        from ballance.plan import BRANCH_EMITTERS, NODE_EMITTERS, PLAN_CATALOG
        from ballance.rooms import LINK_EMITTERS, ROOM_CATALOG
        from ballance.route.adapters.dispatch import PIECE_REGISTRY
        from ballance.route.ir.specs import PIECE_CATALOG

        all_piece_keys = set(PIECES) | set(freeform.KINDS) | set(vertical.KINDS) | {'room'}
        self.assertEqual(set(PIECE_CATALOG.all_kinds()), all_piece_keys)
        self.assertEqual(set(PIECE_REGISTRY.names()), all_piece_keys)
        self.assertEqual(set(editing.EDIT_FIELDS), all_piece_keys)
        self.assertEqual(
            set(placement.ARBITRARY_HEADING_KINDS),
            set(freeform.KINDS) - {'beam_path'},
        )
        self.assertEqual(set(ROOM_CATALOG.link_kinds()), set(LINK_EMITTERS.names()))
        self.assertEqual(set(PLAN_CATALOG.node_kinds), set(NODE_EMITTERS.names()))
        self.assertEqual(set(PLAN_CATALOG.branch_archetype_names), set(BRANCH_EMITTERS.names()))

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
        for spec_name in (
            'ballance/specs/game_rules.json',
            'ballance/specs/gltf_rules.json',
            'ballance/specs/mechanism_rules.json',
            'ballance/specs/physics_calibration.json',
            'ballance/specs/piece_catalog.json',
            'ballance/specs/plan_archetypes.json',
            'ballance/specs/room_catalog.json',
            'ballance/specs/script_rules.json',
            'data/base_ballance_bb_manifest.json',
        ):
            self.assertIn(spec_name, ident)

    def test_rooms_semantics_avoids_private_board_adj_dir(self) -> None:
        semantics_src = (PKG_ROOT / 'rooms' / 'semantics.py').read_text(encoding='utf-8')
        self.assertNotIn('_adj_dir', semantics_src)


if __name__ == '__main__':
    unittest.main()
