"""The `ballance` command (also `python3 -m ballance`).

Every subcommand is registered in `CLI_COMMANDS` with consistent global defaults
(`--nmo` -> `$NMO`, `--game` -> `$BALLANCE`, `--json`), uniform exit codes, and
a declarative `pipeline` runner chaining `plan -> build -> pack -> check -> verify`.
Settings saved with `ballance config` (or a project's `ballance.toml`) fill in
those variables; the tool scripts run as `ballance <command>` (see `studio`).
"""

from __future__ import annotations

import argparse
import contextlib
import difflib
import io
import json
import os
import shutil
import signal
import sys
import tempfile
import subprocess
import time
import webbrowser
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable

from .autoplay.refine import Refiner
from .autoplay.sim import Sim
from .autoplay.solve import SectorSearch
from . import studio
from .core import config, evidence, project
from .extract import release
from .extract.resources import cached_elements
from .extract.summary import level_summary, summary_lines, textures as level_textures
from .extract.unpack import unpack_level
from .core.history import compact_history
from .extract.surfaces import inspect_surfaces
from .route.progression import analyze_progression
from .verify.pacing import camera_samples, inspect_trace
from .core.extensions import add_extensions, load_extensions
from .core.nmo import Nmo, has_view
from .core.nmo_native import discover_data_dir, discover_library
from .core.registry import Registry
from .extract.check import LEVEL_CHECK_RULES, check as level_check
from .game.catalog import CAMERA_RULES, SHADOW_REGRESSION_RULES
from .game.scripts import script_catalog
from .plan import (
    BRANCH_EMITTERS,
    MAIN_EDGE_EMITTERS,
    NODE_EMITTERS,
    PLAN_CATALOG,
    load_calibration,
    plan_level_graph,
    planner_identity,
)
from .rooms import LINK_EMITTERS, ROOM_CATALOG
from .route.adapters.dispatch import PIECE_REGISTRY
from .route.build import build as build_route
from .route.gltf_import import ANCHOR_PREFIXES, GLTF_RULES, ROLE_PREFIXES
from .route.ir.specs import PIECE_CATALOG
from .route.layout import Layout
from .route.schema import route_schema
from .runtime import (
    resolve_backend,
    resolve_run_input,
)
from .runtime.run_input import check_output_paths, retail_start_ball
from .verify.anti_cheese import fuzz_anti_cheese
from .verify.camera_occlusion import analyze_camera_occlusion, hotspot_points
from .verify.compare import compare_nmo, compare_snapshots, snapshot_nmo
from .verify.gates import VERIFICATION_GATES
from .verify.report import summary as verify_summary, verify as verify_level, write as write_report
from .verify.semantic_solver import (
    SemanticSubgoal,
    derive_semantic_subgoals,
    benchmark_room_solver_throughput,
    replay_commands_fresh_world,
    solve_level,
    supports_checkpoint_pool,
)
from .verify.shadow_render import (
    compare_shadow_regression,
    render_headless_shot,
    verify_shadow_render,
)
from .view.diagnostic_export import (
    ALL_DIAGNOSTIC_LAYERS,
    DEFAULT_DIAGNOSTIC_LAYERS,
    DIAGNOSTIC_LAYER_BUILDERS,
    export_diagnostic_glb,
)
from .view.preview import render_camera_pov_sheet, render_preview_bundle
from .extract.scene import load as load_scene


@dataclass(frozen=True)
class CliCommand:
    name: str
    help: str
    configure: Callable[[argparse.ArgumentParser], None]
    handler: Callable[[argparse.Namespace], int]


CLI_COMMANDS: Registry[CliCommand] = Registry('ballance_cli_command')


def _resolve_nmo(value: str | None) -> Nmo:
    candidate = value or os.environ.get('NMO') or os.environ.get('NMO_BIN')
    return Nmo(candidate) if candidate else Nmo()


def _resolve_game(value: str | None) -> Path | None:
    candidate = value or os.environ.get('BALLANCE') or os.environ.get('BALLANCE_GAME_DIR')
    return Path(candidate) if candidate else None


def _resolve_elements(
    explicit: Path | str | None, game: Path | None, nmo: Nmo | None,
) -> Path | None:
    """The element meshes a build uses: the flag, the setting, else the game's, cached."""
    if explicit:
        return Path(explicit)
    raw = os.environ.get('BALLANCE_ELEMENTS_DIR')
    if raw:
        return Path(raw)
    if game is None or nmo is None:
        return None
    try:
        return cached_elements(game, nmo, log=lambda line: print(line, file=sys.stderr))
    except (OSError, RuntimeError, ValueError) as exc:
        print(f'warning: building without the game meshes: {exc}', file=sys.stderr)
        return None


def _emit(payload: Any, *, as_json: bool, text_lines: list[str] | None = None) -> None:
    if as_json:
        print(json.dumps(payload, indent=2, ensure_ascii=False))
        return
    if text_lines is not None:
        for line in text_lines:
            print(line)
    else:
        print(json.dumps(payload, indent=2, ensure_ascii=False))


def _configure_catalog(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        'section',
        nargs='?',
        default='all',
        choices=(
            'all',
            'pieces',
            'rooms',
            'plan',
            'calibration',
            'gltf',
            'scripts',
            'camera',
            'shadow_regression',
            'checks',
            'gates',
        ),
        help='Declarative catalog section to inspect',
    )
    parser.add_argument('--json', action='store_true', help='Emit machine-readable JSON')


def _run_catalog(args: argparse.Namespace) -> int:
    # each section is made only when asked for: `scripts` needs libnmo's tables
    sections: dict[str, Callable[[], Any]] = {
        'pieces': lambda: {
            'kinds': list(PIECE_CATALOG.all_kinds()),
            'registered_handlers': list(PIECE_REGISTRY.names()),
            'categories': sorted({s.category for s in PIECE_CATALOG.specs.values()}),
        },
        'rooms': lambda: {
            'link_kinds': list(ROOM_CATALOG.link_kinds()),
            'registered_emitters': list(LINK_EMITTERS.names()),
            'chute_kinds': sorted(ROOM_CATALOG.chutes.keys()),
        },
        'plan': lambda: {
            'node_kinds': list(PLAN_CATALOG.node_kinds),
            'edge_roles': list(PLAN_CATALOG.edge_roles),
            'edge_kinds': list(PLAN_CATALOG.edge_kinds),
            'branch_archetypes': list(PLAN_CATALOG.branch_archetype_names),
            'registered_node_emitters': list(NODE_EMITTERS.names()),
            'registered_main_edge_emitters': list(MAIN_EDGE_EMITTERS.names()),
            'registered_branch_emitters': list(BRANCH_EMITTERS.names()),
            'identity': planner_identity(),
        },
        'calibration': load_calibration,
        'gltf': lambda: {
            'anchor_prefixes': [prefix for prefix, _ in ANCHOR_PREFIXES],
            'role_prefixes': [item['prefix'] for item in ROLE_PREFIXES],
            'texture_policy': dict(GLTF_RULES['texture_policy']),
            'default_diagnostic_layers': list(DEFAULT_DIAGNOSTIC_LAYERS),
            'all_diagnostic_layers': list(ALL_DIAGNOSTIC_LAYERS),
            'registered_layer_builders': list(DIAGNOSTIC_LAYER_BUILDERS.names()),
        },
        'scripts': script_catalog,
        'camera': lambda: dict(CAMERA_RULES),
        'shadow_regression': lambda: dict(SHADOW_REGRESSION_RULES),
        'checks': lambda: {'rules': list(LEVEL_CHECK_RULES.names())},
        'gates': lambda: {'gates': list(VERIFICATION_GATES.names())},
    }
    if args.section != 'all':
        payload = {args.section: sections[args.section]()}
    else:
        payload = {}
        for name, make in sections.items():
            try:
                payload[name] = make()
            except FileNotFoundError as exc:  # a section whose data this machine lacks
                payload[name] = {'unavailable': str(exc)}
    lines = [
        f'{name}: {len(value) if isinstance(value, (list, dict)) else value}'
        for name, value in payload.items()
    ]
    _emit(payload, as_json=args.json, text_lines=lines if not args.json and args.section == 'all' else None)
    return 0


def _configure_plan(parser: argparse.ArgumentParser) -> None:
    parser.add_argument('graph', type=Path, help='Input level_graph.json path')
    parser.add_argument('-o', '--out', type=Path, help='Output route.json path')
    parser.add_argument('--max-expansions', type=int, default=4000)
    parser.add_argument('--json', action='store_true')


def _run_plan(args: argparse.Namespace) -> int:
    result = plan_level_graph(args.graph, max_expansions=args.max_expansions)
    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        project.write_json(args.out, result.route)
    payload = {
        'graph_sha256': result.graph_sha256,
        'planner_meta': result.planner_meta,
        'sectors': len(result.route.get('sectors', [])),
        'routed_corridors': sorted(result.corridors.keys()),
        'out': str(args.out) if args.out else None,
    }
    _emit(
        payload,
        as_json=args.json,
        text_lines=[
            f'planned {payload["sectors"]} sector(s), graph={result.graph_sha256[:12]}'
            + (f' -> {args.out}' if args.out else '')
        ],
    )
    return 0


def _configure_build(parser: argparse.ArgumentParser) -> None:
    add_extensions(parser)
    parser.add_argument('route', type=Path, help='Input route.json path')
    parser.add_argument('-o', '--out', type=Path, required=True, help='Output project directory')
    parser.add_argument('--name', help='Level name for manifest (default: output folder name)')
    parser.add_argument('--elements', type=Path, help='Extracted native elements directory')
    parser.add_argument('--game', type=Path, help='Ballance installation directory (default: $BALLANCE)')
    parser.add_argument('--nmo', help='Path to nmo CLI (default: $NMO)')
    parser.add_argument('--pack', type=Path, help='Optional release .nmo output path')
    parser.add_argument('--compress', type=int, default=9)
    parser.add_argument('--no-optimize', action='store_true', help='Disable mesh/layout optimization when packing')
    parser.add_argument('--strict', action='store_true')
    parser.add_argument('--json', action='store_true')


def _invoke_build(
    route_source: dict[str, Any] | Path,
    out_dir: Path,
    elements: Path | None,
    name: str,
    *,
    game: Path | None,
    nmo: Nmo | None,
    quiet_stdout: bool,
) -> Path:
    if quiet_stdout:
        with contextlib.redirect_stdout(io.StringIO()):
            rc = build_route(route_source, out_dir, elements, name, game=game, nmo=nmo)
    else:
        rc = build_route(route_source, out_dir, elements, name, game=game, nmo=nmo)
    if rc != 0:
        raise RuntimeError(f'route build failed with exit code {rc}')
    return out_dir.resolve() / 'manifest.json'


def _run_build(args: argparse.Namespace) -> int:
    load_extensions(args.extension)
    game = _resolve_game(str(args.game) if args.game else None)
    nmo = _resolve_nmo(args.nmo) if (args.nmo or args.pack or game) else None
    name = args.name or args.out.name
    manifest = _invoke_build(
        args.route,
        args.out,
        _resolve_elements(args.elements, game, nmo),
        name,
        game=game,
        nmo=nmo,
        quiet_stdout=args.json,
    )
    payload: dict[str, Any] = {'manifest': str(manifest), 'out': str(args.out.resolve())}
    if args.pack is not None:
        pack_nmo = nmo or _resolve_nmo(args.nmo)
        payload['pack'] = release.pack_release(
            args.out,
            args.pack,
            pack_nmo,
            compress=args.compress,
            optimize=not args.no_optimize,
            strict=args.strict,
        )
    _emit(payload, as_json=args.json, text_lines=[f'built {manifest}'])
    return 0


def _configure_unpack(parser: argparse.ArgumentParser) -> None:
    parser.add_argument('level', help=_LEVEL_HELP)
    parser.add_argument('--game', type=Path, help='Ballance installation (default: your settings)')
    parser.add_argument('-o', '--out', type=Path, required=True, help='Output project directory')
    parser.add_argument('--nmo', help='Path to nmo CLI (default: $NMO)')
    parser.add_argument(
        '--overwrite',
        action='store_true',
        help='Replace an existing non-empty output directory',
    )
    parser.add_argument(
        '--allow-unsupported',
        action='store_true',
        help='Skip unmodeled Virtools classes with a warning instead of failing',
    )
    parser.add_argument(
        '--verify-roundtrip',
        action='store_true',
        help='Repack the unpacked project to a temporary .nmo and verify structural equivalence',
    )
    parser.add_argument(
        '--compress',
        type=int,
        default=9,
        help='Compression level used during --verify-roundtrip (0-9)',
    )
    parser.add_argument('--json', action='store_true')


def _run_unpack(args: argparse.Namespace) -> int:
    args.level, _ = _level_file(args.level, _resolve_game(str(args.game) if args.game else None))
    nmo = _resolve_nmo(args.nmo)
    result = unpack_level(
        args.level,
        args.out,
        nmo,
        overwrite=args.overwrite,
        allow_unsupported=args.allow_unsupported,
    )
    ok = True
    if args.verify_roundtrip:
        with tempfile.TemporaryDirectory(prefix='.nmo-roundtrip-') as tmp:
            repacked = Path(tmp) / 'roundtrip.nmo'
            pack_info = project.pack_release(
                Path(result['out_dir']),
                repacked,
                nmo,
                compress=args.compress,
                checker=None,
            )
            cmp_report = compare_nmo(args.level, repacked, nmo)
            result['roundtrip'] = {
                'equal': cmp_report.equal,
                'diff_count': len(cmp_report.diffs),
                'counts_by_category': cmp_report.counts_by_category(),
                'size_bytes': pack_info['size_bytes'],
                'diffs': [d.to_dict() for d in cmp_report.diffs],
            }
            ok = cmp_report.equal

    counts = result['counts']
    extras_parts: list[str] = []
    if counts.get('scripts'):
        extras_parts.append(f'{counts["scripts"]} scripts ({counts.get("behaviors", 0)} behaviors)')
    if counts.get('data_arrays'):
        extras_parts.append(f'{counts["data_arrays"]} data arrays')
    extras_suffix = (', ' + ', '.join(extras_parts)) if extras_parts else ''
    lines = [
        f'unpacked {result["source_name"]} -> {result["out_dir"]} '
        f'({counts["objects"]} objects, {counts["meshes"]} meshes, '
        f'{counts["materials"]} materials, '
        f'{counts["textures_embedded"]} embedded / {counts["textures_external"]} external textures, '
        f'{counts["groups"]} groups{extras_suffix})'
    ]
    for warn in result.get('warnings') or ():
        lines.append(f'  warning: {warn}')
    if 'roundtrip' in result:
        rt = result['roundtrip']
        lines.append(
            f'  roundtrip: {"MATCH" if rt["equal"] else "DIFF"} '
            f'({rt["diff_count"]} diff(s), {rt["size_bytes"]} B)'
        )
        for d in rt['diffs'][:20]:
            lines.append(f'    [{d["category"]}] {d["subject"]}: {d["message"]}')
    _emit(result, as_json=args.json, text_lines=lines)
    return 0 if ok else 1


def _configure_pack(parser: argparse.ArgumentParser) -> None:
    parser.add_argument('folder', type=Path, help='Built level project directory')
    parser.add_argument('-o', '--out', type=Path, required=True, help='Output .nmo file')
    parser.add_argument('--nmo', help='Path to nmo CLI (default: $NMO)')
    parser.add_argument('--compress', type=int, default=9)
    parser.add_argument('--no-optimize', action='store_true', help='Disable mesh/layout optimization when packing')
    parser.add_argument('--strict', action='store_true')
    parser.add_argument('--no-check', action='store_true')
    parser.add_argument('--block-code', action='append', default=[])
    parser.add_argument('--json', action='store_true')


def _run_pack(args: argparse.Namespace) -> int:
    result = release.pack_release(
        args.folder,
        args.out,
        _resolve_nmo(args.nmo),
        compress=args.compress,
        optimize=not args.no_optimize,
        check=not args.no_check,
        strict=args.strict,
        block_codes=tuple(args.block_code),
    )
    _emit(
        result,
        as_json=args.json,
        text_lines=[
            f'packed {result["output"]} ({result["size_bytes"]} B, '
            f'{result["errors"]} errors, {result["warnings"]} warnings)',
            *_finding_lines(result),
        ],
    )
    return 0


def _finding_lines(packed: dict[str, Any], indent: str = '  ') -> list[str]:
    """The level check's warnings and errors, one line each."""
    return [
        f"{indent}{item['severity']} {item['code']}: {item['message']}"
        for item in packed.get('findings', ())
        if item.get('severity') in ('error', 'warning')
    ]


def _configure_check(parser: argparse.ArgumentParser) -> None:
    parser.add_argument('level', help=_LEVEL_HELP)
    parser.add_argument('--game', type=Path, help='Ballance installation (default: your settings)')
    parser.add_argument('--nmo', help='Path to nmo CLI (default: $NMO)')
    parser.add_argument('--strict', action='store_true')
    parser.add_argument('--json', action='store_true')


def _run_check(args: argparse.Namespace) -> int:
    args.level, _ = _level_file(args.level, _resolve_game(str(args.game) if args.game else None))
    report = level_check(args.level, _resolve_nmo(args.nmo))
    errors = report.count('error')
    warnings = report.count('warning')
    notes = report.count('info')
    payload = {
        'level': str(args.level),
        'errors': errors,
        'warnings': warnings,
        'notes': notes,
        'findings': report.items,
    }
    lines = [f'{item["severity"]:7s} {item["code"]}: {item["message"]}' for item in report.items]
    lines.append(f'summary: {errors} errors, {warnings} warnings, {notes} notes')
    _emit(payload, as_json=args.json, text_lines=lines)
    return 1 if (errors or (args.strict and warnings)) else 0


def _configure_verify(parser: argparse.ArgumentParser) -> None:
    parser.add_argument('source', type=Path, help='Built level project directory or .nmo file')
    parser.add_argument('--nmo', help='Path to nmo CLI (default: $NMO)')
    parser.add_argument('--game', type=Path, help='Ballance installation directory (default: $BALLANCE)')
    parser.add_argument('--play', type=int, default=None, help='Simulate N frames in IVP')
    parser.add_argument('--sector', type=int, default=1)
    parser.add_argument('--strict', action='store_true')
    parser.add_argument('-o', '--out', type=Path, help='Write verification JSON report')
    parser.add_argument('--json', action='store_true')


def _run_verify(args: argparse.Namespace) -> int:
    report = verify_level(
        args.source,
        _resolve_nmo(args.nmo),
        frames=args.play,
        game=_resolve_game(str(args.game) if args.game else None),
        sector=args.sector,
        strict=args.strict,
    )
    if args.out is not None:
        write_report(report, args.out)
    _emit(report, as_json=args.json, text_lines=verify_summary(report))
    return 0 if report['status'] == 'passed' else 1


def _configure_compare(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        'expected', help='The level compared from: an original number, a .nmo or a project folder'
    )
    parser.add_argument('actual', help='The level compared to, written the same ways')
    parser.add_argument('--game', type=Path, help='Ballance installation (default: your settings)')
    parser.add_argument('--nmo', help='Path to nmo CLI (default: your settings)')
    parser.add_argument(
        '--raw', action='store_true', help='List every field that differs, not what changed'
    )
    parser.add_argument('--json', action='store_true')


def _run_compare(args: argparse.Namespace) -> int:
    game = None
    if args.expected.isdigit() or args.actual.isdigit():
        game = _resolve_game(str(args.game) if args.game else None)
    expected, _ = _level_file(args.expected, game)
    actual, _ = _level_file(args.actual, game)
    nmo = _resolve_nmo(args.nmo)
    before, after = snapshot_nmo(expected, nmo), snapshot_nmo(actual, nmo)
    report = compare_snapshots(
        before, after, reference_label=str(expected), candidate_label=str(actual)
    )

    def places(snapshot: dict) -> dict:
        return {name: found[0].get('position') for name, found in snapshot['entities'].items()}

    changes = studio.describe_changes(report.diffs, places(before), places(after))
    payload = {**report.to_dict(), 'changes': changes}
    head = f'{expected.name} and {actual.name}'
    if report.equal:
        lines = [f'compare: MATCH, {head} hold the same level']
    elif args.raw:
        lines = [
            f'compare: DIFF, {len(report.diffs)} differences between {head}',
            *[f'  [{d.category}] {d.subject}: {d.message}' for d in report.diffs],
        ]
    else:
        count = len(changes['objects'])
        tally = studio.change_tally(changes)
        lines = [
            f'compare: DIFF, {head}: {count} object{"s" if count != 1 else ""} changed'
            + (f' ({tally})' if tally else ''),
            *studio.change_lines(changes),
        ]
    _emit(payload, as_json=args.json, text_lines=lines)
    return 0 if report.equal else 1


def _configure_export_scene(parser: argparse.ArgumentParser) -> None:
    parser.add_argument('source', type=Path, help='Built level project directory or .nmo file')
    parser.add_argument('-o', '--out', type=Path, required=True, help='Output .glb path')
    parser.add_argument(
        '--layers',
        help=(
            'Comma-separated diagnostic layers to emit '
            f'(default: {",".join(DEFAULT_DIAGNOSTIC_LAYERS)}; valid: {",".join(ALL_DIAGNOSTIC_LAYERS)})'
        ),
    )
    parser.add_argument(
        '--no-layers',
        action='store_true',
        help='Emit only base level geometry from nmo scene export (no diagnostic overlays)',
    )
    parser.add_argument(
        '--trace',
        type=Path,
        default=None,
        help='Optional ball trajectory CSV; DIAG_Trace is ONLY emitted when --trace is supplied',
    )
    parser.add_argument('--nmo', help='Path to nmo CLI (default: $NMO)')
    parser.add_argument('--json', action='store_true')


def _run_export_scene(args: argparse.Namespace) -> int:
    if args.no_layers:
        selected_layers: list[str] | None = []
    elif args.layers is not None:
        selected_layers = [tok.strip() for tok in args.layers.split(',') if tok.strip()]
    else:
        selected_layers = None
    result = export_diagnostic_glb(
        args.source,
        args.out,
        _resolve_nmo(args.nmo),
        layers=selected_layers,
        trace=args.trace,
    )
    _emit(
        result,
        as_json=args.json,
        text_lines=[
            f'exported {result["output"]} ({result["size_bytes"]} B, '
            f'layers={result["layers_emitted"]}, trace={result["trace_included"]})'
        ],
    )
    return 0


def _configure_pipeline(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        'manifest', type=Path, nargs='?', default=Path('.'),
        help='pipeline.json, or the project folder holding it (default: here)',
    )
    parser.add_argument('--nmo', help='Override nmo CLI path')
    parser.add_argument('--game', type=Path, help='Override Ballance game dir')
    parser.add_argument('--json', action='store_true')


_PIPELINE_SEVERITY = {
    'passed': 0,
    'skipped': 0,
    'review': 1,
    'inconclusive': 1,
    'failed': 2,
}


def _merge_pipeline_status(current: str, incoming: str) -> str:
    """Keep the most severe pipeline status (`failed > review/inconclusive > passed`)."""
    inc_norm = 'review' if incoming == 'inconclusive' else incoming
    cur_rank = _PIPELINE_SEVERITY.get(current, 1)
    inc_rank = _PIPELINE_SEVERITY.get(inc_norm, 1)
    if inc_rank > cur_rank:
        return 'failed' if inc_rank >= 2 else 'review'
    return current


def _run_pipeline(args: argparse.Namespace) -> int:
    """Execute a declarative JSON pipeline (`graph` -> `route` -> `build` -> `pack` -> `verify`)."""
    args.manifest = _pipeline_manifest(args.manifest)
    spec = json.loads(args.manifest.read_text(encoding='utf-8'))
    base_dir = args.manifest.resolve().parent
    out_dir = (base_dir / spec['out']).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    game = _resolve_game(str(args.game) if args.game else spec.get('game'))
    nmo_arg = args.nmo or spec.get('nmo')
    explicit_elements = (base_dir / spec['elements']).resolve() if spec.get('elements') else None

    stages: dict[str, Any] = {}
    if 'graph' in spec:
        graph_path = (base_dir / spec['graph']).resolve()
        planned = plan_level_graph(graph_path, max_expansions=int(spec.get('max_expansions', 4000)))
        route_data = planned.route
        route_out = out_dir / 'planned_route.json'
        project.write_json(route_out, route_data)
        stages['plan'] = {'graph_sha256': planned.graph_sha256, 'route': str(route_out)}
    elif 'route' in spec:
        route_path = (base_dir / spec['route']).resolve()
        route_data = json.loads(route_path.read_text(encoding='utf-8'))
        if route_data.get('$schema') == SCHEMA_PATH:
            _refresh_schema(route_path.parent / SCHEMA_PATH)
    else:
        raise ValueError('pipeline manifest requires either "graph" or "route"')

    build_dir = out_dir / 'project'
    level_name = str(spec.get('name') or out_dir.name)
    needs_nmo = bool(
        nmo_arg
        or spec.get('pack')
        or spec.get('verify')
        or spec.get('camera')
        or spec.get('preview')
        or spec.get('solve')
        or spec.get('fuzz')
    )
    nmo = _resolve_nmo(nmo_arg) if needs_nmo or game is not None else None
    manifest_path = _invoke_build(
        route_data,
        build_dir,
        _resolve_elements(explicit_elements, game, nmo),
        level_name,
        game=game,
        nmo=nmo,
        quiet_stdout=True,
    )
    warnings_file = build_dir / 'build_warnings.json'
    stages['build'] = {
        'manifest': str(manifest_path),
        'dir': str(build_dir),
        'warnings': (
            len(json.loads(warnings_file.read_text(encoding='utf-8')))
            if warnings_file.is_file()
            else 0
        ),
    }

    packed_path: Path | None = None
    if spec.get('pack'):
        pack_cfg = spec['pack'] if isinstance(spec['pack'], dict) else {}
        packed_path = (out_dir / pack_cfg.get('out', 'Level_01.NMO')).resolve()
        stages['pack'] = release.pack_release(
            build_dir,
            packed_path,
            nmo or _resolve_nmo(nmo_arg),
            compress=int(pack_cfg.get('compress', 9)),
            optimize=bool(pack_cfg.get('optimize', True)),
            strict=bool(pack_cfg.get('strict', False)),
            block_codes=tuple(pack_cfg.get('block_codes', ())),
        )

    status = 'passed'
    if spec.get('verify'):
        vcfg = spec['verify'] if isinstance(spec['verify'], dict) else {}
        report = verify_level(
            build_dir,
            nmo or _resolve_nmo(nmo_arg),
            frames=vcfg.get('play'),
            game=game,
            sector=int(vcfg.get('sector', 1)),
            strict=bool(vcfg.get('strict', False)),
        )
        stages['verify'] = {'status': report['status'], 'reasons': report.get('review_reasons', [])}
        status = _merge_pipeline_status(status, report['status'])

    cam_rep: dict[str, Any] | None = None
    cached_scene = None
    if spec.get('camera'):
        ccfg = spec['camera'] if isinstance(spec['camera'], dict) else {}
        nmo_use = nmo or _resolve_nmo(nmo_arg)
        cached_scene = load_scene(build_dir, nmo_use, hidden=True)
        route_snap = build_dir / project.ROUTE_SNAPSHOT
        layout_obj = (
            Layout(json.loads(route_snap.read_text(encoding='utf-8')))
            if route_snap.is_file()
            else None
        )
        cam_rep = analyze_camera_occlusion(
            cached_scene,
            layout=layout_obj,
            sample_step=float(ccfg.get('step', 2.5)),
            strict=bool(ccfg.get('strict', False)),
        )
        pov_files: list[str] = []
        pov_top = int(ccfg.get('pov_top', 0))
        if pov_top > 0:
            pov_dir = (out_dir / str(ccfg.get('pov_dir', 'camera_pov'))).resolve()
            pov_dir.mkdir(parents=True, exist_ok=True)
            for idx, spot in enumerate(hotspot_points(cam_rep, limit=pov_top), start=1):
                sp = pov_dir / f'pov_{idx:02d}_{spot["kind"]}.png'
                render_camera_pov_sheet(
                    cached_scene,
                    spot['position'],
                    sp,
                    label=str(spot.get('label', '')),
                    kind=str(spot.get('kind', 'hotspot')),
                    details=spot.get('details'),
                    heading=spot.get('heading'),
                    game=game,
                )
                pov_files.append(str(sp))
        stages['camera'] = {
            'status': cam_rep['status'],
            'samples_tested': cam_rep['samples_tested'],
            'occluded_samples': cam_rep['occluded_samples'],
            'blind_spots': cam_rep['blind_spots'],
            'forced_switches': cam_rep['forced_switches'],
            'lookahead_blocked_samples': cam_rep['lookahead_blocked_samples'],
            'head_on_only_samples': cam_rep['head_on_only_samples'],
            'top_suggestions': cam_rep['suggestions'][:3],
            'pov_sheets': pov_files,
        }
        status = _merge_pipeline_status(status, cam_rep['status'])

    solved_trace_csv: Path | None = None
    if spec.get('solve'):
        scfg = spec['solve'] if isinstance(spec['solve'], dict) else {}
        if game is None:
            raise ValueError('pipeline "solve" stage requires "game" or --game / $BALLANCE')
        req_trace = (
            (out_dir / str(scfg['trace_csv'])).resolve()
            if scfg.get('trace_csv')
            else (
                (out_dir / 'solve_verified_trace.csv').resolve()
                if isinstance(spec.get('preview'), dict) and spec['preview'].get('trace_from_solve')
                else None
            )
        )
        solve_source = (
            resolve_run_input(
                build_dir,
                nmo,
                game,
                sector=int(scfg.get('sector', 1)),
                ball=scfg.get('ball'),
                packed=(packed_path, stages['pack']['nmo_sha256'], stages['pack']['build_id']),
            )
            if packed_path is not None
            else build_dir
        )
        sector_options = None
        if any(k in scfg for k in ('tries', 'last', 'quick', 'seeds', 'sector_beam')):
            sector_options = SectorSearch(
                tries=int(scfg.get('tries', 20000)),
                last=int(scfg['last']) if 'last' in scfg else None,
                seeds=int(scfg.get('seeds', 1)),
                beam=int(scfg.get('sector_beam', 1)),
                quick=bool(scfg.get('quick')),
            )
        solve_res = solve_level(
            solve_source,
            nmo or _resolve_nmo(nmo_arg),
            game,
            workers=int(scfg.get('workers', 1)),
            backend=str(scfg.get('backend', 'auto')),
            sector_search=sector_options,
            node_budget=int(scfg['node_budget']) if 'node_budget' in scfg else None,
            max_frames=int(scfg['max_frames']) if 'max_frames' in scfg else None,
            step_frames=int(scfg['step_frames']) if 'step_frames' in scfg else None,
            sector=int(scfg.get('sector', 1)),
            ball=str(scfg['ball']) if scfg.get('ball') else None,
            room_goals=scfg.get('room_goals'),
            require_finish=bool(scfg.get('require_finish', True)),
            trace_csv=req_trace,
        )
        replay_ok = bool((solve_res.get('replay') or {}).get('replay_verified'))
        if replay_ok and req_trace is not None and req_trace.is_file():
            solved_trace_csv = req_trace
        stages['solve'] = {
            'status': solve_res['status'],
            'verdict': solve_res['verdict'],
            'backend': solve_res.get('backend'),
            'nmo_sha256': solve_res.get('nmo_sha256'),
            **{
                key: solve_res[key]
                for key in ('nodes_expanded', 'goal_nodes_expanded', 'tries_per_sector')
                if key in solve_res
            },
            'strategy': solve_res.get('strategy'),
            'solve_seconds': solve_res['solve_seconds'],
            'replay_verified': replay_ok,
            'trace_csv': str(solved_trace_csv) if solved_trace_csv is not None else None,
        }
        status = _merge_pipeline_status(status, solve_res['status'])

    if spec.get('preview'):
        pcfg = spec['preview'] if isinstance(spec['preview'], dict) else {}
        nmo_use = nmo or _resolve_nmo(nmo_arg)
        prev_dir = (out_dir / str(pcfg.get('out', 'preview'))).resolve()
        partial_pts = cam_rep['partial_occlusion_positions'] if cam_rep is not None else []
        blind_pts = cam_rep['blind_spot_positions'] if cam_rep is not None else []
        prev_trace: Path | None = None
        if pcfg.get('trace'):
            prev_trace = (base_dir / str(pcfg['trace'])).resolve()
        elif pcfg.get('trace_from_solve') and solved_trace_csv is not None:
            prev_trace = solved_trace_csv
        prev_manifest = render_preview_bundle(
            build_dir,
            prev_dir,
            nmo_use,
            game=game,
            yaw=float(pcfg.get('yaw', 35.0)),
            pitch=float(pcfg.get('pitch', 38.0)),
            include_iso_4way=bool(pcfg.get('iso_4way', False)),
            partial_occlusion_points=partial_pts,
            blind_spot_points=blind_pts,
            trace_csv=prev_trace,
        )
        stages['preview'] = {
            'dir': str(prev_dir),
            'files': prev_manifest['files'],
            'manifest': prev_manifest['manifest'],
            'trace_csv': prev_manifest.get('trace_csv'),
        }

    if spec.get('fuzz'):
        fcfg = spec['fuzz'] if isinstance(spec['fuzz'], dict) else {}
        if game is None:
            raise ValueError('pipeline "fuzz" stage requires "game" or --game / $BALLANCE')
        fuzz_source = (
            resolve_run_input(
                build_dir,
                nmo,
                game,
                sector=int(fcfg.get('sector', 1)),
                ball=fcfg.get('ball'),
                packed=(packed_path, stages['pack']['nmo_sha256'], stages['pack']['build_id']),
            )
            if packed_path is not None
            else build_dir
        )
        fuzz_res = fuzz_anti_cheese(
            fuzz_source,
            nmo or _resolve_nmo(nmo_arg),
            game,
            seed=int(fcfg.get('seed', 1)),
            episodes=int(fcfg.get('episodes', 24)),
            steps_per_episode=int(fcfg.get('steps_per_episode', 6)),
            step_frames=int(fcfg.get('step_frames', 35)),
            workers=int(fcfg.get('workers', 1)),
            backend=str(fcfg.get('backend', 'auto')),
            sector=int(fcfg.get('sector', 1)),
            ball=str(fcfg['ball']) if fcfg.get('ball') else None,
        )
        stages['fuzz'] = {
            'status': fuzz_res['status'],
            'verdict': fuzz_res['verdict'],
            'nmo_sha256': fuzz_res.get('nmo_sha256'),
            'seed': fuzz_res['seed'],
            'episodes_run': fuzz_res['episodes_run'],
            'breaches': len(fuzz_res['breaches']),
        }
        status = _merge_pipeline_status(status, fuzz_res['status'])

    payload = {'status': status, 'stages': stages}
    summary_path = out_dir / 'pipeline_summary.json'
    project.write_json(summary_path, payload)
    payload['summary_file'] = str(summary_path)
    _emit(payload, as_json=args.json, text_lines=_pipeline_lines(stages, status, base_dir))
    return 0 if status == 'passed' else 1


SCHEMA_PATH = './.ballance/route.schema.json'  # where a project keeps its editor schema


def _refresh_schema(path: Path) -> Path:
    """Write the route schema there, unless it already holds this toolkit's."""
    text = json.dumps(route_schema(), indent=2) + '\n'
    if not path.is_file() or path.read_text(encoding='utf-8') != text:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text, encoding='utf-8')
    return path


def _configure_schema(parser: argparse.ArgumentParser) -> None:
    parser.add_argument('-o', '--out', type=Path, help='Write it here (default: print it)')


def _run_schema(args: argparse.Namespace) -> int:
    if args.out is None:
        print(json.dumps(route_schema(), indent=2))
        return 0
    print(f'wrote {_refresh_schema(args.out)}')
    return 0


def _pipeline_manifest(path: Path) -> Path:
    manifest = path / 'pipeline.json' if path.is_dir() else path
    if not manifest.is_file():
        raise FileNotFoundError(
            f'{manifest} not found; `ballance new <folder>` makes a project with one'
        )
    return manifest


def _shown(path: str | Path, base: Path) -> str:
    """path relative to base where it is inside it: both resolved, since on
    Windows only a resolved path carries its drive."""
    try:
        return str(Path(path).resolve().relative_to(Path(base).resolve()))
    except ValueError:
        return str(path)


def _pipeline_lines(stages: dict[str, Any], status: str, base: Path) -> list[str]:
    """One line per stage of a pipeline run, with what to look at."""
    lines: list[str] = []
    for name, stage in stages.items():
        if name == 'build':
            detail = _shown(stage['dir'], base)
            if stage.get('warnings'):
                count = stage['warnings']
                detail += f" ({count} warning{'s' if count != 1 else ''}, printed above)"
        elif name == 'pack':
            detail = (
                f"{_shown(stage['output'], base)} ({stage['size_bytes'] // 1024} KB, "
                f"{stage['errors']} errors, {stage['warnings']} warnings)"
            )
        elif name == 'preview':
            files = stage.get('files') or {}
            shown = [_shown(path, base) for path in files.values()]
            detail = ', '.join(shown) or _shown(stage['dir'], base)
        elif name == 'plan':
            detail = _shown(stage['route'], base)
        else:
            detail = str(stage.get('status') or stage.get('verdict') or 'done')
        lines.append(f'{name:8s} {detail}')
        if name == 'pack':
            lines.extend(_finding_lines(stage, indent=' ' * 9))
        for reason in stage.get('reasons', ()) if isinstance(stage, dict) else ():
            lines.append(f'{"":9s}review: {reason}')
    lines.append(f'pipeline: {status}')
    return lines


def _configure_camera(parser: argparse.ArgumentParser) -> None:
    parser.add_argument('source', type=Path, help='Input .nmo file or built project folder')
    parser.add_argument('--nmo', help='Path to nmo CLI (default: $NMO)')
    parser.add_argument('--game', type=Path, help='Ballance installation directory (optional textures for POV sheets)')
    parser.add_argument(
        '--trace', type=Path, help='Check recorded ball positions from a steer.csv or run folder'
    )
    parser.add_argument('--step', type=float, default=2.5, help='Route sampling interval in world units')
    parser.add_argument('--pov-out', type=Path, default=None, help='Render 2x2 InGameCam player-POV sheets for top hotspots')
    parser.add_argument('--pov-top', type=int, default=3, help='Maximum hotspot POV sheets to render (default: 3)')
    parser.add_argument('--strict', action='store_true', help='Fail on any partial single-direction occlusion')
    parser.add_argument('--json', action='store_true')


def _run_camera(args: argparse.Namespace) -> int:
    source = args.source.resolve()
    nmo = _resolve_nmo(args.nmo)
    game = _resolve_game(str(args.game) if args.game else None)
    scene = load_scene(source, nmo, hidden=True)
    route_snap = source / project.ROUTE_SNAPSHOT
    layout = (
        Layout(json.loads(route_snap.read_text(encoding='utf-8')))
        if not args.trace and source.is_dir() and route_snap.is_file()
        else None
    )
    samples = camera_samples(args.trace, source, args.step) if args.trace else None
    result = analyze_camera_occlusion(
        scene, layout=layout, sample_points=samples, sample_step=args.step, strict=args.strict
    )
    if samples:
        result['scope'] += ' Recorded centres against static geometry, without camera control.'
    pov_sheets: list[str] = []
    if args.pov_out is not None and args.pov_top > 0:
        pov_dir = args.pov_out.resolve()
        pov_dir.mkdir(parents=True, exist_ok=True)
        for idx, spot in enumerate(hotspot_points(result, limit=args.pov_top), start=1):
            sheet_path = pov_dir / f'pov_{idx:02d}_{spot["kind"]}.png'
            render_camera_pov_sheet(
                scene,
                spot['position'],
                sheet_path,
                label=str(spot.get('label', '')),
                kind=str(spot.get('kind', 'hotspot')),
                details=spot.get('details'),
                heading=spot.get('heading'),
                game=game,
            )
            pov_sheets.append(str(sheet_path))
        result['pov_sheets'] = pov_sheets

    per_dir = ', '.join(
        f'{d}:{info["occluded_samples"]}/{info["samples"]}'
        for d, info in result['per_direction'].items()
    )
    lines = [
        f'camera occlusion: {result["status"]} '
        f'({result["samples_tested"]} samples, {result["occluded_samples"]} occluded, '
        f'{result["blind_spots"]} 4-way blind spots, {result["forced_switches"]} forced switches, '
        f'{result["lookahead_blocked_samples"]} lookahead blocked, '
        f'{result["head_on_only_samples"]} head-on only; {per_dir})'
    ]
    for finding in result['findings'][:10]:
        lines.append(
            f'  {finding["severity"]}: {finding["kind"]} at {tuple(finding["position"])} '
            f'({finding["label"]}) blocked={finding["occluded_directions"]} '
            f'clear={finding["clear_directions"]}'
        )
    for fs in result['forced_switch_findings'][:6]:
        lines.append(
            f'  error: forced_switch [{fs["chain_id"]}] -> {tuple(fs["position"])} '
            f'{fs["from_clear_directions"]} -> {fs["to_clear_directions"]} '
            f'blocked_by={fs["blocking_occluders"]}'
        )
    for sug in result['suggestions'][:4]:
        if sug.get('recommended_actions'):
            lines.append(f'  fix ({sug["occluder"]}): {sug["recommended_actions"][0]}')
    for sp in pov_sheets:
        lines.append(f'  pov sheet: {sp}')
    _emit(result, as_json=args.json, text_lines=lines)
    return 0 if result['status'] != 'failed' else 1


def _configure_shadow_check(parser: argparse.ArgumentParser) -> None:
    parser.add_argument('level', type=Path, help='Target .nmo level file to verify')
    parser.add_argument('--game', type=Path, help='Ballance installation directory (default: $BALLANCE)')
    parser.add_argument('--nmo', help='Path to nmo CLI (default: $NMO)')
    parser.add_argument('--frame', type=int, default=400, help='Headless shot frame number (default: 400)')
    parser.add_argument('--compare-old', type=Path, default=None, help='Optional unfixed old .nmo for 3-way regression')
    parser.add_argument('--upper-y', type=float, default=None, help='Optional explicit upper deck height to probe')
    parser.add_argument('--disable-shadows', action='store_true', help='Positive-control check: disable shadow system (must fail)')
    parser.add_argument('--diff-out', type=Path, default=None, help='Output PNG (or directory with --compare-old)')
    parser.add_argument('--json', action='store_true')


def _run_shadow_check(args: argparse.Namespace) -> int:
    game = _resolve_game(str(args.game) if args.game else None)
    if game is None:
        raise ValueError('shadow-check requires --game or $BALLANCE')
    nmo = _resolve_nmo(args.nmo)
    if args.compare_old is not None:
        result = compare_shadow_regression(
            args.compare_old,
            args.level,
            nmo,
            game,
            frame=args.frame,
            upper_deck_y=args.upper_y,
            diff_dir=args.diff_out,
        )
        lines = [
            f'shadow regression: {result["status"]} '
            f'(old_bleed_caught={result["old_bleed_caught"]}, '
            f'new_clean_passed={result["new_clean_passed"]}, '
            f'shadow_off_caught={result["shadow_off_caught"]})'
        ]
    else:
        result = verify_shadow_render(
            args.level,
            nmo,
            game,
            frame=args.frame,
            upper_deck_y=args.upper_y,
            disable_shadow_system=args.disable_shadows,
            diff_out=args.diff_out,
        )
        lines = [
            f'shadow check: {result["status"]} '
            f'(active_px={result["active_shadow"]["changed_pixels"]}, '
            f'bleed_px={result["upper_bleed"]["changed_pixels"]}, '
            f'codes={result["codes"]})'
        ]
        lines.extend(f'  {msg}' for msg in result['messages'])
    _emit(result, as_json=args.json, text_lines=lines)
    return 0 if result['status'] == 'passed' else 1


def _configure_preview(parser: argparse.ArgumentParser) -> None:
    parser.add_argument('source', type=Path, help='Input .nmo file or built project folder')
    parser.add_argument('-o', '--out', type=Path, required=True, help='Output preview directory')
    parser.add_argument('--game', type=Path, help='Ballance installation directory (default: $BALLANCE)')
    parser.add_argument('--nmo', help='Path to nmo CLI (default: $NMO)')
    parser.add_argument('--yaw', type=float, default=35.0)
    parser.add_argument('--pitch', type=float, default=38.0)
    parser.add_argument('--scale', type=float, default=None)
    parser.add_argument('--max-width', type=int, default=1280)
    parser.add_argument('--iso-4way', action='store_true', help='Also render 4-direction isometric sheet')
    parser.add_argument(
        '--camera-overlay',
        dest='camera_overlay',
        action='store_true',
        default=True,
        help='Overlay 4-way camera occlusion markers (enabled by default)',
    )
    parser.add_argument(
        '--no-camera-overlay',
        dest='camera_overlay',
        action='store_false',
        help='Disable camera occlusion analysis and markers',
    )
    parser.add_argument('--pov-top', type=int, default=0, help='Render top-K 2x2 InGameCam POV sheets into preview dir')
    parser.add_argument('--trace', type=Path, default=None, help='Optional verified ball trajectory CSV to overlay on overview')
    parser.add_argument('--headless-frames', default=None, help='Comma-separated frames to render via --headless --shot (needs --game)')
    parser.add_argument('--json', action='store_true')


def _run_preview(args: argparse.Namespace) -> int:
    source = args.source.resolve()
    game = _resolve_game(str(args.game) if args.game else None)
    nmo = _resolve_nmo(args.nmo)

    partial_pts: list[list[float]] = []
    blind_pts: list[list[float]] = []
    camera_summary: dict[str, Any] | None = None
    cam_rep: dict[str, Any] | None = None
    full_scene = None
    if args.camera_overlay or args.pov_top > 0:
        full_scene = load_scene(source, nmo, hidden=True)
        route_snap = source / project.ROUTE_SNAPSHOT
        layout = (
            Layout(json.loads(route_snap.read_text(encoding='utf-8')))
            if source.is_dir() and route_snap.is_file()
            else None
        )
        cam_rep = analyze_camera_occlusion(full_scene, layout=layout)
        if args.camera_overlay:
            partial_pts = cam_rep['partial_occlusion_positions']
            blind_pts = cam_rep['blind_spot_positions']
        camera_summary = {
            'status': cam_rep['status'],
            'samples_tested': cam_rep['samples_tested'],
            'occluded_samples': cam_rep['occluded_samples'],
            'blind_spots': cam_rep['blind_spots'],
            'forced_switches': cam_rep['forced_switches'],
            'lookahead_blocked_samples': cam_rep['lookahead_blocked_samples'],
            'head_on_only_samples': cam_rep['head_on_only_samples'],
            'top_suggestions': cam_rep['suggestions'][:3],
        }

    manifest = render_preview_bundle(
        source,
        args.out,
        nmo,
        game=game,
        yaw=args.yaw,
        pitch=args.pitch,
        scale=args.scale,
        max_width=args.max_width,
        include_iso_4way=args.iso_4way,
        partial_occlusion_points=partial_pts,
        blind_spot_points=blind_pts,
        trace_csv=args.trace,
    )
    if camera_summary is not None:
        manifest['camera_occlusion'] = camera_summary
    if args.pov_top > 0 and cam_rep is not None and full_scene is not None:
        for idx, spot in enumerate(hotspot_points(cam_rep, limit=args.pov_top), start=1):
            pov_path = args.out.resolve() / f'pov_{idx:02d}_{spot["kind"]}.png'
            render_camera_pov_sheet(
                full_scene,
                spot['position'],
                pov_path,
                label=str(spot.get('label', '')),
                kind=str(spot.get('kind', 'hotspot')),
                details=spot.get('details'),
                heading=spot.get('heading'),
                game=game,
            )
            manifest['files'][f'pov_{idx:02d}'] = str(pov_path)

    if args.headless_frames:
        if game is None:
            raise ValueError('--headless-frames requires --game or $BALLANCE')
        frames = [int(tok.strip()) for tok in args.headless_frames.split(',') if tok.strip()]
        level_nmo = source if source.is_file() else project.pack(source, nmo)
        shots: list[dict[str, Any]] = []
        for frame_no in frames:
            shot_path = args.out.resolve() / f'headless_f{frame_no}.png'
            meta = render_headless_shot(level_nmo, nmo, game, shot_path, frame=frame_no)
            prov = evidence.capture(
                source,
                'headless-preview-shot',
                {'frame': frame_no, 'game': str(game)},
                [p for p in (level_nmo, Path(nmo.executable)) if p.is_file()],
            )
            evidence.attach(shot_path, prov)
            manifest['files'][f'headless_f{frame_no}'] = str(shot_path)
            shots.append(meta)
        manifest['headless_shots'] = shots

    manifest_path = Path(manifest['manifest'])
    manifest_path.write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')
    _emit(
        manifest,
        as_json=args.json,
        text_lines=[f'rendered {len(manifest["files"])} preview(s) -> {args.out.resolve()}'],
    )
    return 0


def _configure_doctor(parser: argparse.ArgumentParser) -> None:
    parser.add_argument('--nmo', help='Path to nmo CLI (default: $NMO)')
    parser.add_argument('--game', type=Path, help='Ballance installation directory (default: $BALLANCE)')
    parser.add_argument('--elements', type=Path, help='Extracted native elements folder (default: $BALLANCE_ELEMENTS_DIR)')
    parser.add_argument(
        '--fix', action='store_true',
        help='Save the nmo CLI and game found into your settings and extract the game meshes',
    )
    parser.add_argument('--json', action='store_true')


def _run_doctor(args: argparse.Namespace) -> int:
    nmo = _resolve_nmo(args.nmo)
    exe_resolved = shutil.which(nmo.executable) or (
        str(Path(nmo.executable).resolve()) if Path(nmo.executable).is_file() else None
    )
    nmo_ok = exe_resolved is not None
    native_lib = discover_library(exe_resolved or nmo.executable) if nmo_ok else None
    data_dir = discover_data_dir(exe_resolved or nmo.executable)
    pool_ok = supports_checkpoint_pool(nmo) if nmo_ok else False
    view_ok = has_view(nmo) if nmo_ok else False

    game = _resolve_game(str(args.game) if args.game else None)
    found_game = None
    if game is None:  # look where the game is usually installed
        game = found_game = studio.find_game()
    game_ok = bool(game and studio.is_game(game))
    fixed: list[str] = []
    saved = {key for _name, _path, values in config.layers() for key in values}
    if args.fix:
        if nmo_ok and 'nmo' not in saved:
            written = studio.set_setting('nmo', exe_resolved, project=False)
            fixed.append(f'nmo = {exe_resolved} -> {written}')
        if game_ok and 'game' not in saved:
            written = studio.set_setting('game', str(game), project=False)
            fixed.append(f'game = {game} -> {written}')
    elem_raw = args.elements or (
        Path(os.environ['BALLANCE_ELEMENTS_DIR']) if os.environ.get('BALLANCE_ELEMENTS_DIR') else None
    )
    if elem_raw is None and game_ok:
        cached = config.game_cache_dir(game, 'elements')
        if args.fix and nmo_ok and not (cached / 'resource_index.json').is_file():
            cached_elements(game, nmo, log=lambda line: print(line, file=sys.stderr))
            fixed.append(f'game meshes extracted into {cached}')
        elem_raw = cached
    elem_path = elem_raw.resolve() if elem_raw is not None else None
    elem_ok = bool(elem_path and (elem_path / 'resource_index.json').is_file())

    hints: list[str] = []
    if not nmo_ok:
        hints.append('Point at a libnmo build: `ballance config set nmo /path/to/build/cli/nmo`.')
    if nmo_ok and native_lib is None:
        hints.append('Build libnmo with -DNMO_BUILD_SHARED=ON so the in-process native bridge activates (10x faster verify/load).')
    if nmo_ok and not pool_ok:
        hints.append('Build a checkpoints-enabled nmo (-DNMO_ENABLE_CHECKPOINTS=ON) to unlock multi-worker solve/fuzz pools.')
    if nmo_ok and not view_ok:
        hints.append(
            'Build libnmo with -DNMO_VIEWER=ON (needs SDL3) for `ballance play` and'
            ' `ballance dev --play` windows.'
        )
    if not game_ok:
        hints.append(
            "Point at the game (the folder holding '3D Entities') for play, previews and the "
            "game's meshes: `ballance config set game /path/to/Ballance`."
        )
    if found_game is not None and not args.fix:
        hints.append(f'Found the game at {found_game}; `ballance doctor --fix` saves it.')
    if game_ok and not elem_ok:
        hints.append(
            'Run `ballance doctor --fix` to extract the game meshes once'
            ' (a first build does it too).'
        )
    if not args.fix and ((nmo_ok and 'nmo' not in saved) or (game_ok and 'game' not in saved)):
        hints.append(
            'Run `ballance doctor --fix` to save what was found,'
            ' so no variables are needed next time.'
        )

    status = 'error' if not nmo_ok else ('ready' if (game_ok and elem_ok and pool_ok) else 'partial')
    payload = {
        'status': status,
        'python': sys.version.split()[0],
        'nmo_cli': {'ok': nmo_ok, 'path': exe_resolved},
        'nmo_native_bridge': {'ok': native_lib is not None, 'library': str(native_lib) if native_lib else None},
        'checkpoint_pool': {'ok': pool_ok},
        'play_window': {'ok': view_ok},
        'nmo_data_dir': {'ok': data_dir is not None, 'path': str(data_dir) if data_dir else None},
        'game_dir': {'ok': game_ok, 'path': str(game) if game else None},
        'elements_dir': {'ok': elem_ok, 'path': str(elem_path) if elem_path else None},
        'settings': str(config.user_config_path()),
        'fixed': fixed,
        'hints': hints,
    }
    lines = [
        f'doctor: {status} (python={payload["python"]})',
        f'  nmo CLI:        {"OK" if nmo_ok else "MISSING"} ({exe_resolved or nmo.executable})',
        f'  native bridge:  {"OK" if native_lib else "CLI fallback"} ({native_lib or "no shared libnmo"})',
        f'  checkpoint pool:{"OK" if pool_ok else "OFF (fork fallback)"}',
        f'  play window:    {"OK" if view_ok else "OFF (no NMO_VIEWER)"}',
        f'  data dir:       {"OK" if data_dir else "MISSING"} ({data_dir or "unset"})',
        f'  game dir:       {"OK" if game_ok else "UNSET"} ({game or "unset"})',
        f'  elements dir:   {"OK" if elem_ok else "UNSET"} ({elem_path or "unset"})',
    ]
    lines.extend(f'  fixed: {f}' for f in fixed)
    lines.extend(f'  hint: {h}' for h in hints)
    if status != 'error':
        lines.append('  next: `ballance new my-level`, then `ballance dev` inside it')
    _emit(payload, as_json=args.json, text_lines=lines)
    return 0 if status != 'error' else 1


def _configure_init(parser: argparse.ArgumentParser) -> None:
    parser.add_argument('dir', type=Path, help='Target project folder to scaffold')
    parser.add_argument(
        '--template',
        choices=('route', 'graph', 'room'),
        default='route',
        help='Starter template: route.json, level_graph.json, or room-puzzle route.json',
    )
    parser.add_argument('--name', default=None, help='Level name (default: folder name)')
    parser.add_argument('--elements', default=None, help='Optional relative/absolute elements dir for pipeline.json')
    parser.add_argument('--force', action='store_true', help='Overwrite existing template files')
    parser.add_argument('--json', action='store_true')


def _run_init(args: argparse.Namespace) -> int:
    target_dir = args.dir.resolve()
    target_dir.mkdir(parents=True, exist_ok=True)
    level_name = str(args.name or target_dir.name)
    written: list[str] = []

    def _write_if_allowed(path: Path, data: dict[str, Any]) -> None:
        if path.exists() and not args.force:
            raise FileExistsError(f'{path} already exists (pass --force to overwrite)')
        project.write_json(path, data)
        written.append(str(path))

    pipe_spec: dict[str, Any] = {
        'name': level_name,
        'out': 'build',
        'pack': {'out': f'{level_name}.nmo'},
        'verify': {'strict': False},
        'camera': {'step': 2.5, 'pov_top': 2},
        'preview': {'out': 'preview', 'iso_4way': False},
    }
    if args.elements:
        pipe_spec['elements'] = args.elements

    if args.template == 'route':
        route_doc = {
            '$schema': SCHEMA_PATH,
            'schema_version': 1,
            'name': level_name,
            'start': {'x': 0.0, 'z': 0.0, 'heading': '+x'},
            'sectors': [
                [{'road': 25, 'railings': 'both'}],
                [{'road': 25, 'railings': 'both'}],
            ],
        }
        _write_if_allowed(target_dir / 'route.json', route_doc)
        pipe_spec['route'] = 'route.json'
    elif args.template == 'graph':
        graph_doc = {
            'schema_version': 1,
            'name': level_name,
            'start': {'x': 0.0, 'z': 0.0, 'heading': '+x'},
            'decks': [{'id': 0, 'y': 0.0}, {'id': 1, 'y': 15.0}],
            'nodes': [
                {'id': 'start', 'sector': 1, 'deck': 0, 'kind': 'start', 'order': 0},
                {'id': 'hub_a', 'sector': 1, 'deck': 0, 'kind': 'hub', 'order': 1, 'area': [20, 20]},
                {'id': 'cp_1', 'sector': 2, 'deck': 0, 'kind': 'checkpoint', 'order': 2},
                {'id': 'goal', 'sector': 2, 'deck': 0, 'kind': 'goal', 'order': 3},
            ],
            'edges': [
                {'id': 'e_start_hub', 'from': 'start', 'to': 'hub_a', 'sector': 1, 'role': 'main', 'kind': 'road', 'priority': 1, 'params': {'length': 20}},
                {'id': 'e_hub_cp', 'from': 'hub_a', 'to': 'cp_1', 'sector': 1, 'role': 'main', 'kind': 'road', 'priority': 2, 'params': {'length': 20}},
                {'id': 'e_cp_goal', 'from': 'cp_1', 'to': 'goal', 'sector': 2, 'role': 'main', 'kind': 'road', 'priority': 3, 'params': {'length': 20}},
            ],
        }
        _write_if_allowed(target_dir / 'level_graph.json', graph_doc)
        pipe_spec['graph'] = 'level_graph.json'
    else:
        room_route = {
            '$schema': SCHEMA_PATH,
            'schema_version': 1,
            'name': level_name,
            'start': {'x': 0.0, 'z': 0.0, 'heading': '+x'},
            'sectors': [
                [
                    {'road': 10},
                    {
                        'id': 'vault_room',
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
                            'boxes': [{'id': 'box_01', 'tile': 't1'}],
                        },
                    },
                    {'road': 10},
                ]
            ],
        }
        _write_if_allowed(target_dir / 'route.json', room_route)
        pipe_spec['route'] = 'route.json'

    _write_if_allowed(target_dir / 'pipeline.json', pipe_spec)
    if 'route' in pipe_spec:
        written.append(str(_refresh_schema(target_dir / SCHEMA_PATH)))
    ignore = target_dir / '.gitignore'
    if not ignore.exists():
        ignore.write_text(f"{pipe_spec['out']}/\n", encoding='utf-8')
        written.append(str(ignore))
    payload = {'dir': str(target_dir), 'template': args.template, 'name': level_name, 'files': written}
    source = pipe_spec.get('route') or pipe_spec.get('graph')
    packed = f"{pipe_spec['out']}/{pipe_spec['pack']['out']}"
    _emit(payload, as_json=args.json, text_lines=[
        f'created {args.template} project {level_name} in {target_dir}',
        f'  edit {source}; pipeline.json says what each build runs',
        'next:',
        f'  cd {target_dir}',
        f'  ballance dev --try      rebuild on every save, write {packed}, play it through',
        '  ballance pieces         what a route can lay; `ballance pieces NAME` for one',
        f'  ballance install {packed}   put it in the game',
    ])
    return 0


def _write_verified_route_json(
    out_path: Path,
    *,
    strategy: str,
    run_input: dict[str, Any],
    commands: list[str],
    opening: list[str],
    replay: dict[str, Any],
    objective: dict[str, Any],
) -> None:
    payload = {
        'schema_version': 2,
        'objective': objective,
        'strategy': strategy,
        'run_input': run_input,
        'opening': list(opening),
        'commands': list(commands),
        'replay_verified': True,
        'replay': replay,
    }
    out_path.parent.mkdir(parents=True, exist_ok=True)
    project.write_json(out_path, payload)


def _load_verified_route_input(route_path: Path, opening_len: int) -> tuple[list[str], str | None]:
    """Load commands from a verified route JSON or a legacy `.ctl` text route file."""
    path = Path(route_path).resolve()
    if not path.is_file():
        raise ValueError(f'route file not found: {path}')
    if path.suffix.lower() == '.json':
        doc = json.loads(path.read_text(encoding='utf-8'))
        if not isinstance(doc, dict) or not isinstance(doc.get('commands'), list):
            raise ValueError(f'invalid route JSON (expected object with "commands" list): {path}')
        if doc.get('replay_verified') is not True:
            raise ValueError(
                f'refusing to refine unverified route JSON {path} (replay_verified must be true)'
            )
        expected_sha = (doc.get('run_input') or {}).get('nmo_sha256')
        return [str(c) for c in doc['commands']], str(expected_sha) if expected_sha else None
    lines = [line for line in path.read_text(encoding='utf-8').splitlines() if line.strip()]
    if len(lines) <= opening_len + 1:
        raise ValueError(f'legacy .ctl route has no post-opening commands: {path}')
    return lines[opening_len:-1], None


def _configure_solve(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        'source',
        nargs='?',
        type=Path,
        default=None,
        help='Level to solve: a project folder or any .nmo file (not with --level)',
    )
    parser.add_argument(
        '--level',
        type=int,
        default=None,
        help='An original level by number, 1..13 (mutually exclusive with SOURCE)',
    )
    parser.add_argument('--game', type=Path, help='Ballance installation directory (default: $BALLANCE)')
    parser.add_argument('--nmo', help='Path to nmo CLI (default: $NMO)')
    parser.add_argument(
        '--backend',
        choices=('auto', 'pool', 'fork'),
        default='auto',
        help='Simulation backend (default: auto; explicit pool fails rather than downgrading)',
    )
    parser.add_argument('--workers', type=int, default=1, help='Checkpoint pool workers (default: 1)')
    parser.add_argument(
        '--budget',
        type=int,
        default=None,
        help='Maximum nodes for bounded goal search (default: 240)',
    )
    parser.add_argument(
        '--max-frames',
        type=int,
        default=None,
        help='Absolute frame limit for bounded goal search (default: 3600)',
    )
    parser.add_argument('--step-frames', type=int, default=None, help='Action step frames (default: 20)')
    parser.add_argument('--sector', type=int, default=1, help='Starting sector (default: 1)')
    parser.add_argument(
        '--last', type=int, default=None, help='Optional ending sector for sector search'
    )
    parser.add_argument('--tries', type=int, default=None, help='Max tries per sector for mechanism search (default: 20000)')
    parser.add_argument(
        '--seeds', type=int, default=1, help='Parallel seeds per sector (default: 1)'
    )
    parser.add_argument(
        '--sector-beam', type=int, default=1, help='Sector frontier beam width (default: 1)'
    )
    parser.add_argument('--quick', action='store_true', help='Skip shorten/sure/race passes')
    parser.add_argument(
        '--ball',
        default=None,
        choices=('Wood', 'Stone', 'Paper'),
        help='Starting ball (default: route_sectors.json, an original\'s AllLevel, else Wood)',
    )
    parser.add_argument('--route-out', type=Path, default=None, help='Write verified command route JSON on PASS')
    parser.add_argument('--trace-csv', type=Path, default=None, help='Write verified per-frame replay CSV (frame,x,y,z,speed,ball) on PASS')
    parser.add_argument('--benchmark', action='store_true', help='Run single-room checkpoint-pool throughput benchmark instead')
    parser.add_argument('--bench-workers', default='1,4', help='Comma-separated worker counts for --benchmark')
    parser.add_argument('--json', action='store_true')


def _run_solve(args: argparse.Namespace) -> int:
    if (args.source is None) == (args.level is None):
        raise ValueError('solve requires exactly one of SOURCE or --level N (they are mutually exclusive)')
    game = _resolve_game(str(args.game) if args.game else None)
    if game is None:
        raise ValueError('solve requires --game or $BALLANCE')
    nmo = _resolve_nmo(args.nmo)
    source_in: int | Path = int(args.level) if args.level is not None else args.source.resolve()
    run_input = resolve_run_input(
        source_in,
        nmo,
        game,
        sector=args.sector,
        ball=args.ball,
        outputs=(args.trace_csv, args.route_out),
    )

    if args.trace_csv or args.route_out:
        check_output_paths(run_input.protected_paths(), args.trace_csv, args.route_out, game=game)

    if args.benchmark:
        w_list = [int(tok.strip()) for tok in args.bench_workers.split(',') if tok.strip()]
        result = benchmark_room_solver_throughput(
            nmo,
            run_input.game,
            run_input.level_nmo,
            workers_list=w_list,
            step_frames=20 if args.step_frames is None else args.step_frames,
            sector=run_input.sector,
            ball=run_input.ball,
            run_input=run_input,
        )
        lines = [f'solver benchmark: {run_input.level_nmo.name}']
        for run in result['runs']:
            lines.append(
                f'  pool={run["workers"]}: {run["frames_per_sec"]} frames/s, '
                f'{run["nodes_per_sec"]} nodes/s, restore_med={run["median_restore_us"]}us, '
                f'speedup={run["speedup_vs_first"]}x'
            )
        _emit(result, as_json=args.json, text_lines=lines)
        return 0

    sector_options = None
    if (
        args.last is not None
        or args.tries is not None
        or args.quick
        or args.seeds != 1
        or args.sector_beam != 1
    ):
        sector_options = SectorSearch(
            tries=20000 if args.tries is None else args.tries,
            last=args.last,
            seeds=max(1, args.seeds),
            beam=max(1, args.sector_beam),
            quick=args.quick,
        )
    result = solve_level(
        run_input,
        nmo,
        run_input.game,
        workers=args.workers,
        backend=args.backend,
        sector_search=sector_options,
        node_budget=args.budget,
        max_frames=args.max_frames,
        step_frames=args.step_frames,
        trace_csv=args.trace_csv,
    )
    if result['status'] == 'passed' and args.route_out is not None:
        _write_verified_route_json(
            args.route_out.resolve(),
            strategy=result['strategy'],
            run_input=result['run_input'],
            commands=result['commands'],
            opening=result['opening'],
            replay=result['replay'],
            objective=result['objective'],
        )
    result['route_file'] = (
        str(args.route_out.resolve()) if args.route_out and result['status'] == 'passed' else None
    )
    if 'node_budget' in result:
        detail = f'{result["nodes_expanded"]}/{result["node_budget"]} nodes'
    elif 'goal_nodes_expanded' in result:
        detail = (
            f'{result["goal_nodes_expanded"]} goal nodes, {result["tries_per_sector"]} tries/sector'
        )
    else:
        detail = f'sectors={result["sectors_passed"]}'
    _emit(
        result,
        as_json=args.json,
        text_lines=[
            f'solve ({result["strategy"]}): {result["verdict"]} '
            f'({detail}, {result["solve_seconds"]}s, replay_verified={bool((result.get("replay") or {}).get("replay_verified"))})'
        ],
    )
    return 0 if result['status'] == 'passed' else 1


def _configure_refine(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        'source',
        nargs='?',
        type=Path,
        default=None,
        help='Project folder or .nmo file (mutually exclusive with --level)',
    )
    parser.add_argument(
        '--level',
        type=int,
        default=None,
        help='An original level by number, 1..13 (mutually exclusive with SOURCE)',
    )
    parser.add_argument(
        '--route',
        type=Path,
        required=True,
        help='Already-verified route JSON (from `solve --route-out`) or legacy `.ctl` route file',
    )
    parser.add_argument('--game', type=Path, help='Ballance installation directory (default: $BALLANCE)')
    parser.add_argument('--nmo', help='Path to nmo CLI (default: $NMO)')
    parser.add_argument('--passes', type=int, default=1, help='Frame-by-frame refinement passes (default: 1)')
    parser.add_argument('--beam', type=int, default=2, help='Refiner beam width (default: 2)')
    parser.add_argument('--multiscale', action='store_true', help='Use multiscale hold schedule (8->4->2->1f)')
    parser.add_argument(
        '--diagonal',
        action=argparse.BooleanOptionalAction,
        default=True,
        help='Allow dual-key diagonal arrow masks in Refiner (default: on)',
    )
    parser.add_argument(
        '--backend',
        choices=('auto', 'pool', 'fork'),
        default='auto',
        help='Simulation backend (default: auto; explicit pool fails rather than downgrading)',
    )
    parser.add_argument('--workers', type=int, default=1, help='Pool workers (default: 1)')
    parser.add_argument('--sector', type=int, default=None, help='Starting sector (default: 1)')
    parser.add_argument('--ball', default=None, choices=('Wood', 'Stone', 'Paper'))
    parser.add_argument('--route-out', type=Path, default=None, help='Write refined verified command route JSON')
    parser.add_argument('--trace-csv', type=Path, default=None, help='Write verified per-frame replay CSV')
    parser.add_argument('--json', action='store_true')


def _run_refine(args: argparse.Namespace) -> int:
    if (args.source is None) == (args.level is None):
        raise ValueError('refine requires exactly one of SOURCE or --level N (they are mutually exclusive)')
    if args.passes < 1 or args.beam < 1:
        raise ValueError('--passes and --beam must be positive')
    game = _resolve_game(str(args.game) if args.game else None)
    if game is None:
        raise ValueError('refine requires --game or $BALLANCE')
    nmo = _resolve_nmo(args.nmo)
    source_in: int | Path = int(args.level) if args.level is not None else args.source.resolve()
    doc = (
        json.loads(args.route.read_text(encoding='utf-8'))
        if args.route.suffix.lower() == '.json'
        else {}
    )
    saved = doc.get('run_input', {})
    sector = args.sector if args.sector is not None else saved.get('sector', 1)
    run_input = resolve_run_input(
        source_in,
        nmo,
        game,
        sector=sector,
        ball=args.ball or saved.get('ball'),
        outputs=(args.trace_csv, args.route_out),
    )
    check_output_paths(
        [*run_input.protected_paths(), args.route], args.trace_csv, args.route_out, game=game
    )
    objective = doc.get('objective')
    if objective is None:
        verified_state = doc.get('replay', {})
        legacy_goals = []
        if doc.get('strategy') == 'semantic_hierarchical':
            legacy_goals = derive_semantic_subgoals(
                run_input.load_semantics(),
                route_points=run_input.load_route_points(),
                start_sector=sector,
            )
            if not legacy_goals or [g.subgoal_id for g in legacy_goals] != verified_state.get(
                'completed_subgoals'
            ):
                raise ValueError(
                    'cannot reconstruct the legacy semantic objective; export again with solve'
                )
        objective = dict(
            subgoals=[g.to_dict() for g in legacy_goals],
            require_finish=verified_state.get('finished', True),
            min_checkpoints=0,
        )
    goals = [SemanticSubgoal(**entry) for entry in objective['subgoals']]
    require_finish = bool(objective['require_finish'])
    min_cp = int(objective['min_checkpoints'])
    eff_backend = resolve_backend(nmo, args.backend)
    eff_workers = max(1, int(args.workers)) if eff_backend == 'pool' else 1

    with tempfile.TemporaryDirectory(prefix='cli-refine-') as td:
        work = Path(td)
        probe = Sim.start(
            nmo,
            run_input.game,
            run_input.level_nmo,
            work / 'probe',
            sector=run_input.sector,
            ball=run_input.ball,
            backend=eff_backend,
            workers=1,
            run_input=run_input,
        )
        try:
            opening = list(probe.opening)
        finally:
            probe.close()

        commands, expected_sha = _load_verified_route_input(args.route, len(opening))
        if expected_sha is not None and expected_sha != run_input.nmo_sha256:
            raise ValueError(
                f'route JSON digest mismatch ({expected_sha[:12]} != {run_input.nmo_sha256[:12]})'
            )

        def _start(trace: Path | None = None) -> Sim:
            return Sim.start(
                nmo,
                run_input.game,
                run_input.level_nmo,
                work / 'run',
                sector=run_input.sector,
                ball=run_input.ball,
                trace=trace,
                backend='fork' if trace else eff_backend,
                workers=1 if trace else eff_workers,
                run_input=run_input,
            )

        def verify(cmds: list[str], trace: Path | None = None) -> dict[str, Any]:
            return replay_commands_fresh_world(
                nmo,
                run_input.game,
                run_input.level_nmo,
                cmds,
                sector=sector,
                ball=run_input.ball,
                run_input=run_input,
                subgoals=goals,
                require_finish=require_finish,
                min_checkpoints=min_cp,
                trace_csv=trace,
                expected_sha256=run_input.nmo_sha256,
            )

        meta = run_input.to_metadata_dict()
        for key in ('sector', 'ball', 'input_sha256', 'harness_sha256'):
            if saved.get(key) is not None and saved[key] != meta[key]:
                raise ValueError(f'route input differs in {key}')
        if not require_finish and not goals and not min_cp:
            if not doc.get('replay', {}).get('checkpoints'):
                raise ValueError('partial route lacks a checkpoint objective')
            # Older retail records contain the absolute event counter.
            min_cp = int(doc['replay']['checkpoints']) - probe.state.checkpoints
            if min_cp <= 0:
                raise ValueError('partial route lacks a new checkpoint')
            objective['min_checkpoints'] = min_cp
        original = list(commands)
        original_replay = verify(original)
        if not original_replay['replay_verified']:
            raise ValueError(f'input route failed independent replay: {original_replay["reasons"]}')
        guide_commands = list(commands)
        saved_guide_spans = None
        hold_schedule = (8, 4, 2, 1) if args.multiscale else (8, 4)
        final_frame: int | None = None
        t0 = time.perf_counter()
        for idx_pass in range(args.passes):
            if not require_finish:
                # A checkpoint or authored goal can be optimized without assuming a level finish.
                for index in reversed(range(len(commands))):
                    candidate = commands[:index] + commands[index + 1 :]
                    checked = verify(candidate)
                    if checked['replay_verified'] and checked['final_frame'] < (
                        final_frame or original_replay['final_frame']
                    ):
                        commands, final_frame = candidate, checked['final_frame']
                continue
            hold = hold_schedule[min(idx_pass, len(hold_schedule) - 1)]
            refiner = Refiner(
                _start,
                commands,
                work,
                log=(lambda _msg: None) if args.json else (lambda msg: print(msg, file=sys.stderr)),
                hold=hold,
                beam=args.beam,
                guide_commands=guide_commands if idx_pass > 0 else None,
                multiscale=args.multiscale,
                diagonal=args.diagonal,
                guide_spans=saved_guide_spans if idx_pass > 0 else None,
            )
            refined, frame = refiner.run()
            if saved_guide_spans is None and refiner.steer_guides and refiner.guide_spans:
                saved_guide_spans = refiner.guide_spans
            if frame is not None and refined == commands and args.multiscale:
                polished, p_frame = refiner.polish(commands, frame)
                if p_frame is not None and p_frame < frame:
                    refined, frame = polished, p_frame
            if frame is None:
                raise ValueError('refinement input route did not reach the level finish')
            commands = refined
            final_frame = frame
        elapsed_s = round(time.perf_counter() - t0, 3)

        run_input.verify_pinned_digest()
        replay_dict = verify(commands)
        if (
            not replay_dict['replay_verified']
            or (final_frame is not None and replay_dict['final_frame'] != final_frame)
            or replay_dict['final_frame'] > original_replay['final_frame']
        ):
            commands = original
            replay_dict = original_replay
        if args.trace_csv is not None:
            replay_dict = verify(commands, args.trace_csv)
        verified = replay_dict['replay_verified']
        if verified and args.route_out is not None:
            _write_verified_route_json(
                args.route_out.resolve(),
                strategy='autoplay_refiner',
                run_input=run_input.to_metadata_dict(),
                commands=commands,
                opening=opening,
                replay=replay_dict,
                objective=objective,
            )

    payload = {
        'status': 'passed' if verified else 'failed',
        'verdict': 'PASS' if verified else 'REPLAY_MISMATCH',
        'strategy': 'autoplay_refiner',
        'level': str(run_input.level_nmo),
        'nmo_sha256': run_input.nmo_sha256,
        'backend': eff_backend,
        'workers': eff_workers,
        'run_input': run_input.to_metadata_dict(),
        'passes': args.passes,
        'beam': args.beam,
        'final_frame': replay_dict['final_frame'],
        'refine_seconds': elapsed_s,
        'commands': commands,
        'replay': replay_dict,
        'route_file': str(args.route_out.resolve())
        if (verified and args.route_out is not None)
        else None,
    }
    _emit(
        payload,
        as_json=args.json,
        text_lines=[
            f'refine: {payload["verdict"]} (frame={payload["final_frame"]}, '
            f'{elapsed_s}s, replay_verified={verified})'
        ],
    )
    return 0 if verified else 1


def _configure_fuzz(parser: argparse.ArgumentParser) -> None:
    parser.add_argument('source', type=Path, help='Project folder (with gameplay_semantics.json) or .nmo file')
    parser.add_argument('--game', type=Path, help='Ballance installation directory (default: $BALLANCE)')
    parser.add_argument('--nmo', help='Path to nmo CLI (default: $NMO)')
    parser.add_argument('--seed', type=int, default=1, help='Deterministic RNG seed (default: 1)')
    parser.add_argument('--episodes', type=int, default=24, help='Adversarial fuzz episodes (default: 24)')
    parser.add_argument('--steps', type=int, default=6, help='Steps per episode (default: 6)')
    parser.add_argument('--step-frames', type=int, default=35, help='Frames per step (default: 35)')
    parser.add_argument(
        '--backend',
        choices=('auto', 'pool', 'fork'),
        default='auto',
        help='Simulation backend (default: auto; explicit pool fails rather than downgrading)',
    )
    parser.add_argument('--workers', type=int, default=1, help='Checkpoint pool workers (default: 1)')
    parser.add_argument('--sector', type=int, default=1)
    parser.add_argument('--ball', default=None, choices=('Wood', 'Stone', 'Paper'))
    parser.add_argument('--json', action='store_true')


def _run_fuzz(args: argparse.Namespace) -> int:
    game = _resolve_game(str(args.game) if args.game else None)
    if game is None:
        raise ValueError('fuzz requires --game or $BALLANCE')
    nmo = _resolve_nmo(args.nmo)
    result = fuzz_anti_cheese(
        args.source.resolve(),
        nmo,
        game,
        seed=args.seed,
        episodes=args.episodes,
        steps_per_episode=args.steps,
        step_frames=args.step_frames,
        workers=args.workers,
        backend=args.backend,
        sector=args.sector,
        ball=args.ball,
    )
    lines = [
        f'fuzz: {result["verdict"]} (seed={result["seed"]}, episodes={result["episodes_run"]}, '
        f'breaches={len(result["breaches"])})'
    ]
    for b in result['breaches']:
        lines.append(
            f'  BREACHED {b["invariant_id"]} @ frame {b["frame"]} pos={b["position"]} '
            f'cmds={b["commands"]}'
        )
    _emit(result, as_json=args.json, text_lines=lines)
    return 0 if result['status'] != 'failed' else 1


def _configure_config(parser: argparse.ArgumentParser) -> None:
    actions = parser.add_subparsers(dest='action')
    actions.add_parser('show', help='Each setting and where it came from (the default)')
    actions.add_parser('path', help='Print the user settings file')
    for name, help_text in (('set', 'Save a setting'), ('unset', 'Remove a saved setting')):
        action = actions.add_parser(name, help=help_text)
        action.add_argument('key', choices=tuple(config.BY_KEY))
        if name == 'set':
            action.add_argument('value')
        action.add_argument(
            '--project', action='store_true',
            help=f'Change ./{config.PROJECT_FILE} instead of the user settings',
        )
    parser.add_argument('--json', action='store_true')


def _run_config(args: argparse.Namespace) -> int:
    action = args.action or 'show'
    if action == 'path':
        print(config.user_config_path())
        return 0
    if action in ('set', 'unset'):
        written = studio.set_setting(args.key, getattr(args, 'value', None), project=args.project)
        print(f'{action} {args.key} in {written}')
        return 0
    payload = {
        key: {'value': value, 'source': source}
        for key, (value, source) in config.resolved().items()
    }
    _emit(payload, as_json=args.json, text_lines=studio.config_lines())
    return 0


def _configure_install(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        'level', type=Path, nargs='?',
        help="A packed .nmo, or a project folder (its pipeline's packed level)",
    )
    parser.add_argument(
        '--slot', type=int, help='Replace original level N (1-13), keeping it as .orig'
    )
    parser.add_argument(
        '--name', help='Name in the mod loader maps folder (default: the file name)'
    )
    parser.add_argument('--restore', type=int, metavar='N', help='Put original level N back')
    parser.add_argument('--game', type=Path, help='Ballance installation (default: your settings)')
    parser.add_argument('--nmo', help='Path to nmo CLI (default: your settings)')
    parser.add_argument('--json', action='store_true')


def _packed_level(path: Path) -> Path:
    if path.is_file():
        return path
    manifest = _pipeline_manifest(path)
    spec = json.loads(manifest.read_text(encoding='utf-8'))
    pack = spec.get('pack')
    if not pack:
        raise ValueError(f'{manifest} packs no level; add "pack": {{"out": "<name>.nmo"}}')
    name = pack.get('out', 'Level_01.NMO') if isinstance(pack, dict) else 'Level_01.NMO'
    packed = manifest.parent / spec['out'] / name
    if not packed.is_file():
        raise FileNotFoundError(
            f'{packed} is not built yet; run `ballance pipeline` or `ballance dev`'
        )
    return packed


def _run_install(args: argparse.Namespace) -> int:
    game = _resolve_game(str(args.game) if args.game else None)
    if game is None:
        raise ValueError('no game set: pass --game or `ballance config set game /path/to/Ballance`')
    if args.restore is not None:
        result = studio.restore_level(game, args.restore)
        _emit(result, as_json=args.json, text_lines=[
            f"restored {result['restored']}" if result['restored'] else result['note']
        ])
        return 0
    if args.level is None:
        raise ValueError('name a packed level or project folder to install (or --restore N)')
    level = _packed_level(args.level)
    if args.slot is not None and not os.environ.get('BALLANCE_ELEMENTS_DIR'):
        # the cached meshes come from the original levels: take them before one is replaced
        with contextlib.suppress(OSError, RuntimeError, ValueError):
            cached_elements(
                game, _resolve_nmo(args.nmo), log=lambda line: print(line, file=sys.stderr)
            )
    result = studio.install_level(level, game, slot=args.slot, name=args.name)
    lines = [f"installed {level.name} as {result['installed']}"]
    if result['mode'] == 'slot':
        lines.append(f'  `ballance install --restore {args.slot}` puts the original back')
    _emit(result, as_json=args.json, text_lines=lines)
    return 0


def _configure_dev(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        'project', type=Path, nargs='?', default=Path('.'),
        help='Project folder or its pipeline.json (default: here)',
    )
    parser.add_argument(
        '--play', action='store_true',
        help='Play the level in a window, restarted after each build',
    )
    parser.add_argument('--once', action='store_true', help='Build once and stop')
    parser.add_argument(
        '--interval', type=float, default=0.5, help='Seconds between looks for changes'
    )
    parser.add_argument('--nmo', help='Path to nmo CLI (default: your settings)')
    parser.add_argument('--game', type=Path, help='Ballance installation (default: your settings)')
    parser.add_argument(
        '--no-serve', dest='serve', action='store_false',
        help='Serve no live preview page',
    )
    parser.add_argument(
        '--port', type=int, default=8765,
        help='Port of the live preview page (default: 8765, else a free one)',
    )
    parser.add_argument(
        '--open', action='store_true', help='Open the live preview page in a browser'
    )
    parser.add_argument(
        '--try', dest='trial', action='store_true',
        help='Have the autopilot play each build through and say how it went (as `ballance try`)',
    )


def _configure_completion(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        'shell', nargs='?', choices=('zsh', 'bash', 'powershell'),
        help='Print the completion script for this shell (none: say how to install it)',
    )


def _run_completion(args: argparse.Namespace) -> int:
    from . import completion

    if args.shell is None:
        if os.name == 'nt':
            shell = 'powershell'
        else:
            shell = Path(os.environ.get('SHELL', 'zsh')).name
            shell = shell if shell in completion.SHELLS else 'zsh'
        print(f'Tab completion for {shell}: run once, and again after updating the toolkit\n')
        print(completion.INSTALL[shell])
        return 0
    sys.stdout.write(completion.SHELLS[args.shell](completion.commands()))
    return 0


def _configure_try(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        'level', nargs='?', type=Path, default=Path('.'),
        help="A project folder, or the folder a level was built in (default: here)",
    )
    parser.add_argument('--sector', type=int, default=1, help='Start at this sector')
    parser.add_argument('--nmo', help='Path to nmo CLI (default: your settings)')
    parser.add_argument('--game', type=Path, help='Ballance installation (default: your settings)')
    parser.add_argument('--json', action='store_true', help='Print the trial as JSON')


def _built_level(path: Path) -> Path:
    """The folder a project's level is built in, or path itself when it is one."""
    if (path / 'route_points.json').is_file():
        return path
    manifest = _pipeline_manifest(path).resolve()
    spec = json.loads(manifest.read_text(encoding='utf-8'))
    return (manifest.parent / spec.get('out', 'build') / 'project').resolve()


def _run_try(args: argparse.Namespace) -> int:
    from . import trial

    project = _built_level(args.level)
    nmo = _resolve_nmo(args.nmo).executable
    game = _resolve_game(str(args.game) if args.game else None)
    reason = trial.unavailable(project, nmo, game)
    if reason:
        raise ValueError(reason)
    found = trial.run_trial(project, nmo, game, args.sector)
    if args.json:
        print(json.dumps({key: value for key, value in found.items() if key != 'path'}, indent=2))
    else:
        print('\n'.join(trial.trial_lines(found)))
    return 0 if found['finished'] else 1


class _Tee(io.TextIOBase):
    """Writes to a stream and keeps what was written."""

    def __init__(self, stream) -> None:
        self.stream, self.kept = stream, io.StringIO()

    def write(self, text: str) -> int:
        self.kept.write(text)
        return self.stream.write(text)

    def flush(self) -> None:
        self.stream.flush()


def _interrupt(_signum, _frame) -> None:
    raise KeyboardInterrupt


def _run_dev(args: argparse.Namespace) -> int:
    manifest = _pipeline_manifest(args.project).resolve()
    base = manifest.parent
    spec = json.loads(manifest.read_text(encoding='utf-8'))
    out_dir = (base / spec.get('out', 'build')).resolve()
    run_args = argparse.Namespace(manifest=manifest, nmo=args.nmo, game=args.game, json=False)
    player: subprocess.Popen | None = None
    live = server = None
    if args.serve and not args.once:
        from . import live as live_preview

        planned = out_dir / 'planned_route.json'
        route = (base / spec['route']).resolve() if spec.get('route') else planned
        live = live_preview.LivePreview(
            route,
            out_dir / 'project',
            _resolve_game(str(args.game) if args.game else None),
            name=str(spec.get('name') or base.name),
        )
        server, address = live_preview.serve(live, args.port)
        print(f'live preview: {address}', flush=True)
        if args.open:
            webbrowser.open(address)
    if args.play:
        nmo = _resolve_nmo(args.nmo)
        if not has_view(nmo):
            raise ValueError(
                f'{nmo.executable} cannot open a window: build libnmo with -DNMO_VIEWER=ON'
                ' (needs SDL3) and point at it with `ballance config set nmo ...`'
            )
        if _resolve_game(str(args.game) if args.game else None) is None:
            raise ValueError('--play needs the game: `ballance config set game /path/to/Ballance`')

    def build() -> bool:
        shown = _shown(manifest, Path.cwd().resolve())
        print(f'[{time.strftime("%H:%M:%S")}] building {shown}', flush=True)
        started = time.monotonic()
        if live is not None:
            live.building()
        tee = _Tee(sys.stdout)
        try:
            with contextlib.redirect_stdout(tee):
                _run_pipeline(run_args)
        except Exception as exc:  # a broken edit: report it and keep watching
            print(f'error: {exc}', file=sys.stderr, flush=True)
            if live is not None:
                live.failed(str(exc))
            return False
        print(f'  built in {time.monotonic() - started:.1f} s', flush=True)
        if live is not None:
            try:
                live.built(tee.kept.getvalue().splitlines())
            except Exception as exc:  # the level built; only its picture did not
                print(f'warning: live preview: {exc}', file=sys.stderr, flush=True)
                live.failed(f'the level built, but its preview could not be drawn: {exc}')
        if args.trial:
            try_build()
        return True

    def try_build() -> None:
        from . import trial

        project = out_dir / 'project'
        nmo = _resolve_nmo(args.nmo).executable
        game = _resolve_game(str(args.game) if args.game else None)
        reason = trial.unavailable(project, nmo, game)
        if reason:
            print(f'trial: {reason}', flush=True)
            return
        print('trial: the autopilot is playing it through...', flush=True)
        try:
            found = trial.run_trial(project, nmo, game)
        except (RuntimeError, ValueError, OSError) as exc:
            print(f'trial: the run stopped: {exc}', file=sys.stderr, flush=True)
            return
        print('\n'.join(trial.trial_lines(found)), flush=True)
        if live is not None:
            live.tried()

    def play() -> subprocess.Popen:
        studio.stop_player(player)
        command = [sys.executable, '-m', 'ballance', 'play', str(out_dir / 'project')]
        if args.game:
            command += ['--game', str(args.game)]
        if args.nmo:
            command += ['--nmo', str(args.nmo)]
        return studio.start_player(command)

    seen = studio.snapshot(base, (out_dir,))
    if build() and args.play:
        player = play()
    if args.once:
        return 0
    print(f'watching {base} for changes (Ctrl+C to stop)', flush=True)
    previous = signal.signal(signal.SIGTERM, _interrupt) if hasattr(signal, 'SIGTERM') else None
    try:
        while True:
            time.sleep(args.interval)
            now = studio.snapshot(base, (out_dir,))
            if now == seen:
                continue
            time.sleep(0.2)  # let an editor finish writing
            now = studio.snapshot(base, (out_dir,))
            names = [_shown(path, base) for path in studio.changed(seen, now)]
            seen = now
            print(f'changed: {", ".join(names[:5])}{" ..." if len(names) > 5 else ""}', flush=True)
            if build() and args.play:
                player = play()
    except KeyboardInterrupt:
        return 0
    finally:
        studio.stop_player(player)
        if server is not None:
            server.shutdown()
        if previous is not None:
            signal.signal(signal.SIGTERM, previous)


_LEVEL_HELP = 'An original level number (1-13), a .nmo file or a project folder'


def _level_file(text: str, game: Path | None) -> tuple[Path, int | None]:
    """A LEVEL argument as a level file: an original's number, a .nmo, or a project folder."""
    text = str(text)
    if text.isdigit():
        if game is None:
            raise ValueError(
                f'level {text} is an original level: set the game with --game or '
                '`ballance config set game /path/to/Ballance`'
            )
        path = studio.level_slot(game, int(text))
        original = path.with_name(path.name + '.orig')
        return (original if original.is_file() else path), int(text)
    path = Path(text)
    if not path.exists():
        raise FileNotFoundError(f'{path} does not exist')
    return _packed_level(path), None


def _add_level_arguments(parser: argparse.ArgumentParser) -> None:
    parser.add_argument('level', help=_LEVEL_HELP)
    parser.add_argument('--game', type=Path, help='Ballance installation (default: your settings)')
    parser.add_argument('--nmo', help='Path to nmo CLI (default: your settings)')


def _configure_connect(parser):
    add_extensions(parser)
    parser.add_argument('route', type=Path)
    parser.add_argument('--from', dest='source', required=True, help='Later named area')
    parser.add_argument('--to', dest='target', required=True, help='Earlier named area')
    parser.add_argument('--id', dest='edge_id', required=True)
    for flag in ('--side', '--target-side'):
        parser.add_argument(flag, choices=('straight', 'left', 'right'))
    parser.add_argument('--max-expansions', type=int, default=1200, help='Budget per port pair')
    parser.add_argument('--out', type=Path, help='New route file. Omit to preview only.')


def _run_connect(args):
    from .plan.returns import plan_return

    load_extensions(args.extension)

    candidate, summary = plan_return(
        json.loads(args.route.read_text(encoding='utf-8')), args.source, args.target,
        edge_id=args.edge_id, side=args.side, target_side=args.target_side,
        max_expansions=args.max_expansions,
    )
    if args.out:
        with args.out.open('x', encoding='utf-8') as out:
            json.dump(candidate, out, indent=2, ensure_ascii=False)
            out.write('\n')
    print(json.dumps(summary, ensure_ascii=False))
    return 0


def _configure_client(parser):
    parser.add_argument('level', type=Path, help='Packed .nmo to test in the isolated client')
    parser.add_argument('--game', help='Installed game folder')
    parser.add_argument('--nmo', help='Path to nmo CLI for validation')
    parser.add_argument('--wine', help='Wine executable. Uses a disposable prefix.')
    parser.add_argument(
        '--ballanced', type=Path, help='Native Ballanced runtime with BML+ (or BALLANCED_ROOT)'
    )
    parser.add_argument('--seconds', type=int, default=25)
    parser.add_argument('--original', action='store_true', help='Use the saved Player.exe.orig')
    parser.add_argument(
        '--direct', action='store_true',
        help='Windows Player only. Ballanced automatically uses BML+ map load.',
    )
    parser.add_argument('--control', action='store_true', help='Also run installed Level 1')
    parser.add_argument('--review', action='store_true', help='Record play observations')
    parser.add_argument('--json', action='store_true')


def _run_client(args):
    from .verify.player import player_smoke

    game = _resolve_game(args.game)
    runtime = args.ballanced or os.environ.get('BALLANCED_ROOT')
    if not game and runtime and not (args.wine or args.original):
        game = Path(runtime).expanduser()
    if not game:
        raise ValueError('Set BALLANCE or pass --game')
    from .verify.player import review_play

    if args.review and not sys.stdin.isatty():
        raise ValueError('--review requires an interactive terminal')
    nmo = _resolve_nmo(args.nmo)
    options = dict(
        wine=args.wine, seconds=args.seconds, direct=args.direct, original=args.original,
        ballanced=args.ballanced,
    )

    def run(level):
        if args.review:
            print(f'Test {level.name}. Check controls, shadows and respawn.', file=sys.stderr)
        report = player_smoke(game, level, nmo, **options)
        if args.review and report['status'] == 'review':
            def observe(question):
                print(question, '[y/n/skip]', file=sys.stderr, flush=True)
                return sys.stdin.readline().strip().lower()

            review_play(report, observe)
        return report

    control = run(game / '3D Entities/Level/Level_01.NMO') if args.control else None
    result = run(args.level)
    if control:
        result['control'] = control
        result['target_status'] = result['status']
        if control['status'] == 'failed':
            result['status'] = 'failed'
        elif control['status'] == 'review' and result['status'] == 'passed':
            result['status'] = 'review'
    print(json.dumps(result, ensure_ascii=False, indent=None if args.json else 2))
    return {'review': 3, 'failed': 1, 'passed': 0}[result['status']]


def _configure_audit(parser):
    parser.add_argument(
        'source', type=Path, help='Built folder, .nmo, or route.json for a logic-only check'
    )
    parser.add_argument(
        '--route', type=Path, help='Use surface_checks and progression from this route.json'
    )
    parser.add_argument('--nmo', help='Path to nmo CLI for packed geometry')
    parser.add_argument('--json', action='store_true')


def _run_audit(args):
    source = args.source
    logic = source.suffix.lower() == '.json' and source.is_file()
    route_path = args.route or (source if logic else source / project.ROUTE_SNAPSHOT)
    route = {}
    if args.route or route_path.is_file():
        route = json.loads(route_path.read_text(encoding='utf-8'))
        if not isinstance(route, dict):
            raise ValueError('Expected a route JSON object')
    result = {}
    if 'progression' in route:
        sectors = len(route['sectors']) if 'sectors' in route else None
        result['progression'] = analyze_progression(route['progression'], sectors=sectors)
    if not logic:
        scene = load_scene(
            source, _resolve_nmo(args.nmo) if source.is_file() else None, hidden=True
        )
        result['surfaces'] = inspect_surfaces(
            scene, route.get('surface_checks'), props=route.get('props', [])
        )
    if not result:
        raise ValueError('Logic-only check requires route.progression')
    _emit(result, as_json=args.json)
    return int(any(r['status'] not in ('passed', 'review') for r in result.values()))


def _configure_trace(parser):
    parser.add_argument(
        'source', type=Path, help='steer.csv or run folder with optional result.json'
    )
    parser.add_argument(
        '--compare', type=Path, help='Reference trace, aligned by exact frame number'
    )
    parser.add_argument('--html', type=Path, help='Create an offline, interactive replay timeline')
    parser.add_argument('--camera', type=Path, help='Overlay static camera checks for this level')
    parser.add_argument(
        '--step', type=float, default=2.5, help='Camera sample spacing in game units'
    )
    parser.add_argument('--nmo', help='Path to nmo CLI for packed geometry')
    parser.add_argument(
        '--body', action='append', default=[], help='Body to overlay from motion.csv (repeatable)'
    )
    parser.add_argument(
        '--minimum', type=float, default=4, help='Minimum uninterrupted span in seconds'
    )
    parser.add_argument('--frame-ms', type=float, help='Override the fixed step in milliseconds')
    parser.add_argument(
        '--tolerance', type=float, default=0.1, help='First divergence distance in game units'
    )
    parser.add_argument('--json', action='store_true')


def _run_trace(args):
    options = {} if args.frame_ms is None else {'frame_ms': args.frame_ms}
    if args.camera:
        options.update(
            camera_scene=load_scene(args.camera, _resolve_nmo(args.nmo), hidden=True),
            camera_level=args.camera,
            step=args.step,
        )
    report = inspect_trace(
        args.source,
        compare=args.compare,
        html=args.html,
        bodies=args.body,
        minimum=args.minimum,
        tolerance=args.tolerance,
        **options,
    )
    lines = [
        f'{report["samples"]} samples, {report["seconds"]} s, '
        f'{report["trace_gaps"]} gaps, {report["input_changes"]} input changes'
    ]
    lines.extend(
        f'{s["start"]}–{s["end"]}  {s["seconds"]} s  {s["kind"]} {s["keys"]}'
        for s in report['spans'][:10]
    )
    if args.compare:
        lines.append(f'First divergence: {report["comparison"]["first_divergence"]}')
    if args.camera:
        cam = report['camera']
        lines.append(
            f'Static camera: {cam["blind_spots"]} four-way blind samples '
            f'out of {cam["samples_tested"]}, {cam["forced_switches"]} forced switches'
        )
    if args.html:
        lines.append(str(args.html))
    _emit(report, as_json=args.json, text_lines=lines)
    return 0


def _configure_history(parser):
    parser.add_argument('folder', type=Path, help='Built project with a .history directory')
    parser.add_argument(
        '--keep', type=int, default=2, help='Recent snapshots to leave alone (default 2)'
    )
    parser.add_argument(
        '--archive', type=Path, help='Write and verify a new ZIP outside the project'
    )
    parser.add_argument(
        '--prune', action='store_true', help='Remove only verified archived snapshots'
    )
    parser.add_argument('--json', action='store_true')


def _run_history(args):
    result = compact_history(args.folder, keep=args.keep, archive=args.archive, prune=args.prune)
    _emit(result, as_json=args.json)
    return 0


def _configure_info(parser: argparse.ArgumentParser) -> None:
    _add_level_arguments(parser)
    parser.add_argument('--json', action='store_true')


def _run_info(args: argparse.Namespace) -> int:
    game = _resolve_game(str(args.game) if args.game else None)
    path, original = _level_file(args.level, game)
    summary = level_summary(path, _resolve_nmo(args.nmo), game=game)
    start = retail_start_ball(original) if original is not None else None
    summary['start_ball'] = start
    _emit(summary, as_json=args.json, text_lines=summary_lines(summary, start))
    return 0


def _configure_textures(parser: argparse.ArgumentParser) -> None:
    _add_level_arguments(parser)
    parser.add_argument(
        '--export', type=Path, metavar='DIR', help='Write every texture as a PNG here'
    )
    parser.add_argument(
        '--set', action='append', default=[], metavar='NAME=IMAGE',
        help='Replace a texture with an image (repeatable); needs -o',
    )
    parser.add_argument(
        '-o', '--out', type=Path, help='Where the level with replaced textures goes'
    )
    parser.add_argument('--json', action='store_true')


def _run_textures(args: argparse.Namespace) -> int:
    game = _resolve_game(str(args.game) if args.game else None)
    path, _original = _level_file(args.level, game)
    nmo = _resolve_nmo(args.nmo)
    if args.set:
        if args.out is None:
            raise ValueError('--set writes a new level: name it with -o')
        if args.out.resolve() == path.resolve():
            raise ValueError('-o must differ from the level read')
        images: dict[str, Path] = {}
        for item in args.set:
            name, sep, image = item.partition('=')
            if not sep or not name or not image:
                raise ValueError(f'--set takes NAME=IMAGE, not {item!r}')
            images[name] = Path(image)
        written = studio.replace_textures(path, nmo, images, args.out)
        _emit(
            {'out': str(written), 'replaced': sorted(images)},
            as_json=args.json,
            text_lines=[f'wrote {written} with {len(images)} textures replaced'],
        )
        return 0
    if args.export is not None:
        exported = studio.export_textures(path, nmo, args.export, game)
        missing = [item['name'] for item in exported if item['png'] is None]
        lines = [f'wrote {len(exported) - len(missing)} textures to {args.export}']
        if missing:
            lines.append(
                f'  not found (no game folder, or the game lacks them): {", ".join(missing)}'
            )
        _emit(exported, as_json=args.json, text_lines=lines)
        return 0
    found = level_textures(path, nmo, game)
    width = max((len(t['name']) for t in found), default=4)
    lines = []
    for t in found:
        if t['embedded']:
            where = f"in the file, {t['width']}x{t['height']}"
        else:
            where = t['file'] or '?'
            if t['in_game'] is False:
                where += '  MISSING from the game'
        lines.append(f"{t['name']:{width}s}  {where}")
    _emit(found, as_json=args.json, text_lines=lines or ['no textures'])
    return 0


def _configure_pieces(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        'name', nargs='?',
        help='A piece to describe: its kind, module or title (e.g. road, P_Modul_03, lift)',
    )
    parser.add_argument(
        '--gallery', type=Path, metavar='DIR',
        help='Build every example, draw it and write DIR/index.html',
    )
    parser.add_argument(
        '--open', action='store_true', help='Open the gallery page when it is written'
    )
    parser.add_argument('--game', type=Path, default=None, help='Ballance folder (default: saved)')
    parser.add_argument('--elements', type=Path, default=None, help='Game meshes (default: cached)')
    parser.add_argument('--nmo', default=None, help='nmo CLI (default: saved)')
    parser.add_argument('--json', action='store_true')


def _run_pieces(args: argparse.Namespace) -> int:
    from . import gallery
    from .route import guide

    if args.gallery is not None:
        game = _resolve_game(str(args.game) if args.game else None)
        nmo = None
        with contextlib.suppress(Exception):
            nmo = _resolve_nmo(args.nmo)
        elements = _resolve_elements(args.elements, game, nmo)
        if elements is None:
            print(
                'warning: no game meshes: markers and elements are drawn as boxes', file=sys.stderr
            )
        print(f'building {len(guide.entries())} examples into {args.gallery}', file=sys.stderr)
        records = gallery.build_gallery(
            args.gallery, elements, game, log=lambda line: print(line, file=sys.stderr)
        )
        page = (args.gallery / 'index.html').resolve()
        failed = [record for record in records if record['error']]
        lines = [f'wrote {page}  ({len(records) - len(failed)} drawn, {len(failed)} failed)']
        _emit({'page': str(page), 'pieces': records}, as_json=args.json, text_lines=lines)
        if args.open:
            webbrowser.open(page.as_uri())
        return 1 if failed else 0
    if args.name:
        entry = guide.find(args.name)
        _emit(entry, as_json=args.json, text_lines=guide.entry_lines(entry))
        return 0
    lines: list[str] = []
    for group, members in guide.grouped():
        lines.append(f'{group}:')
        for entry in members:
            name = gallery.piece_name(entry)
            lines.append(f'  {name:<14} {entry["title"]:<15} {entry["summary"]}')
    lines.append(
        '`ballance pieces NAME` shows one; `ballance pieces --gallery DIR --open` draws them all.'
    )
    _emit(list(guide.entries()), as_json=args.json, text_lines=lines)
    return 0


class _EditAction(argparse.Action):
    """Keeps every edit flag in one list, in the order given."""

    def __call__(self, parser, namespace, values, option_string=None):
        ops = list(getattr(namespace, 'ops', None) or [])
        ops.append((self.dest, values))
        namespace.ops = ops


def _configure_edit(parser: argparse.ArgumentParser) -> None:
    _add_level_arguments(parser)
    parser.set_defaults(ops=[])
    edits = parser.add_argument_group('edits, applied in the order given (each repeatable)')
    edits.add_argument('--rename', action=_EditAction, metavar='OLD=NEW', help='Rename an object')
    edits.add_argument('--move', action=_EditAction, metavar='NAME=X,Y,Z', help='Move an object')
    edits.add_argument('--delete', action=_EditAction, metavar='NAME', help='Delete an object')
    edits.add_argument(
        '--sector', action=_EditAction, metavar='NAME=N',
        help="Put an element in sector N's group (out of any other sector's)",
    )
    parser.add_argument('-o', '--out', type=Path, required=True, help='Where the edited level goes')
    parser.add_argument('--json', action='store_true')


def _run_edit(args: argparse.Namespace) -> int:
    game = _resolve_game(str(args.game) if args.game else None)
    path, _original = _level_file(args.level, game)
    if args.out.resolve() == path.resolve():
        raise ValueError('-o must differ from the level read; the original is kept as it is')
    nmo = _resolve_nmo(args.nmo)
    before = set(level_summary(path, nmo, game=game)['problems'])
    done = studio.edit_level(path, nmo, args.ops, args.out)
    after = level_summary(args.out, nmo, game=game)['problems']
    new = [problem for problem in after if problem not in before]
    lines = [*done, f'wrote {args.out}']
    lines.extend(f'  new problem: {problem}' for problem in new)
    payload = {'out': str(args.out), 'done': done, 'new_problems': new}
    _emit(payload, as_json=args.json, text_lines=lines)
    return 0


for _cmd in (
    CliCommand(
        'new', 'Make a level project: a starter route and the pipeline that builds it',
        _configure_init, _run_init,
    ),
    CliCommand(
        'dev', 'Rebuild a project on every save, with a live 3D preview',
        _configure_dev, _run_dev,
    ),
    CliCommand(
        'try', 'Have the autopilot play a built level through and say where it went wrong',
        _configure_try, _run_try,
    ),
    CliCommand(
        'install', 'Put a packed level into the game, as a custom map or over an original',
        _configure_install, _run_install,
    ),
    CliCommand(
        'info', 'Summarize any level: sectors, elements, markers, textures and problems',
        _configure_info, _run_info,
    ),
    CliCommand(
        'textures', "List a level's textures, export them as PNGs, or replace some",
        _configure_textures, _run_textures,
    ),
    CliCommand(
        'pieces', 'Every piece a route can lay, with an example; --gallery draws them all',
        _configure_pieces, _run_pieces,
    ),
    CliCommand(
        'edit', 'Rename, move or delete objects, or move them between sectors, in any level',
        _configure_edit, _run_edit,
    ),
    CliCommand(
        'config', 'Show or save settings: the nmo CLI, the game, the game meshes',
        _configure_config, _run_config,
    ),
    CliCommand(
        'doctor', 'Check the nmo CLI, the game and the meshes; --fix saves what it finds',
        _configure_doctor, _run_doctor,
    ),
    CliCommand('init', 'The same as `new`', _configure_init, _run_init),
    CliCommand(
        'completion', 'Tab completion for zsh, bash or PowerShell', _configure_completion, _run_completion,
    ),
    CliCommand(
        'schema', 'Print or write the JSON Schema editors use to complete route.json',
        _configure_schema, _run_schema,
    ),
    CliCommand(
        'connect', 'Plan a return road between sectors', _configure_connect, _run_connect,
    ),
    CliCommand(
        'client', 'Check native Ballanced + BML+ or Windows Player in a disposable copy',
        _configure_client, _run_client,
    ),
    CliCommand(
        'audit', 'Inspect joints, solids, shadow receivers and puzzle states',
        _configure_audit, _run_audit,
    ),
    CliCommand(
        'trace', 'Review input timing and compare recorded trajectories',
        _configure_trace, _run_trace,
    ),
    CliCommand(
        'history', 'Measure or archive earlier project builds',
        _configure_history, _run_history,
    ),
    CliCommand('catalog', "The toolkit's specs and registries", _configure_catalog, _run_catalog),
    CliCommand('plan', 'Compile level_graph.json into standard route.json', _configure_plan, _run_plan),
    CliCommand('build', 'Compile route.json into a Ballance project folder', _configure_build, _run_build),
    CliCommand('unpack', 'Unpack any level into a project folder that packs back', _configure_unpack, _run_unpack),
    CliCommand('pack', 'Pack a project folder into a .nmo, and check it', _configure_pack, _run_pack),
    CliCommand('check', 'Check any level for what Virtools or Ballance would trip on', _configure_check, _run_check),
    CliCommand('verify', 'Run declarative verification gates on a level', _configure_verify, _run_verify),
    CliCommand(
        'compare', 'What changed between two levels, object by object', _configure_compare,
        _run_compare,
    ),
    CliCommand('camera', 'Check the camera along the route: occlusion, continuity, lookahead', _configure_camera, _run_camera),
    CliCommand('solve', 'Solve a level or project and independently replay the resulting route', _configure_solve, _run_solve),
    CliCommand('refine', 'Refine a verified route frame by frame, replaying it in a fresh world', _configure_refine, _run_refine),
    CliCommand('fuzz', 'Hunt for shortcuts with fixed seeds, confirming each in a fresh world', _configure_fuzz, _run_fuzz),
    CliCommand('shadow-check', 'Check shadows headless against a positive control', _configure_shadow_check, _run_shadow_check),
    CliCommand('preview', 'Render review pictures, with camera occlusion drawn on them', _configure_preview, _run_preview),
    CliCommand(
        'export-scene',
        'Export a level as a GLB model, with optional diagnostic layers',
        _configure_export_scene,
        _run_export_scene,
    ),
    CliCommand('pipeline', "Run a project's pipeline: plan, build, pack, verify, preview, solve, fuzz", _configure_pipeline, _run_pipeline),
):
    CLI_COMMANDS.register(_cmd.name, _cmd)


_START = """\
Build, check, play and solve Ballance levels.

start here:
  ballance doctor --fix        find libnmo and the game, and remember them
  ballance new my-level        make a level project
  ballance dev [--try]         rebuild on every save, and play each build through
  ballance try                 have the autopilot play the level and say where it went wrong
  ballance install             put the packed level into the game
  ballance info <level>        what any level holds, and what is wrong with it

A <level> is an original's number (1-13), a .nmo file or a project folder."""

# The help page lists the commands under these headings, in this order.
COMMAND_GROUPS: tuple[tuple[str, tuple[str, ...]], ...] = (
    ('make a level', ('new', 'dev', 'try', 'play', 'install', 'pieces', 'schema', 'history')),
    (
        'any level',
        ('info', 'check', 'compare', 'textures', 'edit', 'view', 'analyze', 'export-scene',
         'unpack', 'pack'),
    ),
    ('settings', ('config', 'doctor', 'completion')),
    ('autoplay', ('seek', 'autopilot', 'explore', 'learn', 'solve', 'refine')),
    (
        'pipeline and deeper checks',
        ('pipeline', 'build', 'plan', 'connect', 'verify', 'audit', 'client', 'trace', 'camera', 'preview',
         'fuzz', 'shadow-check',
         'verify-scenarios', 'verify-shortcuts', 'verify-tolerance', 'verify-native-motion',
         'verify-pool-search', 'check-evidence'),
    ),
    (
        'game data',
        ('catalog', 'resources', 'elements', 'materials', 'motion-catalog'),
    ),
)
HIDDEN_COMMANDS = ('init',)  # `new` under its old name


def _command_list(helps: dict[str, str]) -> str:
    """The help page's list of commands, by group."""
    width = max(len(name) for name in helps) + 2
    lines = []
    for title, names in COMMAND_GROUPS:
        lines.append(f'{title}:')
        lines += [f'  {name:<{width}}{helps[name]}' for name in names]
        lines.append('')
    lines.append('`ballance <command> -h` explains each command.')
    return '\n'.join(lines)


def build_parser() -> argparse.ArgumentParser:
    options: dict[str, Any] = {}
    if sys.version_info >= (3, 14):
        options['suggest_on_error'] = True
    helps = {name: command.help for name, command in CLI_COMMANDS.items()}
    helps.update({name: script.help for name, script in studio.SCRIPT_COMMANDS.items()})
    parser = argparse.ArgumentParser(
        prog='ballance',
        usage='ballance <command> [options]',
        description=_START,
        epilog=_command_list(helps),
        formatter_class=argparse.RawDescriptionHelpFormatter,
        **options,
    )
    # the commands are listed by group in the epilog, so not one by one here
    subparsers = parser.add_subparsers(
        dest='command', required=True, metavar='<command>', help=argparse.SUPPRESS
    )
    for name, command in CLI_COMMANDS.items():
        sub = subparsers.add_parser(name, description=command.help, **options)
        command.configure(sub)
        sub.set_defaults(_handler=command.handler)
    for name, script in studio.SCRIPT_COMMANDS.items():
        sub = subparsers.add_parser(name, add_help=False)
        sub.add_argument('rest', nargs=argparse.REMAINDER)
    return parser


def _tolerant_output() -> None:
    """Lets output a console or pipe cannot encode (Windows' code pages) come out
    as '?' rather than stop the command."""
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, 'reconfigure') and stream.errors == 'strict':
            with contextlib.suppress(ValueError, OSError):
                stream.reconfigure(errors='replace')


def main(argv: list[str] | None = None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    debug = bool(os.environ.get('BALLANCE_DEBUG'))
    _tolerant_output()
    try:
        config.apply()
        if argv and argv[0] in studio.SCRIPT_COMMANDS:
            return studio.run_script(argv[0], argv[1:])
        if not argv:  # the help page, which starts with what to run first
            build_parser().print_help()
            return 0
        if not argv[0].startswith('-'):
            known = [*CLI_COMMANDS, *studio.SCRIPT_COMMANDS]
            if argv[0] not in known:
                shown = [name for name in known if name not in HIDDEN_COMMANDS]
                close = difflib.get_close_matches(argv[0], shown, n=3, cutoff=0.6)
                hint = f'; did you mean {" or ".join(close)}?' if close else ''
                print(f'ballance: no command {argv[0]!r}{hint}', file=sys.stderr)
                print('`ballance -h` lists the commands', file=sys.stderr)
                return 2
        args = build_parser().parse_args(argv)
        return int(args._handler(args))
    except KeyboardInterrupt:
        return 130
    except Exception as exc:
        if debug:
            raise
        print(f'error: {exc}', file=sys.stderr)
        print('(BALLANCE_DEBUG=1 shows where it happened)', file=sys.stderr)
        return 2
