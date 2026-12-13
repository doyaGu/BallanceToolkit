"""Writing a laid-out route as a level: the folder `nmo patch apply
--project <out>/manifest.json` turns into a level file."""

from __future__ import annotations

import json
import re
import sys
from pathlib import Path

from ..core import project
from ..core.obj import MAX_MESH_VERTICES, Box, Mesh, drop_derivable_normals
from ..extract.scene import load_project
from ..game.catalog import FINISH_BALLOON_PREFERRED_BALLS
from ..game.materials import load_presets
from ..kit.pieces import block as _block_extra
from ..kit.railings import railing
from . import attachments, motions, scenery, scenery_check
from .assets import Assets, MissingMesh
from .clashes import clashes
from .dynamics import generate as generate_dynamics
from .falls import write_fall_zones
from .gameplay import compile_contracts
from .incremental import write as write_sectors
from .layout import Layout, Sector
from .manifest import (
    append_objects_to_manifest,
    build_manifest,
    level_object,
    prune_unused_floor_materials,
)
from .motion_stops import prepare as prepare_motion_stops
from .progression import analyze_progression
from .props import prepare_assets as prepare_props_assets
from .resources import describe as describe_resources
from .room_slice import compile_gameplay_semantics
from .receivers import partition_receivers
from .scripts import prepare_scripts
from .shadow_split import (
    level_shadow_receivers,
    sector_raw_fragments,
    split_sector_floors as _split_sector_floors_impl,
    write_chunked as _write_chunked_impl,
    write_tagged_chunked as _write_tagged_chunked_impl,
)
from .spaces import SCENERY_MARGIN, route_space
from .witness import compile_routes_witness

def split_sector_floors(
    sector: Sector,
    external_receivers: list[Box] | None = None,
) -> list[Mesh]:
    """Partition a sector's floors into shadow-safe, vertex-bounded chunks."""
    return _split_sector_floors_impl(
        sector,
        external_receivers=external_receivers,
        max_vertices=MAX_MESH_VERTICES,
    )


def _write_chunked(
    meshes: list[Mesh], stem: str, index: int, out: Path, max_vertices: int | None = None
) -> list[str]:
    limit = MAX_MESH_VERTICES if max_vertices is None else max_vertices
    return _write_chunked_impl(meshes, stem, index, out, max_vertices=limit)


def _write_tagged_chunked(
    items: list[tuple[list[str], Mesh]],
    stem: str,
    index: int,
    out: Path,
    max_vertices: int | None = None,
) -> tuple[list[str], dict[str, list[str]]]:
    limit = MAX_MESH_VERTICES if max_vertices is None else max_vertices
    return _write_tagged_chunked_impl(items, stem, index, out, max_vertices=limit)


def write_sector(
    sector: Sector,
    index: int,
    out: Path,
    external_receivers: list[Box] | None = None,
) -> None:
    """The sector's floors, rails, ribs, and railings, chunked to avoid vertical
    shadow overlap and respect CKMesh's 16-bit (65,535) vertex limit."""
    ext = (
        external_receivers
        if external_receivers is not None
        else getattr(sector, '_external_shadow_receivers', None)
    )
    sector.floor_files = _write_chunked(
        split_sector_floors(sector, external_receivers=ext), 'sector', index, out
    )
    sector.block_files = []
    sector.stopper_files = []
    sector.stopper_chunk_owners = {}
    sector.rail_files = []
    sector.rib_files = []
    sector.railing_files = []
    block_extras = [e for e in sector.extras if e[0] is _block_extra] + list(sector.wall_extras)
    if block_extras:
        bmesh = Mesh()
        for fn, (x, z), *rest in block_extras:
            fn(bmesh, x, z, *rest)
        if bmesh.count:
            sector.block_files = _write_chunked([bmesh], 'blocks', index, out)
    if sector.stopper_extras:
        tagged_stoppers: list[tuple[list[str], Mesh]] = []
        for owner_ids, extra in sector.stopper_extras:
            fn, (x, z), *rest = extra
            smesh = Mesh()
            fn(smesh, x, z, *rest)
            if smesh.count:
                tagged_stoppers.append((list(owner_ids), smesh))
        if tagged_stoppers:
            sector.stopper_files, sector.stopper_chunk_owners = _write_tagged_chunked(
                tagged_stoppers, 'stoppers', index, out
            )
    if sector.rails.runs:
        sector.rail_files = _write_chunked([sector.rails.build_mesh()], 'rails', index, out)
    if sector.decoration.count:
        sector.rib_files = _write_chunked([sector.decoration], 'ribs', index, out)
    if sector.railings:
        mesh = Mesh()
        for path in sector.railings:
            railing(mesh, path)
        sector.railing_files = _write_chunked([mesh], 'railings', index, out)


NAMES_A_PIECE = re.compile(r"sector (\d+)'s piece (\d+)")
WARNINGS_FILE = 'build_warnings.json'


def write_warnings(out: Path, layout: Layout, conflicts: list[str]) -> None:
    """The build's warnings with the JSON pointer of the piece each is about,
    for previews to put them on the map."""
    found = [
        {'message': message, 'pointer': pointer}
        for message, pointer in zip(layout.warnings, layout.warning_pointers)
    ]
    for message in conflicts:
        named = NAMES_A_PIECE.search(message)
        key = (int(named.group(1)), int(named.group(2))) if named else None
        found.append({'message': message, 'pointer': layout.piece_pointers.get(key)})
    (out / WARNINGS_FILE).write_text(json.dumps(found, indent=2) + '\n', encoding='utf-8')


def build(
    route: dict | Path,
    out: Path,
    elements: Path | None,
    name: str,
    *,
    incremental: bool = False,
    route_dir: Path | None = None,
    game=None,
    nmo=None,
) -> int:
    """Build in isolation and publish a complete generation, retaining history."""
    try:
        route_dir = route.resolve().parent if isinstance(route, Path) else route_dir
        request = {'source_file': str(route.resolve())} if isinstance(route, Path) else route
        with project.generation(out, request) as staged:
            if isinstance(route, Path):
                route = json.loads(route.read_text(encoding='utf-8'))
            if not isinstance(route, dict):
                raise ValueError('route must be a JSON object')
            _build(
                route,
                staged,
                elements,
                name,
                previous=out if incremental else None,
                game=game,
                nmo=nmo,
                route_dir=route_dir,
            )
    except MissingMesh as error:
        print(error, file=sys.stderr)
        return 2
    print(out / 'manifest.json')
    return 0


def _build(
    route: dict,
    out: Path,
    elements: Path | None,
    name: str,
    *,
    previous: Path | None = None,
    game=None,
    nmo=None,
    route_dir: Path | None = None,
) -> int:
    """Lays route out and writes it to out: manifest.json, the OBJ meshes it
    names, and route_points.json. With elements (a folder of the game's
    meshes, from ballance_level_elements.py) the level uses them and stands
    the scenery; without, boxes stand in. Returns an exit status."""
    out.mkdir(parents=True, exist_ok=True)
    layout = Layout(route)
    gameplay = compile_contracts(route, layout)
    if 'progression' in route:
        report = analyze_progression(route['progression'],sectors=len(layout.sectors))
        if report['status'] != 'passed':
            raise ValueError(f'Puzzle progression: {report}')

    if len(layout.sectors) < 2:
        layout.warn(
            'level has 0 checkpoints (only 1 sector); original Ballance needs at least '
            'one checkpoint for the ESC pause menu to work'
        )
    balloon_errors = layout.finish_balloon_errors()
    if balloon_errors:
        raise ValueError('; '.join(balloon_errors))
    if layout.last_ball not in FINISH_BALLOON_PREFERRED_BALLS:
        # Every original level turns the ball back to wood before the
        # balloon; paper (mass 0.2) can ride it, while stone (mass 10) is
        # rejected above because it knocks the balloon away.
        layout.warn(
            f'the ball reaches the balloon as {layout.last_ball.lower()}; '
            'the original levels always turn it back to wood first'
        )
    for message in layout.warnings:
        print(f'warning: {message}', file=sys.stderr)

    kinds = sorted(
        {kind for kind, _, _ in layout.elements} | {kind for kind, _, _, _ in layout.modules}
    )
    assets = Assets(
        out, kinds, [kind for kind, _, _, _ in layout.modules + layout.module_floors], elements
    )
    prepare_motion_stops(layout, assets)
    towers = scenery.towers(layout) if assets.game else []
    decoration = route.get('scenery', {})
    if not isinstance(decoration, dict) or set(decoration) - {
        'finish_poles',
        'omit_supports',
        'rules',
        'instances',
    }:
        raise ValueError('scenery accepts finish_poles, omit_supports, rules and instances')
    layout.resource_scenery = decoration.get('instances', [])
    attachments.authored(layout, {attachments.part_id(p): p for p in layout.parts})
    if layout.resource_scenery and not assets.game:
        layout.warn('scenery resource instances need --elements; placement checks skipped')
    rules = decoration.get('rules', {})
    if not isinstance(rules, dict) or any(
        not isinstance(k, str) or not isinstance(v, dict) for k, v in rules.items()
    ):
        raise ValueError('scenery rules must map accessory IDs to rule objects')
    if rules and not assets.game:
        layout.warn('scenery placement rules need --elements; attachment checks skipped')
    omitted = decoration.get('omit_supports', [])
    if not isinstance(omitted, list) or any(not isinstance(kind, str) for kind in omitted):
        raise ValueError('omit_supports needs a list of module support kinds')
    unknown = set(omitted) - {kind for kind, _, _, _ in layout.supports}
    if unknown:
        raise ValueError(f'unknown module support kinds: {sorted(unknown)}')
    sticks = scenery.sticks(layout, decoration.get('finish_poles')) if assets.game else []
    placements = [
        {
            'kind': kind,
            'from': position,
            'to': None,
            'action': 'omitted by design',
            'reason': 'scenery.omit_supports',
        }
        for kind, _, position, _ in layout.supports
        if kind in omitted
    ]
    layout.supports = [s for s in layout.supports if s[0] not in omitted]
    if assets.game:
        towers, layout.pillars, sticks, fitted = scenery.fit(layout, assets, towers, sticks, rules)
        placements.extend(fitted)
    (out / 'scenery_placement.json').write_text(
        json.dumps(placements, indent=2) + '\n', encoding='utf-8'
    )

    external_receivers, shadow_contexts = level_shadow_receivers(layout, assets)
    for sec, ext_for_sector in zip(layout.sectors, external_receivers):
        sec._external_shadow_receivers = ext_for_sector

    write_sectors(
        layout,
        route,
        out,
        elements,
        previous,
        write_sector,
        shadow_contexts=shadow_contexts,
    )
    presets = load_presets()
    all_shadow_boxes = [
        bb for sec in layout.sectors for _, _, bb, _ in sector_raw_fragments(sec)
    ] + [bb for ext_list in external_receivers for bb in ext_list]
    prepared_assets = prepare_props_assets(
        route,
        layout,
        out,
        presets,
        assets=assets,
        route_dir=route_dir,
        external_shadow_receivers=all_shadow_boxes,
    )
    built_props = prepared_assets.props
    if built_props:
        project.write_json(out / 'props.json', {'schema_version': 1, 'props': built_props})
    if prepared_assets.anchors:
        project.write_json(
            out / 'gltf_anchors.json',
            {'schema_version': 1, 'anchors': prepared_assets.anchors},
        )
    manifest = build_manifest(
        presets,
        assets,
        layout,
        name,
        towers,
        sticks,
        props=built_props,
        custom_materials=prepared_assets.custom_materials,
    )
    prepared_scripts = prepare_scripts(
        route,
        layout,
        out,
        manifest_objects=manifest['scenes'][0]['objects'],
    )
    if prepared_scripts.objects:
        append_objects_to_manifest(
            manifest,
            presets,
            prepared_scripts.objects,
            custom_materials=prepared_assets.custom_materials,
        )
    if prepared_scripts.vertical_corridors:
        layout.vertical_corridors.extend(prepared_scripts.vertical_corridors)
    if prepared_scripts.scripts_doc is not None:
        project.write_json(out / 'scripts.json', prepared_scripts.scripts_doc)
    if prepared_scripts.keyframes_doc is not None:
        project.write_json(out / 'script_keyframes.json', prepared_scripts.keyframes_doc)
    partition_receivers(route, manifest, out, prepared_scripts.scripts_doc)
    attachments.bind_objects(layout, manifest)
    project.write_json(out / 'resources.json', describe_resources(layout, assets, manifest))
    project.write_json(
        out / 'spatial_constraints.json',
        {
            'schema_version': 1,
            'native_assets': assets.game,
            'margin': SCENERY_MARGIN,
            'occupancy': route_space(layout).data(),
            'passages': layout.passages,
            'attachments': layout.scenery_bindings,
            'mechanisms': motions.describe(layout),
            'scope': 'Rail and ball sweeps, authored floor and landing corridors, '
            'native finish motion, scenery assemblies '
            'and attachment contacts. '
            'Native mechanism sweeps and force fields use measured recipes. '
            'Bounds are conservative; unsupported mechanisms and camera '
            'envelopes remain unmodeled.',
        },
    )
    # Touching one of these boxes is what makes the ball fall off ("Ball
    # Off"); the original fall zones are hidden.
    objects = manifest['scenes'][0]['objects']
    for index, mesh in enumerate(
        write_fall_zones(objects, out, route.get('death_zones'), layout=layout), start=1
    ):
        objects.append(
            level_object(f'Quader{index:02d}', mesh, [0, 0, 0], ['DepthTestCubes'], visible=False)
        )
    conflicts = clashes(layout, assets)
    for message in conflicts:
        print(f'warning: {message}', file=sys.stderr)
    write_warnings(out, layout, conflicts)
    prune_unused_floor_materials(manifest, out)
    derive_normals(out, manifest, assets.copied)
    (out / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n', encoding='utf-8')
    (out / 'route_points.json').write_text(json.dumps(layout.points) + '\n', encoding='utf-8')
    (out / 'route_sectors.json').write_text(
        json.dumps(layout.sector_starts) + '\n', encoding='utf-8'
    )
    (out / 'route_plan.txt').write_text(layout.plan(), encoding='utf-8')
    (out / 'source_map.json').write_text(
        json.dumps(layout.source_map(), indent=2) + '\n', encoding='utf-8'
    )
    project.write_json(out / 'connections.json', layout.connection_report())
    project.write_json(out / 'gameplay_contracts.json', gameplay)
    if layout.rooms:
        project.write_json(
            out / 'gameplay_semantics.json',
            compile_gameplay_semantics(layout, manifest),
        )
    if getattr(layout, 'has_phase2a_routes', False) or route.get('routes_witness'):
        project.write_json(
            out / 'routes_witness.json',
            compile_routes_witness(route, layout, fail_on_hazard=True),
        )
    if assets.game:
        findings = scenery_check.check(
            load_project(out, hidden=True), layout, layout.scenery_bindings
        )
        if findings:
            first = findings[0]
            raise ValueError(
                f'exported scenery failed {first.get("rule", first["kind"])}: '
                f'{first["object"]} ({len(findings)} findings)'
            )
    generate_dynamics(layout, out, game, nmo)
    project.record(out, route, layout.warnings + conflicts, assets.game)
    return 0


def derive_normals(out: Path, manifest: dict, keep: set[str]) -> list[str]:
    """Leave out the normals the game rebuilds alike from the meshes this
    build drew (see drop_derivable_normals), so the level stores less. The
    game's own meshes in keep and the meshes of objects a script names stay
    as they are. Returns the OBJs it changed."""
    objects = manifest['scenes'][0]['objects']
    owners = {obj['name']: obj for obj in objects}
    targets: set[str] = set()

    def named(node) -> None:  # every object a script document names
        if isinstance(node, str):
            if node in owners:
                targets.add(node)
        elif isinstance(node, dict):
            for value in node.values():
                named(value)
        elif isinstance(node, list):
            for value in node:
                named(value)

    for doc in ('scripts.json', 'script_graphs.json'):
        if (out / doc).is_file():
            named(json.loads((out / doc).read_text(encoding='utf-8')))
    for name in list(targets):
        of = owners.get(name, {}).get('mesh', {}).get('of')
        if of:
            targets.add(of)
    skip = set(keep) | {
        obj['mesh']['obj']
        for obj in objects
        if obj['name'] in targets and 'obj' in obj.get('mesh', {})
    }
    changed = []
    for obj in objects:
        mesh = obj.get('mesh', {}).get('obj')
        if not mesh or mesh in skip or mesh in changed or not (out / mesh).is_file():
            continue
        if drop_derivable_normals(out / mesh):
            changed.append(mesh)
    return changed


__all__ = ['build', 'derive_normals', 'split_sector_floors', 'write_sector']
