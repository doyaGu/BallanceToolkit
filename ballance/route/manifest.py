"""The project manifest of a laid-out route: its objects, groups and
materials, for `nmo patch apply --project`."""

from __future__ import annotations

from ..game.resources import resource, elements as resource_elements

from pathlib import Path

from ..core.geometry import turn_of
from ..core.obj import Mesh
from ..game.catalog import (
    FLAMES_TEXTURE,
    FLOOR_MATERIALS,
    LEVEL_GROUPS,
    RAIL_GROUPS,
    RAILING_GROUPS,
    SCENERY_MATERIALS,
    STONE_BLOCK_GROUPS,
    STONE_FLOOR_GROUPS,
    STOPPER_GROUPS,
)
from ..game.measures import FIRST_RESET_ABOVE, RESET_ABOVE, SKY_BELOW
from .assets import Assets
from .layout import Layout
from .modules import MODULE_FLOORS


def level_object(
    name: str,
    mesh: str,
    position: list[float],
    groups: list[str],
    visible: bool = True,
    turn: float = 0.0,
    mesh_of: str | None = None,
) -> dict:
    """An object of the manifest; turn is in degrees about Y (90 turns its
    X axis to -Z, CK's Y being left-handed)."""
    obj = {
        'name': name,
        'class': 'CK3dObject',
        'mesh': {'of': mesh_of} if mesh_of is not None else {'obj': mesh},
        'transform': {'position': position},
        'groups': groups,
    }
    if turn % 360:
        obj['transform']['rotation_euler_deg'] = [0, turn % 360, 0]
    if not visible:
        obj['visible'] = False
    return obj


def _append_object_with_sharing(
    objects: list[dict],
    mesh_owners: dict[str, str],
    name: str,
    mesh: str,
    position,
    groups,
    *,
    visible: bool = True,
    turn: float = 0.0,
) -> None:
    """Append an object, sharing its CKMesh unless it belongs to the Shadow group.

    Virtools TT Simple Shadow / TT RealShadowMapping mutate the receiver's
    CKMesh directly (adding the shadow channel & rewriting vertex UVs), so
    Shadow-group objects must never share a CKMesh via mesh.of.
    """
    if 'Shadow' in groups:
        objects.append(level_object(name, mesh, position, groups, visible=visible, turn=turn))
        return
    owner = mesh_owners.get(mesh)
    if owner is None:
        mesh_owners[mesh] = name
        objects.append(level_object(name, mesh, position, groups, visible=visible, turn=turn))
    else:
        objects.append(
            level_object(name, mesh, position, groups, visible=visible, turn=turn, mesh_of=owner)
        )


def _material_catalog(
    presets: list[dict], custom_materials: list[dict] | None = None
) -> tuple[dict[str, dict], list[str]]:
    by_name = {m['name']: m for m in presets}
    ordered = [m['name'] for m in presets]
    for custom in custom_materials or ():
        cname = custom['name']
        by_name[cname] = custom
        if cname not in ordered:
            ordered.append(cname)
    return by_name, ordered


class Manifest:
    """The objects and materials, gathered as the level's parts are added."""

    def __init__(self) -> None:
        self.objects: list[dict] = []
        self.materials: set[str] = set(FLOOR_MATERIALS)
        self.counts: dict[str, int] = {}
        self.mesh_owners: dict[str, str] = {}

    def add(self, name: str, mesh: str, *args, **kwargs) -> None:
        position = args[0] if len(args) >= 1 else kwargs['position']
        groups = args[1] if len(args) >= 2 else kwargs.get('groups', ())
        visible = kwargs.get('visible', True)
        turn = kwargs.get('turn', 0.0)
        _append_object_with_sharing(
            self.objects,
            self.mesh_owners,
            name,
            mesh,
            position,
            groups,
            visible=visible,
            turn=turn,
        )

    def number(self, kind: str) -> int:
        """The next number for an object of kind: 1, 2, ..."""
        self.counts[kind] = self.counts.get(kind, 0) + 1
        return self.counts[kind]


def append_objects_to_manifest(
    manifest: dict,
    presets: list[dict],
    extra_objects: list[dict],
    custom_materials: list[dict] | None = None,
) -> None:
    """Append generated prop/script objects and any required materials to an existing manifest."""
    if not extra_objects:
        return
    scene_objects = manifest['scenes'][0]['objects']
    existing = {obj['name'] for obj in scene_objects}
    mesh_owners: dict[str, str] = {}
    for obj in scene_objects:
        mesh = obj.get('mesh')
        if isinstance(mesh, dict) and mesh.get('obj') and 'Shadow' not in (obj.get('groups') or ()):
            mesh_owners.setdefault(mesh['obj'], obj['name'])

    needed_materials: set[str] = set()
    for item in extra_objects:
        name = item['name']
        if name in existing:
            raise ValueError(
                f'generated object name {name!r} collides with an existing level object'
            )
        existing.add(name)
        _append_object_with_sharing(
            scene_objects,
            mesh_owners,
            name,
            item['obj'],
            list(item['position']),
            list(item.get('groups') or ()),
            visible=bool(item.get('visible', True)),
            turn=float(item.get('turn', 0.0)),
        )
        needed_materials.update(item.get('materials') or ())

    present_materials = {m['name'] for m in manifest.get('materials', [])}
    catalog_by_name, _ = _material_catalog(presets, custom_materials)
    for mat_name in sorted(needed_materials - present_materials):
        if mat_name in catalog_by_name:
            manifest['materials'].append(catalog_by_name[mat_name])


def build_manifest(
    presets: list[dict],
    assets: Assets,
    layout: Layout,
    name: str,
    towers: list[list[float]],
    sticks: list[list[float]],
    props: list[dict] | None = None,
    custom_materials: list[dict] | None = None,
) -> dict:
    """The manifest, with materials from presets (ballance.game.materials) and custom_materials."""
    manifest = Manifest()
    _markers(manifest, assets, layout)
    _floors(manifest, assets, layout)
    _elements(manifest, assets, layout)
    _pads(manifest, assets, layout)
    if assets.has('Pillar'):
        _scenery(manifest, assets, layout, towers, sticks)
    if props:
        existing = {obj['name'] for obj in manifest.objects}
        for prop in props:
            if prop['name'] in existing:
                raise ValueError(
                    f'prop name {prop["name"]!r} collides with an existing level object'
                )
            existing.add(prop['name'])
            manifest.add(
                prop['name'],
                prop['obj'],
                prop['position'],
                prop['groups'],
                visible=prop['visible'],
                turn=prop['turn'],
            )
            manifest.materials.update(prop['materials'])
    if assets.has('SkyLayer'):
        # The cloud plane under the level, saved hidden as in all 13 original
        # levels so the game's Clouds option controls its visibility.
        x0, x1, z0, z1 = layout.bounds()
        manifest.add(
            'SkyLayer',
            assets.mesh('SkyLayer'),
            [(x0 + x1) / 2, layout.min_y() - SKY_BELOW, (z0 + z1) / 2],
            [],
            visible=False,
        )
        manifest.materials.add('SkyLayer')
    material_by_name, ordered_material_names = _material_catalog(presets, custom_materials)
    selected_materials = [
        material_by_name[mname] for mname in ordered_material_names if mname in manifest.materials
    ]
    return {
        'version': 1,
        'document': {'name': name, 'kind': 'objects'},
        'materials': selected_materials + ([] if layout.checkpoints else [FLAMES_TEXTURE]),
        # every sector's group, even one with no element in it: without
        # Sector_01 the game never sets the balloon up, and the ball falls
        # through where its planks should be
        'groups': [{'name': group} for group in LEVEL_GROUPS]
        + [{'name': f'Sector_{index:02d}'} for index in range(1, len(layout.sectors) + 1)],
        'scenes': [{'name': name, 'objects': manifest.objects}],
    }


def prune_unused_floor_materials(manifest: dict, folder: Path) -> None:
    """Drop FLOOR_MATERIALS entries not assigned to any face of any object OBJ in `folder`."""
    used: set[str] = set()
    scanned: set[str] = set()
    for scene in manifest.get('scenes') or ():
        for obj in scene.get('objects') or ():
            mat_ref = obj.get('material')
            if isinstance(mat_ref, str) and mat_ref:
                used.add(mat_ref)
            mat_map = obj.get('materials')
            if isinstance(mat_map, dict):
                for k, v in mat_map.items():
                    if isinstance(k, str) and k:
                        used.add(k)
                    if isinstance(v, str) and v:
                        used.add(v)
            elif isinstance(mat_map, list):
                for item in mat_map:
                    if isinstance(item, str) and item:
                        used.add(item)
            mesh = obj.get('mesh')
            if not isinstance(mesh, dict):
                continue
            mesh_mat = mesh.get('material')
            if isinstance(mesh_mat, str) and mesh_mat:
                used.add(mesh_mat)
            obj_rel = mesh.get('obj')
            if not obj_rel or obj_rel in scanned:
                continue
            scanned.add(obj_rel)
            obj_path = Path(obj_rel)
            if not obj_path.is_absolute():
                obj_path = folder / obj_path
            if not obj_path.is_file():
                return
            cur_mat: str | None = None
            for line in obj_path.read_text(encoding='utf-8', errors='replace').splitlines():
                if line.startswith('usemtl '):
                    cur_mat = line[7:].strip() or None
                elif line.startswith('f ') and cur_mat is not None:
                    used.add(cur_mat)
    manifest['materials'] = [
        m
        for m in manifest.get('materials', ())
        if m.get('name') not in FLOOR_MATERIALS or m.get('name') in used
    ]


def _markers(manifest: Manifest, assets: Assets, layout: Layout) -> None:
    # The turns are Level_03's, whose road runs along +X, turned with the
    # track: the start is turned 90 degrees from it; a reset point's -X looks
    # along the track.
    heading = turn_of(layout.heading)
    sx, sz = layout.start
    manifest.add(
        'PS_FourFlames_01',
        assets.mesh('PS_FourFlames'),
        [sx, layout.marker_y, sz],
        ['PS_Levelstart'],
        turn=heading - 90,
    )
    manifest.add(
        'PR_Resetpoint_01',
        assets.mesh('PR_Resetpoint'),
        [sx, layout.marker_y + FIRST_RESET_ABOVE, sz],
        ['PR_Resetpoints'],
        turn=heading + 180,
    )


def _floors(manifest: Manifest, assets: Assets, layout: Layout) -> None:
    for index, sector in enumerate(layout.sectors, start=1):
        rib_files = sector.rib_files or ([f'ribs{index}.obj'] if sector.decoration.count else [])
        for chunk_num, obj_name in enumerate(rib_files, start=1):
            rname = (
                f'Support_Ribs_{index:02d}'
                if chunk_num == 1
                else f'Support_Ribs_{index:02d}_{chunk_num:02d}'
            )
            manifest.add(rname, obj_name, [0, 0, 0], [])
            manifest.materials.add('Rail')
        floor_files = sector.floor_files or [f'sector{index}.obj']
        for chunk_num, obj_name in enumerate(floor_files, start=2):
            manifest.add(f'A{index:02d}_Floor_{chunk_num:02d}', obj_name, [0, 0, 0], STONE_FLOOR_GROUPS)
        for chunk_num, obj_name in enumerate(sector.block_files, start=1):
            manifest.add(f'A{index:02d}_Block_{chunk_num:02d}', obj_name, [0, 0, 0], STONE_BLOCK_GROUPS)
        for chunk_num, obj_name in enumerate(sector.stopper_files, start=1):
            sname = f'A{index:02d}_Stopper_{chunk_num:02d}'
            layout.native_stopper_names[(index, obj_name)] = sname
            manifest.add(
                sname,
                obj_name,
                [0, 0, 0],
                STOPPER_GROUPS,
                visible=False,
            )
            manifest.materials.add('Floor_Stopper_Wood')
        rail_files = sector.rail_files or ([f'rails{index}.obj'] if sector.rails.runs else [])
        for chunk_num, obj_name in enumerate(rail_files, start=1):
            manifest.add(f'A{index:02d}_Rail_{chunk_num:02d}', obj_name, [0, 0, 0], RAIL_GROUPS)
            manifest.materials.add('Rail')
        railing_files = sector.railing_files or (
            [f'railings{index}.obj'] if sector.railings else []
        )
        for chunk_num, obj_name in enumerate(railing_files, start=1):
            manifest.add(
                f'A{index:02d}_Railing_{chunk_num:02d}', obj_name, [0, 0, 0], RAILING_GROUPS
            )
            manifest.materials.add('Rail')
    fan_housing_groups = resource('FanHousing')['parts'][0]['groups']
    for index, (sector, position) in enumerate(layout.housings, start=1):
        manifest.add(
            f'A{sector:02d}_Floor_Modul_18_{index:02d}',
            assets.mesh('Floor_Modul_18'),
            position,
            fan_housing_groups,
        )
    if layout.housings and assets.has('Floor_Modul_18'):
        manifest.materials.update(('Modul18_Top', 'Modul18_Gitter'))
    # The checkpoints turn with the track; the balloon's planks point back
    # along it.
    for index, (marker, d) in enumerate(layout.checkpoints, start=1):
        manifest.add(
            f'PC_TwoFlames_{index:02d}',
            assets.mesh('PC_TwoFlames'),
            marker,
            ['PC_Checkpoints'],
            turn=turn_of(d),
        )
        manifest.add(
            f'PR_Resetpoint_{index + 1:02d}',
            assets.mesh('PR_Resetpoint'),
            [marker[0], marker[1] + RESET_ABOVE, marker[2]],
            ['PR_Resetpoints'],
            turn=turn_of(d) + 180,
        )
    where, d = layout.balloon
    balloon = resource('Balloon')
    marker = balloon['parts'][0]
    manifest.add(
        'PE_Balloon_01',
        assets.mesh(marker['name']),
        where,
        marker['groups'],
        turn=turn_of(d) + balloon['placement']['yaw_offset'],
    )


def _elements(manifest: Manifest, assets: Assets, layout: Layout) -> None:
    descriptions = resource_elements()
    for entry in [*layout.elements, *layout.modules]:
        kind, sector, position, *rotation = entry
        turn = rotation[0] if rotation else 0
        pose = layout.mechanism_entries.get(id(entry))
        if pose:
            sector, position, turn = pose['sector'], pose['position'], pose['yaw']
        groups = descriptions[kind][1]['parts'][0]['groups'] if kind in descriptions else [kind]
        if pose and pose.get('runtime_variant'):
            groups = [pose['runtime_variant'] if g == kind else g for g in groups]
        obj_name = f'{kind}_{manifest.number(kind):02d}'
        layout.native_element_names[id(entry)] = obj_name
        manifest.add(
            obj_name,
            assets.mesh(kind),
            position,
            [*groups, f'Sector_{sector:02d}'],
            turn=turn,
        )
    for kind, sector, position, turn in layout.module_floors:
        for floor in MODULE_FLOORS[kind]:
            if floor.support:
                continue
            name = f'A{sector:02d}_{floor.name}_{manifest.number(floor.name):02d}'
            manifest.add(
                name, assets.mesh(floor.name), position, floor.groups, visible=floor.visible, turn=turn
            )
            # a floor cut from a level brings the level's materials with it
            manifest.materials.update(_mesh_materials(assets.out / assets.mesh(floor.name)))
            if floor.visible and 'Phys_Floors' in floor.groups:
                _add_underside(manifest, assets, name, floor.name, position, turn)
    for kind, sector, position, turn in layout.supports:
        manifest.add(
            f'A{sector:02d}_{kind}_{manifest.number(kind):02d}',
            assets.mesh(kind),
            position,
            [],
            turn=turn,
        )
        manifest.materials.update(_mesh_materials(assets.out / assets.mesh(kind)))
    manifest.materials.update(f'Floor_Trafo_{kind}' for kind in layout.trafos)
    if layout.modules:
        manifest.materials.add('Floor_Stopper_Wood')


# How far below a floor's top its underside lies: the walls' depth.
UNDERSIDE_BELOW = 5.0
# The stone floors' top materials an underside is laid under; wood (logs,
# troughs, planks, walkways) is a thin shell with nothing under it.
STONE_TOPS = ('Floor_Top', 'Floor_Trafo', 'Modul01_Floor')
# Floors set into another floor that has its own underside.
NO_UNDERSIDE = {'Floor_Modul_18'}


def add_underside(
    manifest: Manifest, assets: Assets, name: str, kind: str, position, turn: float
) -> None:
    """The underside of a floor cut from a level, as an object of its own
    beside it, only seen (no physics group): the originals' floors have no
    bottom, as their camera never looks up at one, and a level that stacks
    its floors shows them open from below."""
    if kind in NO_UNDERSIDE:
        return
    under = f'{kind}_Under.obj'
    path = assets.out / under
    if not path.exists():
        if not underside_mesh(assets.out / assets.mesh(kind), path):
            return
    manifest.add(f'{name}_Under', under, position, [], turn=turn)
    manifest.materials.add('Floor_Side')


_add_underside = add_underside


def underside_mesh(source: Path, out: Path, below: float = UNDERSIDE_BELOW) -> bool:
    """Writes to out the faces of the OBJ at source that face up, moved below
    down and turned to face down, in Floor_Side; False if none face up."""
    points: list[tuple[float, float, float]] = []
    normals: list[tuple[float, float, float]] = []
    mesh = Mesh()
    material = ''
    for line in source.read_text(encoding='utf-8').splitlines():
        head, *rest = line.split() or ['']
        if head == 'usemtl':
            material = rest[0] if rest else ''
        elif head == 'v':
            points.append(tuple(float(v) for v in rest[:3]))
        elif head == 'vn':
            normals.append(tuple(float(v) for v in rest[:3]))
        elif head == 'f':
            refs = [ref.split('/') for ref in rest]

            def index(value: str, items: list) -> int:
                k = int(value)
                return len(items) + k if k < 0 else k - 1

            corners = [points[index(r[0], points)] for r in refs]
            if len(corners) < 3:
                continue
            if len(refs[0]) > 2 and refs[0][2]:
                up = sum(normals[index(r[2], normals)][1] for r in refs) / len(refs)
            else:
                a, b, c = corners[:3]
                ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
                vx, vy, vz = c[0] - a[0], c[1] - a[1], c[2] - a[2]
                nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
                nlen = (nx * nx + ny * ny + nz * nz) ** 0.5
                up = (ny / nlen) if nlen > 1e-12 else 0.0
            if up <= 0.5 or not material.startswith(STONE_TOPS):
                continue
            for k in range(1, len(corners) - 1):
                # reversed: facing down; skip triangles collapsed by snapping
                a, b, c = corners[0], corners[k + 1], corners[k]
                ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
                vx, vy, vz = c[0] - a[0], c[1] - a[1], c[2] - a[2]
                cx, cy, cz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
                if cx * cx + cy * cy + cz * cz <= 1e-12:
                    continue
                mesh.triangle(
                    'Floor_Side',
                    (0.0, -1.0, 0.0),
                    ((a[0], a[1] - below, a[2]), (a[0] / 5.0, a[2] / 5.0), (0.0, -1.0, 0.0)),
                    ((b[0], b[1] - below, b[2]), (b[0] / 5.0, b[2] / 5.0), (0.0, -1.0, 0.0)),
                    ((c[0], c[1] - below, c[2]), (c[0] / 5.0, c[2] / 5.0), (0.0, -1.0, 0.0)),
                )
    if mesh.face_count == 0:
        return False
    mesh.write(out)
    return True


def mesh_materials(path: Path) -> set[str]:
    """The materials an OBJ mesh uses."""
    return {
        line.split()[1]
        for line in path.read_text(encoding='utf-8').splitlines()
        if line.startswith('usemtl ')
    }


_mesh_materials = mesh_materials


def _pads(manifest: Manifest, assets: Assets, layout: Layout) -> None:
    """The start's and the checkpoints' floors, turned with the track (their
    stand-ins unturned)."""
    sx, sz = layout.start
    pads = [('A01_Floor_01', [sx, layout.marker_y, sz], turn_of(layout.heading), 'Floor_Start')]
    for index, (marker, d) in enumerate(layout.checkpoints, start=2):
        pads.append((f'A{index:02d}_Floor_01', list(marker), turn_of(d), 'Floor_Checkpoint'))
    pad_groups = {
        'Floor_Start': resource('StartPad')['parts'][0]['groups'],
        'Floor_Checkpoint': resource('CheckpointPad')['parts'][0]['groups'],
    }
    for name, position, turn, kind in pads:
        game = assets.has(kind)
        manifest.add(
            name, assets.mesh(kind), position, pad_groups[kind], turn=turn if game else 0
        )
        if game:
            _add_underside(manifest, assets, name, kind, position, turn)
    if assets.has('Floor_Start'):
        manifest.materials.add('Floor_Top_Checkpoint')


def _scenery(
    manifest: Manifest,
    assets: Assets,
    layout: Layout,
    towers: list[list[float]],
    sticks: list[list[float]],
) -> None:
    # Lantern towers are floors the ball can hit, as in the originals; pillars
    # and poles are only seen.
    parts = {
        p['name']: p
        for name in ('LanternTower', 'Column', 'FinishPole')
        for p in resource(name)['parts']
    }
    for index, position in enumerate(towers, start=1):
        manifest.add(f'Tower_{index:02d}', assets.mesh('Tower'), position, parts['Tower']['groups'])
    for index, position in enumerate(towers + layout.pillars, start=1):
        manifest.add(
            f'Floor_Columns_{index:02d}', assets.mesh('Pillar'), position, parts['Pillar']['groups']
        )
    for index, position in enumerate(sticks, start=1):
        manifest.add(f'Stick_{index:02d}', assets.mesh('Stick'), position, parts['Stick']['groups'])
    turns = {
        name: binding['turn']
        for binding in layout.scenery_bindings
        if binding['role'] in ('lamp', 'pillar')
        for name in binding['objects']
    }
    for obj in manifest.objects:
        if turns.get(obj['name'], 0) % 360:
            obj['transform']['rotation_euler_deg'] = [0, turns[obj['name']] % 360, 0]
    if assets.has('Scenery_Braces'):
        manifest.add('Support_Scenery', assets.mesh('Scenery_Braces'), [0, 0, 0], [])
        manifest.materials.add('Rail')
    manifest.materials.update(SCENERY_MATERIALS)
