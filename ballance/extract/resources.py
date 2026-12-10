"""Export described resources and record their native sources and runtime bodies."""

import json
import shutil
import tempfile
from pathlib import Path

from ..core.config import game_cache_dir
from ..core.nmo import field_values, matrix_of
from ..core.project import write_json
from ..core.space import bounds
from ..game.resources import catalog, identity, digest, files, INDEX
from . import elements
from .elements import resource_cut, copy_mesh


def runtime_inventory(nmo, template):
    bodies = []
    with tempfile.TemporaryDirectory() as tmp:
        folder = Path(tmp)
        nmo.export_meshes(template, folder)
        for obj in nmo.objects(template, 'CK3dEntity'):
            fields = field_values(obj)
            mesh_id = fields.get('current_mesh')
            if not mesh_id:
                continue
            path = next(folder.glob(f'*_{mesh_id}.obj'))
            points = [
                tuple(map(float, line.split()[1:4]))
                for line in path.read_text(encoding='utf-8').splitlines()
                if line.startswith('v ')
            ]
            bodies.append(
                {
                    'name': obj['name'],
                    'mesh_id': mesh_id,
                    'mesh_bounds': bounds(points),
                    'matrix': matrix_of(fields['world_matrix']),
                    'visibility': fields.get('visibility_flags'),
                }
            )
    return bodies


def export_resources(levels, out, names=None):
    descriptions = catalog()
    names = list(descriptions) if names is None else names
    if not names or len(set(names)) != len(names) or set(names) - descriptions.keys():
        raise ValueError('select distinct known native resources')
    out.mkdir(parents=True, exist_ok=True)
    existing = out / INDEX
    records = (
        json.loads(existing.read_text(encoding='utf-8'))
        if existing.is_file()
        else {'schema_version': 1, 'resources': {}}
    )
    if records.get('schema_version') != 1:
        raise ValueError('unsupported resource extraction record')
    found = {}
    for name in names:
        spec = descriptions[name]
        sources = {p: digest(levels.game / p) for p in files(spec)}
        with tempfile.TemporaryDirectory() as tmp:
            staged = Path(tmp)
            centers = {}
            for part in spec['parts']:
                cut = part['extract']
                path = levels.game / cut['file']
                if cut['method'] == 'mesh':
                    obj = levels.objects(path).get(cut['object'])
                    if not obj or not obj.get('current_mesh'):
                        raise ValueError(f'{name}: missing marker {cut["object"]} in {path}')
                    copy_mesh(levels.nmo, path, obj['current_mesh'], part['name'], staged)
                    source = f'{path.name}:{cut["object"]}'
                else:
                    source = resource_cut(part).take(levels, path, staged, centers)
                    if source is None:
                        raise ValueError(f'{name}: missing source objects for {part["name"]}')
                found[part['name']] = source
            assets = {p.name: digest(p) for p in staged.iterdir() if p.suffix in ('.obj', '.mtl')}
            bodies = (
                runtime_inventory(levels.nmo, levels.game / spec['runtime']['template'])
                if 'runtime' in spec
                else []
            )
            if sources != {p: digest(levels.game / p) for p in sources}:
                raise ValueError(f'{name}: native sources changed during extraction')
            for filename in assets:
                # Files can be replaced across filesystems; publish the index last.
                (out / filename).write_bytes((staged / filename).read_bytes())
        records['resources'][name] = {
            'description_sha256': identity(spec),
            'sources': sources,
            'assets': assets,
            'runtime_bodies': bodies,
        }
    write_json(existing, records)
    return found


def export_elements(levels: elements.Levels, out: Path) -> dict[str, str]:
    """Writes every kind and cut to out; returns what each was taken from."""
    out.mkdir(parents=True, exist_ok=True)
    found: dict[str, str] = {}
    if hasattr(levels, 'game'):
        found.update(export_resources(levels, out))
    else:
        centers: dict[str, tuple] = {}
        for cut in elements.CUTS:
            path = levels.by_name.get(cut.level.lower())
            if path is not None:
                source = cut.take(levels, path, out, centers)
                if source is not None:
                    for name in cut.output_names:
                        found[name] = source
    for path in levels.files:
        for name, fields in levels.objects(path).items():
            kind = elements.kind_of(name)
            mesh = fields.get('current_mesh')
            if kind is None or kind in found or not mesh:
                continue
            elements.copy_mesh(levels.nmo, path, mesh, kind, out)
            found[kind] = f'{path.name}:{name}'
        if all(kind in found for kind in elements.KINDS):
            break
    return found


def stale_resources(folder: Path) -> list[str]:
    """The resources whose description changed since folder was extracted."""
    try:
        records = json.loads((folder / INDEX).read_text(encoding='utf-8'))['resources']
    except (OSError, ValueError, KeyError, TypeError):
        return ['the index']
    described = catalog()
    return sorted(
        name
        for name, record in records.items()
        if name in described
        and isinstance(record, dict)
        and record.get('description_sha256') != identity(described[name])
    )


def cached_elements(game: Path, nmo, log=print) -> Path:
    """The game's element meshes, extracted into the cache the first time they
    are needed, and again when this toolkit describes some of them differently."""
    folder = game_cache_dir(game, 'elements')
    stale: list[str] = []
    if (folder / INDEX).is_file():
        stale = stale_resources(folder)
        if not stale:
            return folder
    levels = elements.Levels(game, nmo)
    if not levels.files:
        raise FileNotFoundError(f"no Level_*.NMO under {game / '3D Entities' / 'Level'}")
    replaced = sorted(
        path.name for path in levels.files if path.with_name(path.name + '.orig').is_file()
    )
    if stale and replaced:
        # the meshes come from the original levels, and these are custom ones now
        raise RuntimeError(
            f'the cached game meshes are out of date ({", ".join(stale)} changed), but '
            f'{", ".join(replaced)} {"is" if len(replaced) == 1 else "are"} replaced by a custom '
            'level: `ballance install --restore N` puts the original back, then build again'
        )
    if stale:
        log(f'extracting the game meshes again into {folder} ({", ".join(stale)} changed)')
    else:
        log(f'extracting the game meshes once into {folder}')
    folder.parent.mkdir(parents=True, exist_ok=True)
    staging = Path(tempfile.mkdtemp(prefix='.elements-', dir=folder.parent))
    retired = folder.with_name(f'{staging.name}-old')
    try:
        export_elements(levels, staging)
        if not (staging / INDEX).is_file():
            raise RuntimeError(f'extracting the game meshes from {game} wrote no {INDEX}')
        if stale:
            folder.rename(retired)
        try:
            staging.rename(folder)
        except OSError:
            if not (folder / INDEX).is_file():  # another run finished first otherwise
                raise
    finally:
        for leftover in (staging, retired):
            if leftover.exists():
                shutil.rmtree(leftover, ignore_errors=True)
    return folder
