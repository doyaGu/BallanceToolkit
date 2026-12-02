"""Per-instance native PH variants. No changes to the installed game's files.

Pure parameter validation and joint-angle policies live in
`ballance.route.mechanisms.params` (re-exported here); this module owns only
the downstream build-time PH template patching and loader registration.
"""

from __future__ import annotations

from pathlib import Path
import shutil
import tempfile

from ..core import project
from . import motions
from .mechanisms.params import CATALOG, joint_angles, parameters, profiles, variant

LOADER = '3D Entities/Levelinit.nmo'

__all__ = [
    'CATALOG',
    'LOADER',
    'copy_runtime',
    'dependencies',
    'generate',
    'joint_angles',
    'parameters',
    'profiles',
    'variant',
]


def generate(layout, out, game, nmo):
    items = [i for i in motions.instances(layout) if i.get('runtime_variant')]
    if not items:
        return
    if game is None or nmo is None:
        raise ValueError('Native dynamics require --game and --nmo to build the runtime resources')
    game = Path(game)
    recipes = motions.catalog()
    files, sources, records = {}, {}, []
    for item in items:
        source = game / recipes[item['kind']]['template']
        sha = project.digest(source)
        if sha != recipes[item['kind']]['sha256']:
            raise ValueError(
                f'{item["kind"]}: native dynamics template changed; refresh its contract'
            )
        sources[str(source.relative_to(game))] = sha
        relative = '3D Entities/PH/' + item['runtime_variant'] + '.nmo'
        dest = out / relative
        _write_variant(item, source, dest, nmo)
        files[relative] = project.digest(dest)
        records.append(
            {
                'id': item['id'],
                'kind': item['kind'],
                'variant': item['runtime_variant'],
                'template': relative,
                'physics': item['settings']['physics'],
            }
        )
    source = game / LOADER
    sources[LOADER] = project.digest(source)
    loader_contract = recipes['P_Modul_37']['stop_runtime']
    if sources[LOADER] != loader_contract['sha256']:
        raise ValueError('Native dynamics loader changed; refresh its contract')
    dest = out / LOADER
    _register_variants(items, source, dest, nmo)
    files[LOADER] = project.digest(dest)
    project.write_json(
        out / 'native_dynamics.json',
        {
            'schema_version': 1,
            'instances': records,
            'files': files,
            'sources': sources,
            'deployment': 'Keep the generated 3D Entities directory with the level. A bare '
            'NMO does not contain these PH variants.',
        },
    )


def _write_variant(item, source, destination, nmo):
    """Patch one PH template and preserve its native loader entry points."""
    destination.parent.mkdir(parents=True, exist_ok=True)
    operations = [
        {
            'op': 'set_parameter_value',
            'parameter_id': pin,
            'value': str(parameter_value).upper()
            if type(parameter_value) is bool
            else str(parameter_value),
        }
        for key, parameter_value in item['settings']['physics'].items()
        for pin in profiles()[item['kind']][key]['pins']
    ]
    with tempfile.TemporaryDirectory() as work:
        plan = Path(work) / 'patch.json'
        project.write_json(
            plan,
            {
                'version': 2,
                'input': str(source.resolve()),
                'output': str(destination.resolve()),
                'operations': operations,
            },
        )
        nmo.run('patch', 'apply', str(plan))
    object_ids = {
        o.get('name'): o['id'] for o in nmo.data('object', 'list', str(destination))['objects']
    }
    for original_name, variant_name in [
        (item['kind'] + '_Init', item['runtime_variant'] + '_Init'),
        (item['kind'] + '_MF', item['runtime_variant'] + '_MF'),
        ('All_' + item['kind'], 'All_' + item['runtime_variant']),
    ]:
        if original_name not in object_ids:
            raise ValueError(f'{item["kind"]}: missing native loader entry {original_name}')
        nmo.run(
            'object',
            'rename',
            str(object_ids[original_name]),
            variant_name,
            str(destination),
            '-o',
            str(destination),
        )


def _register_variants(items, source, dest, nmo):
    """Register generated instances in a copied loader's PH_Groups table."""
    table = {
        'columns': [
            {'name': name, 'type': kind}
            for name, kind in [
                ('Group Names', 'string'),
                ('Amount', 'int'),
                ('Activation', 'int'),
                ('Reset', 'int'),
            ]
        ],
        'rows': [[i['runtime_variant'], 0, 1, 1] for i in items],
    }
    with tempfile.TemporaryDirectory() as work:
        path = Path(work) / 'groups.json'
        project.write_json(path, table)
        nmo.run(
            'data',
            'fill',
            '--append',
            '--name',
            'PH_Groups',
            '--table',
            str(path),
            str(source),
            '-o',
            str(dest),
        )


def dependencies(folder):
    return project.native_dynamics_dependencies(folder)


def copy_runtime(folder, destination):
    for name in dependencies(folder):
        target = Path(destination) / name
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(Path(folder) / name, target)
