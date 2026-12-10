"""A built project's inputs and their content identity.

The manifest is the inventory: unused files in an output directory do not
belong to the current build. Repacking always uses its current meshes.
"""

from __future__ import annotations

import hashlib
import json
from contextlib import contextmanager
from datetime import datetime, timezone
from pathlib import Path
import shutil
import tempfile
import uuid
from typing import Any, Callable

from .nmo import Nmo
from .script_graphs import (
    DATA_ARRAYS_FILE,
    SCRIPT_GRAPHS_FILE,
    apply_data_arrays,
    apply_script_graphs,
)
from .scripts import attach_scripts

BUILD_RECORD = 'build_info.json'
ROUTE_SNAPSHOT = 'route.json'
SIDE_FILES = (
    ROUTE_SNAPSHOT,
    'route_points.json',
    'route_sectors.json',
    'death_zones.json',
    'scenery_placement.json',
    'props.json',
    'gltf_anchors.json',
    'source_map.json',
    'connections.json',
    'spatial_constraints.json',
    'gameplay_contracts.json',
    'gameplay_semantics.json',
    'routes_witness.json',
    'resources.json',
    'sector_cache.json',
    'native_dynamics.json',
    'scripts.json',
    'script_keyframes.json',
    SCRIPT_GRAPHS_FILE,
    DATA_ARRAYS_FILE,
)


def content_identity(value: dict) -> str:
    """Deterministic SHA-256 digest of a canonical JSON object."""
    return hashlib.sha256(
        json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False).encode('utf-8')
    ).hexdigest()


_identity = content_identity


def tools_identity() -> dict:
    """Conservative generator/controller identity, including dirty source edits."""
    root = Path(__file__).resolve().parents[2]
    files = [
        *root.joinpath('ballance').rglob('*.py'),
        *root.joinpath('ballance').rglob('*.json'),
        *root.joinpath('scripts').glob('*.py'),
        root / 'data/base_ballance_bb_manifest.json',
        root / 'data/level_materials.json',
        root / 'data/motion_catalog.json',
        root / 'data/resource_catalog.json',
        root / 'data/mechanism_parameters.json',
    ]
    return {path.relative_to(root).as_posix(): digest(path) for path in sorted(set(files)) if path.is_file()}


def write_json(path: Path, value: dict) -> None:
    # Readers see the complete old or new JSON, never a truncated report.
    with tempfile.NamedTemporaryFile(
        mode='w', encoding='utf-8', dir=path.parent, prefix=f'.{path.name}-', delete=False
    ) as stream:
        temporary = Path(stream.name)
        try:
            stream.write(json.dumps(value, indent=2, allow_nan=False) + '\n')
        except BaseException:
            temporary.unlink(missing_ok=True)
            raise
    try:
        temporary.replace(path)
    finally:
        temporary.unlink(missing_ok=True)


def _attempt(out: Path, route: dict, status: str, reason: str) -> None:
    out.mkdir(parents=True, exist_ok=True)
    write_json(
        out / 'build_attempt.json',
        {
            'schema_version': 1,
            'status': status,
            'reason': reason,
            'request_sha256': _identity(route),
            'time': datetime.now(timezone.utc).isoformat(),
        },
    )
    for name in ('validation.json', 'preview-validation.json'):
        path = out / name
        if path.is_file():
            try:
                old = json.loads(path.read_text(encoding='utf-8'))
            except (ValueError, UnicodeError):
                continue
            if isinstance(old, dict):
                old.setdefault('previous_status', old.get('status'))
                old.update(status='superseded', reason=reason)
                write_json(path, old)


@contextmanager
def generation(out: Path, route: dict):
    """Stage all writes; archive the previous directory and publish on success.

    Publication uses directory renames on the same filesystem. There can be a
    brief absent path between renames, never a directory mixing two generations.
    A failed rename is rolled back. History is retained under the new .history/.
    """
    if out.is_symlink():
        raise ValueError('build output must not be a symlink')
    out = out.absolute()
    cwd = Path.cwd().resolve()
    if out.resolve() == cwd or out.resolve() in cwd.parents:
        raise ValueError('build output must be a dedicated level directory')
    out.parent.mkdir(parents=True, exist_ok=True)
    lock = out.parent / f'.{out.name}.build-lock'
    try:
        lock.mkdir()
    except FileExistsError as error:
        raise ValueError(
            f'build lock exists: {lock}; check for an active builder before removing it'
        ) from error
    staged = None
    preserve_staged = False
    try:
        _attempt(out, route, 'building', 'A new build was requested; prior evidence is historical.')
        staged = Path(tempfile.mkdtemp(prefix=f'.{out.name}.build-', dir=out.parent))
        yield staged
        history = staged / '.history'
        previous = history / uuid.uuid4().hex
        moved_history = False
        try:
            if (out / '.history').exists():
                (out / '.history').rename(history)
                moved_history = True
            else:
                history.mkdir()
            out.rename(previous)
            staged.rename(out)
        except BaseException:
            try:
                if previous.exists():
                    previous.rename(out)
                if moved_history:
                    history.rename(out / '.history')
            except BaseException as recovery_error:
                preserve_staged = True
                raise RuntimeError(
                    f'Publication rollback failed; recovery files retained at {staged}'
                ) from recovery_error
            raise
    except BaseException as error:
        _attempt(out, route, 'failed', f'Build failed; previous generation retained: {error}')
        raise
    finally:
        if staged is not None and staged.exists() and not preserve_staged:
            shutil.rmtree(staged)
        lock.rmdir()


def digest(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def mesh_owners(objects: list[dict]) -> dict[str, str]:
    """Maps each manifest object id and name that defines mesh.obj to its OBJ path."""
    owners: dict[str, str] = {}
    for obj in objects:
        mesh = obj.get('mesh')
        if not isinstance(mesh, dict) or not mesh.get('obj'):
            continue
        obj_path = mesh['obj']
        obj_id = obj.get('id')
        if isinstance(obj_id, str) and obj_id:
            owners[obj_id] = obj_path
        name = obj.get('name')
        if isinstance(name, str) and name:
            owners.setdefault(name, obj_path)
    return owners


def object_position(obj: dict) -> list[float]:
    """Return an object's world position from transform.matrix or transform.position."""
    transform = obj.get('transform') or {}
    matrix = transform.get('matrix')
    if isinstance(matrix, list) and len(matrix) == 16:
        return [float(matrix[12]), float(matrix[13]), float(matrix[14])]
    pos = transform.get('position')
    if isinstance(pos, list) and len(pos) == 3:
        return [float(pos[0]), float(pos[1]), float(pos[2])]
    return [0.0, 0.0, 0.0]


def object_mesh(obj: dict, owners: dict[str, str]) -> str | None:
    """Resolves an object's OBJ filename through either mesh.obj or mesh.of."""
    mesh = obj.get('mesh')
    if not isinstance(mesh, dict):
        return None
    return mesh.get('obj') or owners.get(mesh.get('of', ''))


def native_dynamics_dependencies(folder: Path) -> list[str]:
    """List generated native PH variant runtime files declared in native_dynamics.json."""
    path = Path(folder) / 'native_dynamics.json'
    if not path.is_file():
        return []
    return list(json.loads(path.read_text(encoding='utf-8'))['files'])


def _collect_material_files(mat: Any, files: set[str]) -> None:
    if not isinstance(mat, dict):
        return
    if str(mat.get('texture_save', 'embedded')).lower() == 'external':
        return
    tex = mat.get('texture')
    if isinstance(tex, str) and tex:
        files.add(tex)
    for slot in mat.get('textures') or ():
        if isinstance(slot, str) and slot:
            files.add(slot)
        elif isinstance(slot, dict):
            path = slot.get('path')
            if isinstance(path, str) and path:
                files.add(path)


def inputs(folder: Path) -> list[str]:
    manifest = json.loads((folder / 'manifest.json').read_text(encoding='utf-8'))
    files = {'manifest.json'}
    for scene in manifest.get('scenes', []):
        for obj in scene.get('objects', []):
            mesh = (obj.get('mesh') or {}).get('obj')
            if mesh:
                files.add(mesh)
            _collect_material_files(obj.get('material'), files)
            for mat in obj.get('materials') or ():
                _collect_material_files(mat, files)
    for mat in manifest.get('materials', []):
        _collect_material_files(mat, files)
    files.update(name for name in SIDE_FILES if (folder / name).is_file())
    files.update(native_dynamics_dependencies(folder))
    return sorted(files)


def record(folder: Path, route: dict, warnings: list[str], native_assets: bool) -> None:
    """Save the source snapshot and hashes after all build outputs are written."""
    (folder / ROUTE_SNAPSHOT).write_text(json.dumps(route, indent=2) + '\n', encoding='utf-8')
    data = {
        'schema_version': 2,
        'native_assets': native_assets,
        'warnings': warnings,
        'tools': tools_identity(),
        'files': {name: digest(folder / name) for name in inputs(folder)},
    }
    data['build_id'] = _identity(data)
    (folder / BUILD_RECORD).write_text(json.dumps(data, indent=2) + '\n', encoding='utf-8')
    # A successful rebuild makes the prior verification report obsolete.
    (folder / 'validation.json').unlink(missing_ok=True)


def inspect(folder: Path) -> dict:
    """Report missing inputs and changes since the builder last completed."""
    names = inputs(folder)
    missing = [name for name in names if not (folder / name).is_file()]
    path = folder / BUILD_RECORD
    if not path.is_file():
        return {
            'status': 'failed' if missing else 'unavailable',
            'missing': missing,
            'changed': [],
            'reason': 'No build record; rebuild to record source and mesh hashes.',
        }
    data = json.loads(path.read_text(encoding='utf-8'))
    if data.get('schema_version') not in (1, 2):
        raise ValueError(f'unsupported build record version in {path}')
    expected = data['files']
    missing = sorted(set(missing) | {name for name in expected if not (folder / name).is_file()})
    changed = sorted(
        {
            name
            for name in expected
            if name not in missing and digest(folder / name) != expected[name]
        }
        | (set(names) - set(expected))
    )
    tool_changes = []
    if data.get('schema_version') == 2:
        actual = tools_identity()
        tool_changes = sorted(
            name
            for name in data['tools'].keys() | actual.keys()
            if data['tools'].get(name) != actual.get(name)
        )
        identity_data = {k: v for k, v in data.items() if k != 'build_id'}
        if data.get('build_id') != _identity(identity_data):
            changed.append(BUILD_RECORD)
    attempt_path = folder / 'build_attempt.json'
    attempt = (
        json.loads(attempt_path.read_text(encoding='utf-8')) if attempt_path.is_file() else None
    )
    return {
        'status': 'failed' if missing or changed or tool_changes or attempt else 'passed',
        'missing': missing,
        'changed': changed,
        'build_id': data.get('build_id'),
        'tool_changes': tool_changes,
        'reason': attempt['reason'] if attempt else '',
        'route_sha256': expected.get(ROUTE_SNAPSHOT),
        'native_assets': data['native_assets'],
        'warnings': data['warnings'],
    }


def _has_project_extras(folder: Path) -> bool:
    return any(
        (folder / name).is_file()
        for name in ('scripts.json', DATA_ARRAYS_FILE, SCRIPT_GRAPHS_FILE)
    )


def _apply_project_extras(folder: Path, raw: Path, stage_dir: Path, nmo: Nmo) -> Path:
    current = raw
    scripts_path = folder / 'scripts.json'
    if scripts_path.is_file():
        scripts_doc = json.loads(scripts_path.read_text(encoding='utf-8'))
        if scripts_doc.get('scripts'):
            nxt = stage_dir / 'scripted.nmo'
            attach_scripts(current, nxt, scripts_doc, nmo)
            current = nxt
    arrays_path = folder / DATA_ARRAYS_FILE
    if arrays_path.is_file():
        arrays_doc = json.loads(arrays_path.read_text(encoding='utf-8'))
        if any(arr.get('columns') for arr in (arrays_doc.get('arrays') or [])):
            nxt = stage_dir / 'data_arrays.nmo'
            apply_data_arrays(current, nxt, arrays_doc, nmo)
            current = nxt
    graphs_path = folder / SCRIPT_GRAPHS_FILE
    if graphs_path.is_file():
        graphs_doc = json.loads(graphs_path.read_text(encoding='utf-8'))
        if graphs_doc.get('scripts'):
            nxt = stage_dir / 'script_graphs.nmo'
            apply_script_graphs(current, nxt, graphs_doc, nmo)
            current = nxt
    return current


# libnmo's CLI optimizer keeps every object's own mesh, its vertex order and
# its material slots, since scripts index them; it only leaves out normals
# BuildNormals rebuilds bit for bit and simplifies the collider groups' meshes.
# Shadow receivers' meshes stay out of any simplification.
OPTIMIZE_KEEP_UNIQUE_GROUPS: tuple[str, ...] = ('Shadow',)
OPTIMIZE_COLLIDER_GROUPS: tuple[str, ...] = ('DepthTestCubes',)


def _optimize_cli_args(
    keep_unique_groups: tuple[str, ...] = OPTIMIZE_KEEP_UNIQUE_GROUPS,
    collider_groups: tuple[str, ...] = OPTIMIZE_COLLIDER_GROUPS,
) -> list[str]:
    args = ['--optimize']
    if keep_unique_groups:
        args.extend(['--keep-unique-groups', ','.join(keep_unique_groups)])
    if collider_groups:
        args.extend(['--collider-groups', ','.join(collider_groups)])
    return args


def pack(folder: Path, nmo: Nmo) -> Path:
    """Patch from current inputs, including meshes edited after the manifest."""
    folder = folder.resolve()
    for name in inputs(folder):
        if not (folder / name).is_file():
            raise ValueError(f'missing project input: {folder / name}')
    level = folder / 'Level_01.NMO'
    if _has_project_extras(folder):
        with tempfile.TemporaryDirectory(prefix='.nmo-pack-', dir=folder) as tmp:
            stage_dir = Path(tmp)
            raw = stage_dir / 'raw.nmo'
            nmo.run(
                'patch',
                'apply',
                '--project',
                str(folder / 'manifest.json'),
                '--compress',
                '0',
                '--fast-save',
                '-o',
                str(raw),
            )
            built = _apply_project_extras(folder, raw, stage_dir, nmo)
            shutil.copyfile(built, level)
    else:
        nmo.run(
            'patch',
            'apply',
            '--project',
            str(folder / 'manifest.json'),
            '--fast-save',
            '-o',
            str(level),
        )
    return level


def pack_release(
    folder: Path,
    output: Path,
    nmo: Nmo,
    *,
    compress: int = 9,
    optimize: bool = False,
    checker: Callable[[Path, Nmo], Any] | None = None,
    strict: bool = False,
    block_codes: tuple[str, ...] | set[str] | list[str] = (),
) -> dict:
    """Pack a built level folder into a validated, optionally compressed/optimized .nmo.

    Writes atomically via a sibling staging directory so an existing release
    file is never overwritten when validation or the level checks fail.  The
    checks are the caller's: `checker(level, nmo)` returns a report with
    `count(severity)` and `items`; `ballance.extract.release` passes the
    toolchain's level checks.
    """
    if not isinstance(compress, int) or not 0 <= compress <= 9:
        raise ValueError(f'compress must be an integer between 0 and 9, got {compress!r}')
    if checker is None and (strict or block_codes):
        raise ValueError('strict and block_codes need a level checker')
    folder = folder.resolve()
    output = output.resolve()
    for name in inputs(folder):
        if not (folder / name).is_file():
            raise ValueError(f'missing project input: {folder / name}')
    output.parent.mkdir(parents=True, exist_ok=True)

    inspected = inspect(folder) if (folder / BUILD_RECORD).is_file() else {}
    build_id = inspected.get('build_id') if inspected.get('status') == 'passed' else None
    opt_args = _optimize_cli_args() if optimize else []
    with tempfile.TemporaryDirectory(prefix='.nmo-pack-', dir=output.parent) as tmp:
        stage_dir = Path(tmp)
        if _has_project_extras(folder):
            raw = stage_dir / 'raw.nmo'
            nmo.run(
                'patch',
                'apply',
                '--project',
                str(folder / 'manifest.json'),
                '--compress',
                '0',
                '--fast-save',
                '-o',
                str(raw),
            )
            built = _apply_project_extras(folder, raw, stage_dir, nmo)
            if compress > 0 or optimize:
                staged = stage_dir / 'packed.nmo'
                packed = nmo.data(
                    'convert',
                    'copy',
                    '--compress',
                    str(compress),
                    '--validate',
                    *opt_args,
                    '-o',
                    str(staged),
                    str(built),
                )
            else:
                staged = built
                packed = {}
        else:
            staged = stage_dir / 'packed.nmo'
            packed = nmo.data(
                'patch',
                'apply',
                '--project',
                str(folder / 'manifest.json'),
                '--compress',
                str(compress),
                *opt_args,
                '-o',
                str(staged),
            )
        nmo.run('validate', 'all', str(staged))

        errors = 0
        warnings = 0
        notes = 0
        findings: list[dict] = []
        if checker is not None:
            report = checker(staged, nmo)
            errors = report.count('error')
            warnings = report.count('warning')
            notes = report.count('info')
            findings = report.items
            blocked_set = set(block_codes)
            blocked = [item for item in findings if item['code'] in blocked_set]
            if errors or (strict and warnings) or blocked:
                lines = [
                    f"{item['severity']:7s} {item['code']}: {item['message']}" for item in findings
                ]
                raise ValueError(
                    f'level check failed ({errors} errors, {warnings} warnings, '
                    f'{len(blocked)} blocked):\n' + '\n'.join(lines)
                )
        if build_id is not None and inspect(folder) != inspected:
            raise ValueError('project changed while packing the release')
        packed_digest = digest(staged)
        staged.replace(output)

    return {
        'output': str(output),
        'nmo_sha256': packed_digest,
        'build_id': build_id,
        'size_bytes': output.stat().st_size,
        'compress': compress,
        'optimized': optimize,
        # what libnmo's optimizer did (see `nmo convert copy --optimize`)
        'optimize_stats': packed.get('optimize_stats') if optimize else None,
        'checked': checker is not None,
        'errors': errors,
        'warnings': warnings,
        'notes': notes,
        'findings': findings,
    }
