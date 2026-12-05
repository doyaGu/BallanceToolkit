"""Canonical runtime input resolution pinning level `.nmo` SHA-256 and runtime dependencies."""

from __future__ import annotations

from dataclasses import dataclass, replace
from functools import cached_property
import hashlib
import json
from pathlib import Path
import shutil
import tempfile
from typing import Any

from ..core import project
from ..core.nmo import Nmo
from . import harness

# Retail Levelinit AllLevel start ball table (every retail level except 13 starts with Wood).
RETAIL_START_BALLS: dict[int, str] = {13: 'Stone'}


def retail_start_ball(level: int) -> str:
    """Return the retail Ballance starting ball kind for `level` (1..13)."""
    return RETAIL_START_BALLS.get(int(level), 'Wood')


def project_sector_ball(folder: Path, sector: int) -> str:
    """Read the player's starting ball for `sector` from a project's `route_sectors.json`."""
    sectors_path = Path(folder) / 'route_sectors.json'
    sectors = json.loads(sectors_path.read_text(encoding='utf-8'))
    if not 1 <= sector <= len(sectors):
        raise ValueError(f'the level has sectors 1 to {len(sectors)}, not {sector}')
    return str(sectors[sector - 1]['ball'])


@dataclass(frozen=True)
class ResolvedRunInput:
    """Immutable, digest-pinned execution context for simulation, solving, fuzzing, and replay."""

    source_kind: str  # 'retail' | 'project' | 'nmo'
    level_id: int | None
    level_nmo: Path
    nmo_sha256: str
    game: Path
    sector: int
    ball: str
    project_dir: Path | None = None
    runtime_files: tuple[tuple[str, Path], ...] = ()
    semantics_path: Path | None = None
    route_points_path: Path | None = None
    witness_path: Path | None = None
    sidecar_trusted: bool = False
    build_id: str | None = None
    notes: tuple[str, ...] = ()

    file_hashes: tuple[tuple[str, str], ...] = ()
    executable: str = 'nmo'

    def at(self, sector: int, ball: str) -> ResolvedRunInput:
        """The same level begun at another sector with another ball.

        The level, its runtime files and its sidecars stay pinned; only the
        harness the run starts from changes.
        """
        if isinstance(sector, bool) or int(sector) < 1:
            raise ValueError(f'sector must be >= 1, got {sector!r}')
        if (int(sector), str(ball)) == (self.sector, self.ball):
            return self
        return replace(self, sector=int(sector), ball=str(ball))

    @cached_property
    def harness_input(self) -> tuple[Path, str]:
        path = harness.ensure(Nmo(self.executable), self.sector, self.ball)
        return path, project.digest(path)

    def verify_pinned_digest(self) -> None:
        _check_digest(self.level_nmo, self.nmo_sha256)
        if self.project_dir is not None:
            for rel, expected in self.file_hashes:
                _check_digest(self.project_dir / rel, expected)
        if 'harness_input' in self.__dict__:
            _check_digest(*self.harness_input)

    def stage(self, work: Path) -> Path:
        """Validate the copied bytes that will actually be opened by this process."""
        hashes = dict(self.file_hashes)
        base, harness_sha = self.harness_input
        files = [
            (self.level_nmo, work / 'Level_01.NMO', self.nmo_sha256),
            (base, work / 'control-harness.cmo', harness_sha),
        ]
        files.extend((src, work / rel, hashes[rel]) for rel, src in self.runtime_files)
        for source, target, expected in files:
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(source, target)
            _check_digest(target, expected)
        return work / 'control-harness.cmo'

    def _read_sidecar(self, path: Path | None) -> Any:
        if not self.sidecar_trusted or path is None:
            return None
        data = path.read_bytes()
        if hashlib.sha256(data).hexdigest() != dict(self.file_hashes)[path.name]:
            raise ValueError(f'project input changed: {path}')
        return json.loads(data)

    def load_semantics(self) -> dict[str, Any] | None:
        return self._read_sidecar(self.semantics_path)

    def load_route_points(self) -> list[Any] | None:
        return self._read_sidecar(self.route_points_path)

    def load_witness(self) -> dict[str, Any] | None:
        return self._read_sidecar(self.witness_path)

    def protected_paths(self) -> list[Path]:
        paths = [self.level_nmo]
        if self.project_dir is not None:
            paths.extend(self.project_dir / rel for rel in project.inputs(self.project_dir))
            paths.append(self.project_dir / project.BUILD_RECORD)
        paths.append(self.harness_input[0])
        return paths

    def to_metadata_dict(self) -> dict[str, Any]:
        return {
            'source_kind': self.source_kind,
            'level_id': self.level_id,
            'level_nmo': str(self.level_nmo),
            'game': str(self.game),
            'nmo_sha256': self.nmo_sha256,
            'project_dir': str(self.project_dir) if self.project_dir is not None else None,
            'sector': self.sector,
            'ball': self.ball,
            'runtime_files': [rel for rel, _ in self.runtime_files],
            'input_sha256': dict(self.file_hashes),
            'harness_sha256': self.harness_input[1] if 'harness_input' in self.__dict__ else None,
            'sidecar_trusted': self.sidecar_trusted,
            'build_id': self.build_id,
            'notes': list(self.notes),
        }


def _check_digest(path: Path, expected: str) -> None:
    if project.digest(path) != expected:
        raise ValueError(f'input changed between search and replay: {path}')


def check_output_paths(inputs: list[Path], *outputs: Path | None, game: Path | None = None) -> None:
    occupied = list(inputs)
    if game is not None and any(output is not None and output.exists() for output in outputs):
        occupied.extend(
            path
            for path in (game / '3D Entities').rglob('*')
            if path.suffix.lower() in ('.nmo', '.cmo') and path.is_file()
        )
    for output in outputs:
        if output is None:
            continue
        path = output.resolve()
        if any(
            path == other.resolve() or (path.exists() and other.exists() and path.samefile(other))
            for other in occupied
        ):
            raise ValueError(f'output path conflicts with an input or another output: {path}')
        occupied.append(path)


def _project_input(
    folder: Path,
    nmo: Nmo,
    game: Path,
    sector: int,
    ball: str | None,
    packed: tuple[Path, str, str] | None,
    pack_project: bool,
) -> ResolvedRunInput:
    if not (folder / 'manifest.json').is_file():
        raise ValueError(f'project manifest missing: {folder}')
    inspected = project.inspect(folder)
    if inspected['status'] != 'passed':
        raise ValueError(
            f'project build record is {inspected["status"]}: {inspected.get("changed")}'
        )
    record = json.loads((folder / project.BUILD_RECORD).read_bytes())
    hashes = record['files']
    level = folder / 'Level_01.NMO'
    if packed is not None:
        level, level_sha, build_id = packed
        if not build_id or build_id != inspected.get('build_id'):
            raise ValueError('packed release belongs to a different project build')
        _check_digest(level, level_sha)
    elif pack_project:
        artifact = project.pack_release(folder, level, nmo, compress=0)
        level_sha = artifact['nmo_sha256']
    else:
        with tempfile.TemporaryDirectory() as td:
            expected = project.pack_release(folder, Path(td) / 'reference.nmo', nmo, compress=0)
            level_sha = expected['nmo_sha256']
        _check_digest(level, level_sha)
    deps = project.native_dynamics_dependencies(folder)
    files = []
    for rel in deps:
        path = (folder / rel).resolve()
        if (
            Path(rel).is_absolute()
            or '..' in Path(rel).parts
            or not path.is_relative_to(folder)
            or not rel.startswith('3D Entities/')
        ):
            raise ValueError(f'invalid runtime dependency path: {rel}')
        files.append((rel, path))
    sidecars = (
        'gameplay_semantics.json',
        'route_points.json',
        'routes_witness.json',
        'route_sectors.json',
        'native_dynamics.json',
    )
    result = ResolvedRunInput(
        'project',
        None,
        level.resolve(),
        level_sha,
        game,
        sector,
        ball or 'Wood',
        project_dir=folder,
        runtime_files=tuple(files),
        sidecar_trusted=True,
        semantics_path=folder / sidecars[0] if sidecars[0] in hashes else None,
        route_points_path=folder / sidecars[1] if sidecars[1] in hashes else None,
        witness_path=folder / sidecars[2] if sidecars[2] in hashes else None,
        build_id=inspected.get('build_id'),
        executable=nmo.executable,
        file_hashes=tuple(
            (rel, hashes[rel]) for rel in sorted(set(deps).union(sidecars) & hashes.keys())
        ),
    )
    if ball is None and 'route_sectors.json' in hashes:
        sectors = result._read_sidecar(folder / 'route_sectors.json')
        if not 1 <= sector <= len(sectors):
            raise ValueError(f'the level has sectors 1 to {len(sectors)}, not {sector}')
        result = replace(result, ball=str(sectors[sector - 1]['ball']))
    if project.inspect(folder) != inspected:
        raise ValueError(f'project changed during input resolution: {folder}')
    result.verify_pinned_digest()
    return result


def level_source(text: str) -> int | Path:
    """A LEVEL command-line argument: an original level's number, else a path.

    The path may be any `.nmo` level or a level project folder.
    """
    return int(text) if text.isdigit() else Path(text)


def resolve_run_input(
    source: int | Path | str,
    nmo: Nmo,
    game: Path,
    *,
    sector: int = 1,
    ball: str | None = None,
    pack_project: bool = True,
    trust_sibling_project: bool = False,
    packed: tuple[Path, str, str] | None = None,
    outputs: tuple[Path | None, ...] = (),
) -> ResolvedRunInput:
    """Resolve a retail level number, project directory, or bare `.nmo` into a pinned run input.

    Bare `.nmo` inputs NEVER auto-trust sibling JSON files (`gameplay_semantics.json`,
    `route_points.json`, `routes_witness.json`, `native_dynamics.json`) unless the caller
    explicitly requests `trust_sibling_project=True` AND the sibling project's build record
    verifies cleanly via `project.inspect`.
    """
    if isinstance(sector, bool) or int(sector) < 1:
        raise ValueError(f'sector must be >= 1, got {sector!r}')
    sector_i = int(sector)
    game_path = Path(game).resolve()

    if isinstance(source, int) and not isinstance(source, bool):
        if not 1 <= source <= 13:
            raise ValueError(f'retail level must be in 1..13, got {source}')
        level_nmo = (game_path / '3D Entities' / 'Level' / f'Level_{source:02d}.NMO').resolve()
        if not level_nmo.is_file():
            raise ValueError(f'retail level file not found: {level_nmo}')
        eff_ball = str(ball) if ball else retail_start_ball(source)
        return ResolvedRunInput(
            source_kind='retail',
            level_id=source,
            level_nmo=level_nmo,
            nmo_sha256=project.digest(level_nmo),
            game=game_path,
            sector=sector_i,
            ball=eff_ball,
            sidecar_trusted=False,
            executable=nmo.executable,
        )

    src_path = Path(source).resolve()
    if src_path.is_dir():
        # Packing publishes Level_01.NMO, so check its aliases before replacing an existing file.
        check_output_paths([src_path / 'Level_01.NMO'], *outputs)
        return _project_input(src_path, nmo, game_path, sector_i, ball, packed, pack_project)
    if not src_path.is_file():
        raise ValueError(f'source does not exist: {src_path}')
    notes_nmo: list[str] = []
    if trust_sibling_project and src_path.name == 'Level_01.NMO':
        bound = _project_input(src_path.parent, nmo, game_path, sector_i, ball, None, False)
        return replace(bound, source_kind='nmo')
    if any(
        (src_path.parent / name).is_file()
        for name in (
            'gameplay_semantics.json',
            'route_points.json',
            'routes_witness.json',
            'native_dynamics.json',
        )
    ):
        notes_nmo.append('bare .nmo input: sibling JSON metadata ignored')

    # A path to the installed level and its numeric CLI spelling describe the same world.
    # A custom map named Level_13.NMO elsewhere must still use its own starting conditions.
    retail_dir = game_path / '3D Entities' / 'Level'
    retail_id = next(
        (i for i in range(1, 14) if src_path == (retail_dir / f'Level_{i:02d}.NMO').resolve()),
        None,
    )
    eff_ball = str(ball) if ball else retail_start_ball(retail_id) if retail_id is not None else 'Wood'
    return ResolvedRunInput(
        source_kind='nmo',
        level_id=retail_id,
        level_nmo=src_path,
        nmo_sha256=project.digest(src_path),
        game=game_path,
        sector=sector_i,
        ball=eff_ball,
        project_dir=None,
        runtime_files=(),
        semantics_path=None,
        route_points_path=None,
        witness_path=None,
        sidecar_trusted=False,
        notes=tuple(notes_nmo),
        executable=nmo.executable,
    )


__all__ = [
    'RETAIL_START_BALLS',
    'ResolvedRunInput',
    'level_source',
    'project_sector_ball',
    'resolve_run_input',
    'retail_start_ball',
]
