"""Canonical runtime input resolution pinning level `.nmo` SHA-256 and runtime dependencies."""

from __future__ import annotations

from dataclasses import dataclass
import json
from pathlib import Path
from typing import Any

from ..core import project
from ..core.nmo import Nmo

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

    def verify_pinned_digest(self) -> None:
        """Verify that `level_nmo` on disk still matches the SHA-256 pinned at resolution time."""
        actual = project.digest(self.level_nmo)
        if actual != self.nmo_sha256:
            raise ValueError(
                f'level NMO changed between search and replay ({self.level_nmo}): '
                f'expected {self.nmo_sha256[:12]}, found {actual[:12]}'
            )

    def load_semantics(self) -> dict[str, Any] | None:
        if not self.sidecar_trusted or self.semantics_path is None or not self.semantics_path.is_file():
            return None
        return json.loads(self.semantics_path.read_text(encoding='utf-8'))

    def load_route_points(self) -> list[Any] | None:
        if (
            not self.sidecar_trusted
            or self.route_points_path is None
            or not self.route_points_path.is_file()
        ):
            return None
        return json.loads(self.route_points_path.read_text(encoding='utf-8'))

    def load_witness(self) -> dict[str, Any] | None:
        if not self.sidecar_trusted or self.witness_path is None or not self.witness_path.is_file():
            return None
        return json.loads(self.witness_path.read_text(encoding='utf-8'))

    def to_metadata_dict(self) -> dict[str, Any]:
        return {
            'source_kind': self.source_kind,
            'level_id': self.level_id,
            'level_nmo': str(self.level_nmo),
            'nmo_sha256': self.nmo_sha256,
            'project_dir': str(self.project_dir) if self.project_dir is not None else None,
            'sector': self.sector,
            'ball': self.ball,
            'runtime_files': [rel for rel, _ in self.runtime_files],
            'sidecar_trusted': self.sidecar_trusted,
            'build_id': self.build_id,
            'notes': list(self.notes),
        }


def _collect_project_runtime_files(folder: Path) -> tuple[tuple[str, Path], ...]:
    deps = project.native_dynamics_dependencies(folder)
    out: list[tuple[str, Path]] = []
    for rel in deps:
        src = (folder / rel).resolve()
        if not src.is_file():
            raise ValueError(f'missing native dynamics runtime dependency: {src}')
        out.append((rel, src))
    return tuple(out)


def resolve_run_input(
    source: int | Path | str,
    nmo: Nmo,
    game: Path,
    *,
    sector: int = 1,
    ball: str | None = None,
    pack_project: bool = True,
    trust_sibling_project: bool = False,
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
        )

    src_path = Path(source).resolve()
    if src_path.is_dir():
        level_nmo = (
            project.pack(src_path, nmo).resolve()
            if pack_project
            else (src_path / 'Level_01.NMO').resolve()
        )
        if not level_nmo.is_file():
            raise ValueError(f'project level file not found: {level_nmo}')
        runtime_files = _collect_project_runtime_files(src_path)
        notes: list[str] = []
        if ball:
            eff_ball = str(ball)
        elif (src_path / 'route_sectors.json').is_file():
            eff_ball = project_sector_ball(src_path, sector_i)
        else:
            eff_ball = 'Wood'
        insp = project.inspect(src_path) if (src_path / 'manifest.json').is_file() else {}
        build_id = insp.get('build_id') if isinstance(insp, dict) else None
        sem_p = src_path / 'gameplay_semantics.json'
        rp_p = src_path / 'route_points.json'
        wit_p = src_path / 'routes_witness.json'
        return ResolvedRunInput(
            source_kind='project',
            level_id=None,
            level_nmo=level_nmo,
            nmo_sha256=project.digest(level_nmo),
            game=game_path,
            sector=sector_i,
            ball=eff_ball,
            project_dir=src_path,
            runtime_files=runtime_files,
            semantics_path=sem_p if sem_p.is_file() else None,
            route_points_path=rp_p if rp_p.is_file() else None,
            witness_path=wit_p if wit_p.is_file() else None,
            sidecar_trusted=True,
            build_id=build_id,
            notes=tuple(notes),
        )

    if not src_path.is_file():
        raise ValueError(f'source does not exist: {src_path}')

    # Bare `.nmo` file: refuse to silently trust unverified sibling JSON metadata.
    sibling_dir = src_path.parent
    has_siblings = any(
        (sibling_dir / name).is_file()
        for name in (
            'gameplay_semantics.json',
            'route_points.json',
            'routes_witness.json',
            'native_dynamics.json',
        )
    )
    notes_nmo: list[str] = []
    if trust_sibling_project and src_path.name == 'Level_01.NMO' and (sibling_dir / 'manifest.json').is_file():
        insp = project.inspect(sibling_dir)
        if insp.get('status') == 'passed':
            runtime_files = _collect_project_runtime_files(sibling_dir)
            eff_ball = (
                str(ball)
                if ball
                else (
                    project_sector_ball(sibling_dir, sector_i)
                    if (sibling_dir / 'route_sectors.json').is_file()
                    else 'Wood'
                )
            )
            sem_p = sibling_dir / 'gameplay_semantics.json'
            rp_p = sibling_dir / 'route_points.json'
            wit_p = sibling_dir / 'routes_witness.json'
            return ResolvedRunInput(
                source_kind='nmo',
                level_id=None,
                level_nmo=src_path,
                nmo_sha256=project.digest(src_path),
                game=game_path,
                sector=sector_i,
                ball=eff_ball,
                project_dir=sibling_dir,
                runtime_files=runtime_files,
                semantics_path=sem_p if sem_p.is_file() else None,
                route_points_path=rp_p if rp_p.is_file() else None,
                witness_path=wit_p if wit_p.is_file() else None,
                sidecar_trusted=True,
                build_id=insp.get('build_id'),
                notes=('verified sibling project build record',),
            )
        notes_nmo.append(
            f'ignored sibling project metadata because build record status is {insp.get("status")!r}'
        )
    elif has_siblings:
        notes_nmo.append(
            'bare .nmo input: sibling JSON metadata ignored (pass the project directory to trust project artifacts)'
        )

    eff_ball = str(ball) if ball else 'Wood'
    return ResolvedRunInput(
        source_kind='nmo',
        level_id=None,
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
    )


__all__ = [
    'RETAIL_START_BALLS',
    'ResolvedRunInput',
    'project_sector_ball',
    'resolve_run_input',
    'retail_start_ball',
]
