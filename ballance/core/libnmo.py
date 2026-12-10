"""Where libnmo is: its nmo CLI and the Virtools tables in its `data/`.

The toolchain is a project of its own and reaches libnmo only from outside:
through the nmo executable, the shared library beside it and the metadata
tables the CLI reads.  This module is the one place that knows where to look.

The CLI is `$NMO`, `$NMO_BIN`, `$NMO_TEST_CLI`, the one saved with
`ballance config`, or `nmo` on PATH.  The data directory is `$NMO_DATA_DIR`,
else found from the CLI the way nmo finds its own (`share/libnmo/data` of an
install, `data/` of a build tree), else `$LIBNMO_ROOT/data` of a libnmo
checkout.
"""

from __future__ import annotations

import os
import shutil
from pathlib import Path

from . import config

DATA_MARKER = 'virtools_building_blocks.json'
CLI_VARIABLES = ('NMO', 'NMO_BIN', 'NMO_TEST_CLI')
NO_DATA_HINT = (
    "libnmo's data directory was not found: `ballance config set nmo /path/to/build/cli/nmo`"
    ' (or set NMO_DATA_DIR, or LIBNMO_ROOT to a libnmo checkout)'
)
_BESIDE_CLI = ('../share/libnmo/data', '../data', '../../data')  # as nmo_tool_session.c


def cli_candidates() -> list[str]:
    """The nmo executables configured in the environment or saved with
    `ballance config`, most specific first."""
    found = [os.environ[name] for name in CLI_VARIABLES if os.environ.get(name)]
    try:
        saved = config.resolved().get('nmo')
    except ValueError:  # a broken settings file: `ballance config` reports it
        saved = None
    if saved is not None:
        found.append(saved[0])
    on_path = shutil.which('nmo')
    if on_path:
        found.append(on_path)
    return found


def _holds_tables(folder: Path) -> bool:
    return (folder / DATA_MARKER).is_file()


def data_beside(executable: str | os.PathLike | None) -> Path | None:
    """The data directory an nmo executable reads when no override is given."""
    if not executable:
        return None
    path = Path(shutil.which(str(executable)) or executable)
    if not path.is_file():
        return None
    home = path.resolve().parent
    for relative in _BESIDE_CLI:
        folder = (home / relative).resolve()
        if _holds_tables(folder):
            return folder
    return None


def data_dir(executable: str | os.PathLike | None = None) -> Path | None:
    """libnmo's `data/` (BB, operation and parameter tables), or None."""
    raw = os.environ.get('NMO_DATA_DIR')
    if raw and Path(raw).is_dir():
        return Path(raw).resolve()
    for candidate in [executable, *cli_candidates()]:
        found = data_beside(candidate)
        if found is not None:
            return found
    root = os.environ.get('LIBNMO_ROOT')
    if root and _holds_tables(Path(root) / 'data'):
        return (Path(root) / 'data').resolve()
    return None


def pin_data_dir(executable: str | os.PathLike | None = None) -> Path | None:
    """Set NMO_DATA_DIR for this process and its children, if it is not set.

    nmo reads `./data` of its working directory before the tables beside it,
    and this repository's own `data/` (catalogs, not tables) would win when
    nmo runs from here; pinning the tables keeps every child on libnmo's.
    """
    if os.environ.get('NMO_DATA_DIR'):
        return Path(os.environ['NMO_DATA_DIR'])
    found = data_dir(executable)
    if found is not None:
        os.environ['NMO_DATA_DIR'] = str(found)
    return found


def require_data_dir(executable: str | os.PathLike | None = None) -> Path:
    """data_dir(), or an error that says how to point at libnmo."""
    found = data_dir(executable)
    if found is None:
        raise RuntimeError(NO_DATA_HINT)
    return found
