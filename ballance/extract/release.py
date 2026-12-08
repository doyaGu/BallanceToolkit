"""A release: a built level packed into its .nmo and passed by the level checks.

`core.project.pack_release` packs and validates; this adds the toolchain's
checks (`extract.check`) so the layers below `extract` stay free of them.
"""

from __future__ import annotations

from pathlib import Path

from ..core import project
from ..core.nmo import Nmo
from .check import check as check_level


def pack_release(
    folder: Path,
    output: Path,
    nmo: Nmo,
    *,
    compress: int = 9,
    optimize: bool = True,
    check: bool = True,
    strict: bool = False,
    block_codes: tuple[str, ...] | set[str] | list[str] = (),
) -> dict:
    """Pack `folder` into `output`, refusing it when the level checks fail.

    Optimizes CKMesh geometry, deduplicates non-Shadow identical meshes, and
    clusters meshes for zlib by default (`optimize=True`).
    With check=False only the pack's own validation runs, as in
    `core.project.pack_release`; `strict` and `block_codes` need the checks.
    """
    return project.pack_release(
        folder,
        output,
        nmo,
        compress=compress,
        optimize=optimize,
        checker=check_level if check else None,
        strict=strict,
        block_codes=block_codes,
    )
