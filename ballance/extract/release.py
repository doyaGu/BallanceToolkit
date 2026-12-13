"""A release: a built level packed into its .nmo and passed by the level checks.

`core.project.pack_release` packs and validates; this adds the toolchain's
checks (`extract.check`) so the layers below `extract` stay free of them.
"""

from __future__ import annotations

import json
from pathlib import Path

from ..core import project
from ..core.nmo import Nmo
from .check import check as check_level
from .scene import load
from .surfaces import inspect_surfaces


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

    With `optimize=True` (the default) libnmo leaves out the normals the game
    rebuilds bit for bit, strips DepthTestCubes colliders' UVs and clusters
    meshes for zlib; it no longer shares meshes or renumbers vertices, which
    scripts can see. The route build already shares the meshes it may and
    leaves out the normals of the meshes it draws (`route.build.derive_normals`).
    With check=False only the pack's own validation runs, as in
    `core.project.pack_release`; `strict` and `block_codes` need the checks.
    """

    def checked(level, runner):
        report = check_level(level, runner)
        snapshot = folder / project.ROUTE_SNAPSHOT
        if snapshot.is_file():
            route = json.loads(snapshot.read_text(encoding='utf-8'))
            props = route.get('props', [])
            if 'surface_checks' in route or any(
                p.get('shadow') in ('deck', 'layered') for p in props
            ):
                result = inspect_surfaces(
                    load(level, runner, hidden=True),
                    route.get('surface_checks', {'receivers': []}),
                    props=props,
                )
                for item in result['findings']:
                    report.add(
                        item.get('severity', 'error'),
                        item['kind'],
                        f'Packed surface check: {item}',
                        finding=item,
                    )
        return report

    return project.pack_release(
        folder,
        output,
        nmo,
        compress=compress,
        optimize=optimize,
        checker=checked if check else None,
        strict=strict,
        block_codes=block_codes,
    )
