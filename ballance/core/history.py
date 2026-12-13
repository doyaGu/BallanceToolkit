"""Inspect and compress generated build history, retaining the newest generations."""

import hashlib
import re
import zipfile

from .project import BUILD_RECORD, ROUTE_SNAPSHOT


def _inventory(folder):
    history = folder / '.history'
    if folder.is_symlink() or history.is_symlink() or not (folder / BUILD_RECORD).is_file():
        raise ValueError('Expected a built project and a local .history directory')
    if not history.exists():
        return [], []
    eligible = []
    skipped = []
    for entry in sorted(history.iterdir()):
        if (
            entry.is_symlink()
            or not entry.is_dir()
            or not re.fullmatch('[0-9a-f]{32}', entry.name)
            or not all(
                (entry / key).is_file() for key in (BUILD_RECORD, ROUTE_SNAPSHOT, 'manifest.json')
            )
        ):
            skipped.append(entry.name)
            continue
        files = {}
        for f in sorted(entry.rglob('*')):
            if f.is_symlink() or not f.is_file():
                break
            stat = f.stat()
            files[f] = (stat.st_ino, stat.st_mtime_ns, stat.st_size)
        else:
            eligible.append((entry, files))
            continue
        skipped.append(entry.name)
    eligible.sort(key=lambda item: (item[0] / BUILD_RECORD).stat().st_mtime_ns, reverse=True)
    return eligible, skipped


def _verify(archive, folder, files):
    with zipfile.ZipFile(archive) as z:
        if z.namelist() != [p.relative_to(folder).as_posix() for p in files]:
            raise ValueError('History archive contents differ')
        for p in files:
            with z.open(p.relative_to(folder).as_posix()) as packed, p.open('rb') as original:
                if (
                    hashlib.file_digest(packed, 'sha256').digest()
                    != hashlib.file_digest(original, 'sha256').digest()
                ):
                    raise ValueError(f'History archive mismatch: {p}')


def compact_history(folder, *, keep=2, archive=None, prune=False):
    """Dry run by default. Never replace an archive or prune without a byte-verified copy."""
    if type(keep) is not int or keep < 0 or (prune and archive is None):
        raise ValueError('keep must be nonnegative and pruning requires a new archive')
    folder = folder.absolute()
    if archive is not None and (
        archive.resolve().is_relative_to(folder.resolve()) or archive.suffix.lower() != '.zip'
    ):
        raise ValueError('Choose a new ZIP outside the project folder')
    lock = folder.parent / f'.{folder.name}.build-lock'
    try:
        if archive is not None:
            lock.mkdir()
        elif lock.exists():
            raise FileExistsError(lock)
    except FileExistsError as e:
        raise ValueError(f'Active build lock: {lock}') from e
    try:
        generations, skipped = _inventory(folder)
        selected = generations[keep:]
        files = {p: s for _, group in selected for p, s in group.items()}
        report = dict(
            kept=min(keep, len(generations)),
            skipped=skipped,
            selected=[p.name for p, _ in selected],
            files=len(files),
            bytes=sum(s[2] for s in files.values()),
            pruned=0,
        )
        if archive is None or not files:
            return report
        with zipfile.ZipFile(archive, 'x', zipfile.ZIP_DEFLATED, compresslevel=3) as z:
            for p in files:
                z.write(p, p.relative_to(folder).as_posix())
        _verify(archive, folder, files)
        report.update(archive=str(archive), archive_bytes=archive.stat().st_size)
        if prune:
            if _inventory(folder)[0] != generations:
                raise ValueError('History changed during archiving, retaining originals')
            for entry, group in selected:
                for p, original in group.items():
                    stat = p.lstat()
                    if (stat.st_ino, stat.st_mtime_ns, stat.st_size) != original:
                        raise ValueError(f'File changed during archiving, retained: {p}')
                    p.unlink()
                entry.rmdir()
                report['pruned'] += 1
        return report
    finally:
        if archive is not None:
            lock.rmdir()
