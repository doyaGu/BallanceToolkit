"""Explicit local authoring modules for a single CLI or editor process."""

import importlib.util
from pathlib import Path
import sys


def add_extensions(parser):
    parser.add_argument(
        '--extension',
        action='append',
        type=Path,
        default=[],
        metavar='FILE.py',
        help='Import a trusted Python file that registers map pieces or scripts. Repeatable.',
    )


def load_extensions(files):
    """Import by stem so sibling registrations run only once. Never read names from a map."""
    for file in files:
        path = Path(file).expanduser().resolve()
        if path.suffix != '.py' or not path.is_file() or not path.stem.isidentifier():
            raise ValueError(f'Expected a Python module file: {path}')
        name = path.stem
        if name in sys.modules:
            existing = getattr(sys.modules[name], '__file__', None)
            if not existing or Path(existing).resolve() != path:
                raise ValueError(
                    f'Extension name {name} conflicts with another module. Use a separate process.'
                )
            continue
        sys.path.insert(0, str(path.parent))
        try:
            spec = importlib.util.spec_from_file_location(name, path)
            module = importlib.util.module_from_spec(spec)
            sys.modules[name] = module
            try:
                spec.loader.exec_module(module)
            except BaseException:
                sys.modules.pop(name, None)
                raise
        finally:
            sys.path.remove(str(path.parent))
        # A piece adapter may import its siblings lazily when a draft is laid out.
        if str(path.parent) not in sys.path:
            sys.path.append(str(path.parent))
