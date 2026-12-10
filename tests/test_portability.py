"""What keeps the toolkit working the same on Windows, macOS and Linux."""

from __future__ import annotations

import ast
import os
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from ballance import studio

ROOT = Path(__file__).resolve().parents[1]
SOURCES = (
    'ballance',
    'scripts',
    'tests',
    'editor/ballance_editor',
    'editor/tests',
    'editor/run.py',
)
SUBPROCESS_CALLS = {'run', 'Popen', 'check_output', 'check_call'}
# `.open(...)` on these is not a text file's
NOT_FILES = {'os', 'webbrowser', 'Image', 'zipfile', 'tarfile', 'gzip', 'io', 'codecs'}


def _text_mode(mode: ast.expr | None) -> bool | None:
    if mode is None:
        return True
    if isinstance(mode, ast.Constant) and isinstance(mode.value, str):
        return 'b' not in mode.value
    return None  # not known here


def _platform_encoded(call: ast.Call) -> bool:
    """Whether call reads or writes text in the platform's encoding (cp1252 on
    most Windows machines) because it names none."""
    keywords = {keyword.arg for keyword in call.keywords}
    if 'encoding' in keywords or None in keywords:
        return False
    func = call.func
    name = func.attr if isinstance(func, ast.Attribute) else getattr(func, 'id', None)
    if name == 'read_text':
        return True
    if name == 'write_text':
        return bool(call.args)
    if name == 'open':
        if isinstance(func, ast.Attribute):
            if isinstance(func.value, ast.Name) and func.value.id in NOT_FILES:
                return False
            mode = call.args[0] if call.args else None
        else:
            mode = call.args[1] if len(call.args) > 1 else None
        mode = next((k.value for k in call.keywords if k.arg == 'mode'), mode)
        return _text_mode(mode) is True
    if (
        name in SUBPROCESS_CALLS
        and isinstance(func, ast.Attribute)
        and isinstance(func.value, ast.Name)
        and func.value.id == 'subprocess'
    ):
        return any(
            k.arg in ('text', 'universal_newlines')
            and isinstance(k.value, ast.Constant)
            and k.value.value
            for k in call.keywords
        )
    return False


def _python_files() -> list[Path]:
    files: list[Path] = []
    for name in SOURCES:
        path = ROOT / name
        if path.is_file():
            files.append(path)
        elif path.is_dir():
            files += sorted(p for p in path.rglob('*.py') if 'node_modules' not in p.parts)
    return files


class EncodingTests(unittest.TestCase):
    def test_text_is_read_and_written_as_utf_8(self) -> None:
        found = []
        for path in _python_files():
            tree = ast.parse(path.read_text(encoding='utf-8'))
            for node in ast.walk(tree):
                if isinstance(node, ast.Call) and _platform_encoded(node):
                    found.append(f'{path.relative_to(ROOT).as_posix()}:{node.lineno}')
        self.assertEqual(found, [], "name encoding='utf-8' (and errors= for a process's output)")

    def test_the_check_sees_what_it_should(self) -> None:
        def flagged(source: str) -> bool:
            return _platform_encoded(ast.parse(source).body[0].value)

        self.assertTrue(flagged('path.read_text()'))
        self.assertTrue(flagged("open(name, 'w')"))
        self.assertTrue(flagged("path.open(newline='')"))
        self.assertTrue(flagged('subprocess.run(cmd, text=True)'))
        self.assertFalse(flagged("path.read_text(encoding='utf-8')"))
        self.assertFalse(flagged("open(name, 'rb')"))
        self.assertFalse(flagged("path.open('wb')"))
        self.assertFalse(flagged('Image.open(name)'))
        self.assertFalse(flagged('subprocess.run(cmd, capture_output=True)'))


class GameFinderTests(unittest.TestCase):
    def test_the_game_is_found_where_it_is_usually_installed(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            home = Path(tmp)
            game = home / 'Ballance'
            (game / '3D Entities').mkdir(parents=True)
            with (
                mock.patch.object(Path, 'home', return_value=home),
                mock.patch.dict(os.environ, {'WINEPREFIX': str(home / 'no-wine')}),
            ):
                self.assertIsNone(studio.find_game())  # no Gameplay.nmo: not the game
                (game / '3D Entities' / 'Gameplay.nmo').write_bytes(b'')
                self.assertEqual(studio.find_game(), game)
                self.assertIn(game, studio.game_candidates())

    @unittest.skipUnless(os.name == 'nt', 'Windows only')
    def test_program_files_comes_first_on_windows(self) -> None:
        first = studio.game_candidates()[0]
        self.assertEqual(first.name, 'Ballance')
        self.assertIn('Program Files', str(first))


if __name__ == '__main__':
    unittest.main()
