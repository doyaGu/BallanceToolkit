"""The `ballance` help page, its command groups, and tab completion."""

from __future__ import annotations

import contextlib
import io
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

from ballance import cli, completion, studio


def _run(argv: list[str]) -> tuple[int, str, str]:
    out, err = io.StringIO(), io.StringIO()
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
        try:
            code = cli.main(argv)
        except SystemExit as stop:
            code = int(stop.code or 0)
    return code, out.getvalue(), err.getvalue()


class HelpPageTests(unittest.TestCase):
    def test_every_command_is_in_one_group_or_hidden(self) -> None:
        grouped = [name for _, names in cli.COMMAND_GROUPS for name in names]
        self.assertEqual(len(grouped), len(set(grouped)))
        every = set(cli.CLI_COMMANDS) | set(studio.SCRIPT_COMMANDS)
        self.assertEqual(set(grouped) | set(cli.HIDDEN_COMMANDS), every)
        self.assertFalse(set(grouped) & set(cli.HIDDEN_COMMANDS))

    def test_the_page_starts_with_what_to_run_and_lists_commands_by_group(self) -> None:
        code, out, _ = _run([])
        self.assertEqual(code, 0)
        self.assertLess(out.index('start here:'), out.index('make a level:'))
        for title, names in cli.COMMAND_GROUPS:
            self.assertIn(f'\n{title}:\n', out)
            for name in names:
                self.assertRegex(out, rf'\n  {name} +\S')
        self.assertNotIn('init ', out)
        self.assertEqual([line for line in out.splitlines() if len(line) > 100], [])

    def test_a_misspelled_command_names_the_one_meant(self) -> None:
        code, _, err = _run(['instal'])
        self.assertEqual(code, 2)
        self.assertIn("no command 'instal'; did you mean install?", err)
        code, _, err = _run(['zzz'])
        self.assertEqual((code, 'did you mean' in err), (2, False))

    def test_a_level_argument_may_be_a_path(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            level = Path(tmp) / 'Level_01.NMO'
            level.write_bytes(b'')
            self.assertEqual(cli._level_file(level, None), (level, None))
        with self.assertRaisesRegex(ValueError, 'original level'):
            cli._level_file('3', None)


class CompletionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.found = completion.commands()
        cls.by_name = {command.name: command for command in cls.found}

    def test_every_listed_command_is_completed(self) -> None:
        grouped = [name for _, names in cli.COMMAND_GROUPS for name in names]
        self.assertEqual([command.name for command in self.found], grouped)

    def test_values_with_a_fixed_set_complete_as_words(self) -> None:
        pieces = self.by_name['pieces']
        self.assertIn('rail', pieces.positionals[0])
        self.assertIn('P_Modul_03', pieces.positionals[0])
        config = self.by_name['config']
        self.assertEqual(config.positionals[0], ['show', 'path', 'set', 'unset'])
        self.assertIn('game', config.positionals[1])
        self.assertEqual(self.by_name['compare'].positionals, [completion.LEVELS] * 2)
        try_command = self.by_name['try']
        self.assertEqual(try_command.values['--nmo'], completion.FILES)
        self.assertEqual(try_command.values['--sector'], '')
        self.assertNotIn('--json', try_command.values)
        play = self.by_name['play']
        self.assertEqual((play.values['--shot'], play.values['--sector']), (completion.FILES, ''))

    @unittest.skipUnless(Path('/bin/bash').is_file(), 'no bash')
    def test_the_bash_script_completes_in_bash(self) -> None:
        script = completion.bash_script(self.found)
        probe = (
            'source /dev/stdin\n'
            't() { COMP_WORDS=("$@"); COMP_CWORD=$((${#COMP_WORDS[@]}-1)); _ballance;'
            ' echo "${COMPREPLY[*]}"; }\n'
            't ballance pieces ra\nt ballance config set ga\nt ballance try --sec\n'
            't ballance try --sector ""\nt ballance completion ""\n'
        )
        done = subprocess.run(
            ['/bin/bash', '-c', probe],
            input=script,
            capture_output=True,
            text=True,
            check=True,
            encoding='utf-8',
            errors='replace',
        )
        self.assertEqual(
            done.stdout.splitlines(),
            ['rail rail_turn rail_path', 'game', '--sector', '', 'zsh bash powershell'],
        )

    @unittest.skipUnless(shutil.which('zsh'), 'no zsh')
    def test_the_zsh_script_completes_in_zsh(self) -> None:
        script = completion.zsh_script(self.found)
        probe = (
            'compdef() { :; }\n'
            'source /dev/stdin\n'
            'compadd() { local i=${@[(i)--]}; print -rn -- "${@[i+1,-1]} "; }\n'
            '_files() { print -rn -- "<files> "; }\n'
            't() { words=("$@"); CURRENT=$#words; _ballance; print; }\n'
            "t ballance config set ''\nt ballance try --nmo ''\nt ballance completion ''\n"
        )
        done = subprocess.run(
            ['zsh', '-f', '-c', probe],
            input=script,
            capture_output=True,
            text=True,
            check=True,
            encoding='utf-8',
            errors='replace',
        )
        self.assertEqual(
            [line.strip() for line in done.stdout.splitlines()],
            ['nmo game elements', '<files>', 'zsh bash powershell'],
        )

    @unittest.skipUnless(shutil.which('pwsh') or shutil.which('powershell'), 'no PowerShell')
    def test_the_powershell_script_completes_in_powershell(self) -> None:
        script = completion.powershell_script(self.found)
        probe = (
            '$ErrorActionPreference = "Stop"\n'
            + script
            + '\n(Get-BallanceCompletion @("pieces", "ra") "ra") -join " "'
            + '\n(Get-BallanceCompletion @("config", "set", "ga") "ga") -join " "'
            + '\n(Get-BallanceCompletion @("try", "--sec") "--sec") -join " "'
            + '\n(Get-BallanceCompletion @("try", "--sector", "") "") -join " "'
            + '\n(Get-BallanceCompletion @("completion", "") "") -join " "'
            + '\n(Get-BallanceCompletion @("ins") "ins") -join " "\n'
        )
        with tempfile.TemporaryDirectory() as tmp:
            file = Path(tmp) / 'probe.ps1'
            file.write_text(probe, encoding='utf-8')
            shell = shutil.which('pwsh') or shutil.which('powershell')
            done = subprocess.run(
                [shell, '-NoProfile', '-NonInteractive', '-File', str(file)],
                capture_output=True,
                text=True,
                encoding='utf-8',
                errors='replace',
                check=True,
                cwd=tmp,
            )
        self.assertEqual(
            [line.strip() for line in done.stdout.splitlines()],
            ['rail rail_turn rail_path', 'game', '--sector', '', 'zsh bash powershell', 'install'],
        )

    def test_the_command_prints_the_script_or_how_to_install_it(self) -> None:
        code, out, _ = _run(['completion', 'zsh'])
        self.assertEqual(code, 0)
        self.assertTrue(out.startswith('#compdef ballance'))
        code, out, _ = _run(['completion'])
        self.assertEqual(code, 0)
        self.assertIn('ballance completion', out)


if __name__ == '__main__':
    unittest.main()
