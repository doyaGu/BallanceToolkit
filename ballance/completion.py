"""Tab completion for zsh and bash: `ballance completion zsh` prints a script
that completes every command, its options, and the values that have a fixed
set (piece names, settings, choices), with files and folders for levels and
paths.

The script is written once from the parser, so a tab press runs no Python;
write it again after updating the toolkit.
"""

from __future__ import annotations

import argparse
import contextlib
import io
import re
import shlex
from dataclasses import dataclass, field
from pathlib import Path

LEVELS = 'level'  # an original level's number, or a file or folder
FILES = 'files'
# positionals taking a level, a file or a folder, by name
LEVEL_NAMES = {'level', 'expected', 'actual', 'source', 'project'}
PATH_NAMES = {'dir', 'folder', 'route', 'manifest', 'graph', 'value'}
OPTION = re.compile(r'(?<![\w-])(--?[A-Za-z][\w-]*)')
# options that take a path whatever their type, and the metavars that name one
PATH_OPTIONS = {'--nmo', '--game', '--out', '--output', '-o', '--elements', '--route', '--level'}
PATH_METAVARS = {
    'PNG',
    'DIR',
    'FILE',
    'PATH',
    'GAME',
    'NMO',
    'OUT',
    'OUTPUT',
    'JSON',
    'CSV',
    'LEVEL',
    'FOLDER',
    'ROUTE',
    'GLB',
    'ELEMENTS',
}


@dataclass
class Command:
    name: str
    help: str
    options: list[str] = field(default_factory=list)
    # option -> FILES or the words it takes; options taking no value are left out
    values: dict[str, str | list[str]] = field(default_factory=dict)
    # what each positional takes, in order: LEVELS, FILES or words
    positionals: list[str | list[str]] = field(default_factory=list)


def _value(action: argparse.Action) -> str | list[str] | None:
    """What an option or positional takes, for completion."""
    if action.choices and not isinstance(action, argparse._SubParsersAction):
        return [str(choice) for choice in action.choices]
    if action.nargs == 0:
        return None
    if action.type is Path or isinstance(action.type, type) and issubclass(action.type, Path):
        return FILES
    return ''


def _from_parser(name: str, help_text: str, parser: argparse.ArgumentParser) -> Command:
    command = Command(name, help_text)
    for action in parser._actions:
        if isinstance(action, argparse._HelpAction):
            command.options += action.option_strings
            continue
        if isinstance(action, argparse._SubParsersAction):
            command.positionals.append(list(action.choices))
            # a nested command's own positionals follow, with the first that has some
            for sub in action.choices.values():
                nested = _from_parser(name, help_text, sub)
                for option in nested.options:
                    if option not in command.options:
                        command.options.append(option)
                command.values.update(nested.values)
                if nested.positionals and len(command.positionals) == 1:
                    command.positionals += nested.positionals
            continue
        value = _value(action)
        if value == '' and PATH_OPTIONS & set(action.option_strings):
            value = FILES
        if action.option_strings:
            command.options += action.option_strings
            if value is not None and value != '':
                for option in action.option_strings:
                    command.values[option] = value
            elif value == '':
                for option in action.option_strings:
                    command.values[option] = ''
            continue
        if value not in (None, ''):
            command.positionals.append(value)
        elif action.dest in LEVEL_NAMES:
            command.positionals.append(LEVELS)
        elif action.dest in PATH_NAMES:
            command.positionals.append(FILES)
        else:
            command.positionals.append('')
    return command


def _script_command(name: str, help_text: str) -> Command:
    """A script's options, read from its --help; every value is a path."""
    from . import studio

    text = io.StringIO()
    try:
        with contextlib.redirect_stdout(text), contextlib.redirect_stderr(io.StringIO()):
            studio.run_script(name, ['--help'])
    except BaseException:  # noqa: BLE001 (a script that cannot load still gets a name)
        pass
    command = Command(name, help_text, positionals=[LEVELS])
    usage_and_options = text.getvalue()
    for line in usage_and_options.splitlines():
        stripped = line.strip()
        if not stripped.startswith('-'):
            continue
        head = stripped.split('  ', 1)[0]
        names = OPTION.findall(head)
        command.options += [n for n in names if n not in command.options]
        metavar = re.search(r'--?[\w-]+[ =]([A-Z_]+)', head)
        if metavar is None:
            continue
        pathy = metavar[1] in PATH_METAVARS or PATH_OPTIONS & set(names)
        for option in names:
            command.values[option] = FILES if pathy else ''
    return command


def commands() -> list[Command]:
    """Every command, as the help page groups them."""
    from . import cli, studio

    parser = cli.build_parser()
    subparsers = next(a for a in parser._actions if isinstance(a, argparse._SubParsersAction))
    found: dict[str, Command] = {}
    for name, command in cli.CLI_COMMANDS.items():
        found[name] = _from_parser(name, command.help, subparsers.choices[name])
    for name, script in studio.SCRIPT_COMMANDS.items():
        found[name] = _script_command(name, script.help)
    pieces = found.get('pieces')
    if pieces is not None and pieces.positionals:
        pieces.positionals[0] = piece_names()
    ordered = [name for _, names in cli.COMMAND_GROUPS for name in names if name in found]
    return [found[name] for name in ordered]


def piece_names() -> list[str]:
    from .route import guide

    names = []
    for entry in guide.entries():
        key = entry['id'].split(':', 1)[1] if entry['id'].startswith('module:') else entry['id']
        if key not in names:
            names.append(key)
    return names


def _words(value: str | list[str]) -> str:
    if isinstance(value, list):
        return 'words:' + ' '.join(value)
    return value


def zsh_script(found: list[Command]) -> str:
    lines = [
        '#compdef ballance',
        '# Written by `ballance completion zsh`; write it again after updating the toolkit.',
        '',
        '_ballance() {',
        '  local -a commands',
        '  commands=(',
    ]
    for command in found:
        described = command.name + ':' + command.help.replace(':', '\\:')
        lines.append(f'    {shlex.quote(described)}')
    lines += [
        '  )',
        '  if (( CURRENT == 2 )); then',
        "    _describe -t commands 'ballance command' commands",
        '    return',
        '  fi',
        '  local cmd=${words[2]} cur=${words[CURRENT]} prev=${words[CURRENT-1]}',
        '  local -a opts kinds',
        '  local -A vals',
        '  case $cmd in',
    ]
    for command in found:
        vals = ' '.join(
            f'{shlex.quote(option)} {shlex.quote(_words(value))}'
            for option, value in command.values.items()
        )
        kinds = ' '.join(shlex.quote(_words(kind)) for kind in command.positionals)
        lines.append(f'    {shlex.quote(command.name)})')
        lines.append(f'      opts=({" ".join(shlex.quote(o) for o in command.options)})')
        lines.append(f'      vals=({vals})')
        lines.append(f'      kinds=({kinds}) ;;')
    lines += [
        '    *) return 1 ;;',
        '  esac',
        '  if [[ $prev == -* ]] && (( ${+vals[$prev]} )); then',
        '    _ballance_value ${vals[$prev]}',
        '    return',
        '  fi',
        '  if [[ $cur == -* ]]; then',
        '    compadd -- $opts',
        '    return',
        '  fi',
        '  local i n=0',
        '  for (( i = 3; i < CURRENT; i++ )); do',
        '    if [[ ${words[i]} == -* ]]; then',
        '      (( ${+vals[${words[i]}]} )) && (( i++ ))',
        '    else',
        '      (( n++ ))',
        '    fi',
        '  done',
        '  (( n < ${#kinds} )) && _ballance_value ${kinds[n+1]}',
        '}',
        '',
        '_ballance_value() {',
        '  case $1 in',
        '    level) compadd -- {1..13}; _files ;;',
        '    files) _files ;;',
        '    words:*) compadd -- ${=1#words:} ;;',
        '  esac',
        '}',
        '',
        'if [[ $zsh_eval_context[-1] == loadautofunc ]]; then',
        '  _ballance "$@"',
        'else',
        '  compdef _ballance ballance',
        'fi',
        '',
    ]
    return '\n'.join(lines)


def _bash_value(value: str | list[str]) -> str:
    """A value kind with no spaces, for bash 3.2's plain strings: words joined by commas."""
    return 'words:' + ','.join(value) if isinstance(value, list) else value


def bash_script(found: list[Command]) -> str:
    """Bash 3.2 (macOS's) and later: no associative arrays, so each command's
    valued options are one string of ' option=kind ' pairs."""
    names = ' '.join(command.name for command in found)
    lines = [
        '# Written by `ballance completion bash`; write it again after updating the toolkit.',
        '_ballance_value() {',
        '  local cur=$2',
        '  case $1 in',
        '    level) COMPREPLY=($(compgen -W "$(seq 1 13)" -- "$cur") $(compgen -f -- "$cur")) ;;',
        '    files) COMPREPLY=($(compgen -f -- "$cur")) ;;',
        '    words:*) local w=${1#words:}; COMPREPLY=($(compgen -W "${w//,/ }" -- "$cur")) ;;',
        '  esac',
        '}',
        '',
        '_ballance_kind() {  # the kind of value option $1 takes, if it takes one',
        '  case " $vals " in',
        '    *" $1="*) local v=${vals#* $1=}; echo "${v%% *}"; return 0 ;;',
        '  esac',
        '  return 1',
        '}',
        '',
        '_ballance() {',
        '  local cur=${COMP_WORDS[COMP_CWORD]} prev=${COMP_WORDS[COMP_CWORD-1]}',
        '  COMPREPLY=()',
        '  if (( COMP_CWORD == 1 )); then',
        f'    COMPREPLY=($(compgen -W {shlex.quote(names)} -- "$cur"))',
        '    return',
        '  fi',
        '  local opts vals kinds',
        '  case ${COMP_WORDS[1]} in',
    ]
    for command in found:
        vals = ' '.join(
            f'{option}={_bash_value(value)}' for option, value in command.values.items()
        )
        kinds = ' '.join(shlex.quote(_bash_value(kind)) for kind in command.positionals)
        lines.append(f'    {shlex.quote(command.name)})')
        lines.append(f'      opts={shlex.quote(" ".join(command.options))}')
        lines.append(f'      vals={shlex.quote(vals)}')
        lines.append(f'      kinds=({kinds}) ;;')
    lines += [
        '    *) return ;;',
        '  esac',
        '  local kind',
        '  if [[ $prev == -* ]] && kind=$(_ballance_kind "$prev"); then',
        '    _ballance_value "$kind" "$cur"',
        '    return',
        '  fi',
        '  if [[ $cur == -* ]]; then',
        '    COMPREPLY=($(compgen -W "$opts" -- "$cur"))',
        '    return',
        '  fi',
        '  local i=2 n=0',
        '  while (( i < COMP_CWORD )); do',
        '    if [[ ${COMP_WORDS[i]} == -* ]]; then',
        '      _ballance_kind "${COMP_WORDS[i]}" >/dev/null && i=$((i + 1))',
        '    else',
        '      n=$((n + 1))',
        '    fi',
        '    i=$((i + 1))',
        '  done',
        '  if (( n < ${#kinds[@]} )); then _ballance_value "${kinds[n]}" "$cur"; fi',
        '}',
        'complete -o filenames -F _ballance ballance',
        '',
    ]
    return '\n'.join(lines)


def _ps(text: str) -> str:
    """A PowerShell single-quoted string."""
    return "'" + text.replace("'", "''") + "'"


def _ps_value(value: str | list[str]) -> str:
    """A value kind as one string, words as 'words:a b c': PowerShell would
    flatten an array of one array."""
    return _ps(_words(value))


def powershell_script(found: list[Command]) -> str:
    """PowerShell 5.1 and 7: a native argument completer.  Where it offers
    nothing PowerShell completes file names itself."""
    lines = [
        '# Written by `ballance completion powershell`; write it again after updating the toolkit.',
        '$BallanceCommands = [ordered]@{',
    ]
    for command in found:
        vals = '; '.join(f'{_ps(o)} = {_ps_value(v)}' for o, v in command.values.items())
        kinds = ', '.join(_ps_value(kind) for kind in command.positionals)
        options = ', '.join(_ps(o) for o in command.options)
        lines.append(
            f'  {_ps(command.name)} = @{{ Help = {_ps(command.help)}; '
            f'Options = @({options}); Values = @{{{vals}}}; Kinds = @({kinds}) }}'
        )
    lines += [
        '}',
        '',
        'function Get-BallanceValue($Kind, $Word) {',
        "  if ($Kind -like 'words:*') {",
        '    return $Kind.Substring(6) -split \' \' | Where-Object { $_ -like "$Word*" }',
        '  }',
        "  if ($Kind -eq 'level') {",
        '    $numbers = 1..13 | ForEach-Object { "$_" } | Where-Object { $_ -like "$Word*" }',
        '    $paths = Get-ChildItem -Path "$Word*" -ErrorAction SilentlyContinue |',
        '      ForEach-Object { Resolve-Path -Relative $_.FullName }',
        '    return @($numbers) + @($paths)',
        '  }',
        "  if ($Kind -eq 'files') {",
        '    return Get-ChildItem -Path "$Word*" -ErrorAction SilentlyContinue |',
        '      ForEach-Object { Resolve-Path -Relative $_.FullName }',
        '  }',
        '  return @()',
        '}',
        '',
        'function Get-BallanceCompletion([string[]]$Words, [string]$Word) {',
        '  # Words: what is typed after `ballance`, the word being completed last',
        '  if ($Words.Count -le 1) {',
        '    return $BallanceCommands.Keys | Where-Object { $_ -like "$Word*" }',
        '  }',
        '  $command = $BallanceCommands[$Words[0]]',
        '  if ($null -eq $command) { return @() }',
        '  $previous = $Words[$Words.Count - 2]',
        "  if ($previous -like '-*' -and $command.Values.Contains($previous)) {",
        '    return Get-BallanceValue $command.Values[$previous] $Word',
        '  }',
        "  if ($Word -like '-*') {",
        '    return $command.Options | Where-Object { $_ -like "$Word*" }',
        '  }',
        '  $n = 0',
        '  for ($i = 1; $i -lt $Words.Count - 1; $i++) {',
        "    if ($Words[$i] -like '-*') {",
        '      if ($command.Values.Contains($Words[$i])) { $i++ }',
        '    } else { $n++ }',
        '  }',
        '  if ($n -lt $command.Kinds.Count) { return Get-BallanceValue $command.Kinds[$n] $Word }',
        '  return @()',
        '}',
        '',
        'Register-ArgumentCompleter -Native -CommandName ballance, ballance.exe -ScriptBlock {',
        '  param($wordToComplete, $commandAst, $cursorPosition)',
        '  $words = @($commandAst.CommandElements | Select-Object -Skip 1 |',
        '    Where-Object { $_.Extent.EndOffset -le $cursorPosition } | ForEach-Object { "$_" })',
        "  if ($wordToComplete -eq '') { $words += '' }",
        '  Get-BallanceCompletion $words $wordToComplete | ForEach-Object {',
        "    [System.Management.Automation.CompletionResult]::new($_, $_, 'ParameterValue', $_)",
        '  }',
        '}',
        '',
    ]
    return '\n'.join(lines)


SHELLS = {'zsh': zsh_script, 'bash': bash_script, 'powershell': powershell_script}

INSTALL = {
    'zsh': (
        'mkdir -p ~/.zfunc && ballance completion zsh > ~/.zfunc/_ballance\n'
        '# and in ~/.zshrc, before compinit:  fpath=(~/.zfunc $fpath)'
    ),
    'bash': (
        'ballance completion bash > ~/.ballance-completion.bash\n'
        '# and in ~/.bashrc:  source ~/.ballance-completion.bash'
    ),
    'powershell': (
        'ballance completion powershell > $HOME\\ballance-completion.ps1\n'
        '# and in your profile (notepad $PROFILE):  . $HOME\\ballance-completion.ps1'
    ),
}
