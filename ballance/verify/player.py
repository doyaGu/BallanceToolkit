"""Exercise native Ballanced + BML+ or Windows Player in an isolated copy."""

import configparser
import os
import re
import shutil
import subprocess
import tempfile
import time
from pathlib import Path

from ..core.behavior_graph import script_rules
from ..core.project import digest
from ..runtime import harness


def stage_player(game, level, folder, *, direct=False, nmo=None, original=False):
    """Stage game data and stock building blocks, excluding saves, mods and prior logs."""
    game = game.resolve()
    folder = folder.resolve()
    if folder.is_relative_to(game) or folder.exists():
        raise ValueError('Choose a fresh working directory outside the game')
    player = game / 'Bin' / ('Player.exe.orig' if original else 'Player.exe')
    target = Path('3D Entities/Level/Level_01.NMO')
    for src in (player, game / 'base.cmo', game / '3D Entities/Gameplay.nmo', level):
        if not src.is_file():
            raise ValueError(f'Missing client input: {src}')
    kinds = {
        '3D Entities': {'.nmo'},
        'Textures': {'.bmp', '.tga', '.jpg', '.jpc', '.avi', '.png'},
        'Sounds': {'.wav', '.mp3'},
        'Text': {'.txt'},
        'Bin': {'.dll', '.bmp', '.ini'},
        'RenderEngines': {'.dll', '.ini'},
        'Managers': {'.dll'},
        'Plugins': {'.dll'},
        'BuildingBlocks': {'.dll'},
    }
    blocks = {name.casefold() for name in script_rules()['retail_stock_dlls']}
    folder.mkdir()
    for name, extensions in kinds.items():
        for p in (game / name).rglob('*'):
            if (
                p.is_symlink()
                or not p.is_file()
                or (p.name != '_marker_' and p.suffix.lower() not in extensions)
            ):
                continue
            if name == 'Bin' and p.parent != game / 'Bin':
                continue
            if (
                name == 'BuildingBlocks'
                and p.name != '_marker_'
                and p.name.casefold() not in blocks
            ):
                continue
            rel = p.relative_to(game)
            if rel.as_posix().casefold() == target.as_posix().casefold():
                continue
            dest = folder / rel
            dest.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(p, dest)
    binary = folder / 'Bin/Player.exe'
    binary.parent.mkdir(exist_ok=True)
    shutil.copyfile(player, binary)
    for name in ('Database.tdb', 'Dsetup.dll'):
        if (game / name).is_file():
            shutil.copyfile(game / name, folder / name)
    (folder / target).parent.mkdir(exist_ok=True, parents=True)
    shutil.copyfile(level, folder / target)
    if direct:
        harness.write(folder / 'base.cmo', nmo)
    else:
        shutil.copyfile(game / 'base.cmo', folder / 'base.cmo')
    return dict(
        map_sha256=digest(folder / target),
        player_sha256=digest(binary),
        base_sha256=digest(folder / 'base.cmo'),
        player=player.name,
        startup='test harness' if direct else 'original menu',
    )


def stage_ballanced(game, level, runtime, folder):
    """Materialize a native runtime without a user's mods, logs, saves or settings."""
    game, runtime, folder = game.resolve(), runtime.resolve(), folder.resolve()
    if folder.exists() or any(folder.is_relative_to(p) for p in (game, runtime)):
        raise ValueError('Use a fresh folder outside the game and Ballanced runtime')
    player = Path('Bin/Player.exe' if os.name == 'nt' else 'Bin/Player')
    managers = [
        p
        for p in (runtime / 'Managers').glob('*BMLPlus.*')
        if p.is_file() and p.suffix.lower() in {'.dylib', '.so', '.dll'}
    ]
    if not (runtime / player).is_file() or len(managers) != 1:
        raise ValueError(
            f'Expected native Ballanced with Bin/Player and one BML+ manager in {runtime}'
        )
    for rel in ('base.cmo', '3D Entities/Gameplay.nmo'):
        if not (game / rel).is_file():
            raise ValueError(f'Missing Ballance game data: {game / rel}')
    folder.mkdir()
    for name in (
        'BuildingBlocks',
        'Managers',
        'Plugins',
        'RenderEngines',
        'ModLoader/Fonts',
        'Bin/data',
    ):
        if (runtime / name).is_dir():
            shutil.copytree(runtime / name, folder / name)
    binary = folder / player
    binary.parent.mkdir(exist_ok=True)
    shutil.copy2(runtime / player, binary)
    for p in (runtime / 'Bin').iterdir():
        if p.is_file() and (p.suffix.lower() in ('.dylib', '.dll', '.so') or '.so.' in p.name):
            shutil.copy2(p, binary.parent / p.name)
    for name in ('3D Entities', 'Sounds', 'Sounds_low', 'Text', 'Textures'):
        if (game / name).is_dir():
            shutil.copytree(game / name, folder / name)
    shutil.copyfile(game / 'base.cmo', folder / 'base.cmo')
    if (game / 'Database.tdb').is_file():
        shutil.copyfile(game / 'Database.tdb', folder / 'Database.tdb')
    loader = folder / 'ModLoader'
    for name in ('Mods', 'Maps', 'Configs'):
        (loader / name).mkdir(parents=True)
    if (runtime / 'ModLoader/BML.abi.json').is_file():
        shutil.copyfile(runtime / 'ModLoader/BML.abi.json', loader / 'BML.abi.json')
    target = loader / 'Maps/Toolkit.nmo'
    shutil.copyfile(level, target)
    script = Path(__file__).with_name('ToolkitProbe.mod.as')
    shutil.copyfile(script, loader / 'Mods' / script.name)
    # BML+ randomizes the sky and bonus by default. Level 1 also enables tutorial prompts.
    (loader / 'Configs/BML.cfg').write_text('CustomMap {\n\tI LevelNumber 2\n}\n', encoding='utf-8')
    config = configparser.ConfigParser(interpolation=None)
    config.optionxform = str
    config.read(runtime / 'Bin/Player.ini', encoding='utf-8-sig')
    config.read_dict(
        {
            'Startup': {'ManualSetup': '0', 'LogMode': '1', 'Verbose': '1'},
            'Graphics': {'FullScreen': '0'},
            'Window': {'ClipCursor': '0', 'AlwaysHandleInput': '1'},
            'Game': {'SkipOpening': '1'},
        }
    )
    with (binary.parent / 'Player.ini').open('w', encoding='utf-8') as out:
        config.write(out)
    return dict(
        platform='Ballanced + BML+',
        startup='BML+ custom map',
        map_name=level.name,
        probe_sha256=digest(script),
        player=player.name,
        player_sha256=digest(binary),
        loader_sha256=digest(folder / 'Managers' / managers[0].name),
        base_sha256=digest(folder / 'base.cmo'),
        map_sha256=digest(target),
        level_number=2,
    )


def classify_ballanced(log, code):
    """Require ordered events from the custom-map transaction and the live scene."""
    checks = [
        ('probe_ready', r'\[ToolkitProbe\] probe-ready'),
        ('level_menu', r'\[ToolkitProbe\] activated Menu_Main Start'),
        ('map_requested', r'\[ToolkitProbe\] map-command 0 0'),
        ('map_loaded', r'Custom map load #\d+ completed: .*[\\/]Toolkit\.nmo \(level 2\)'),
        ('level_started', r'On Message StartLevel'),
        ('control_enabled', r'On Message BallNavActive'),
        ('menus_closed', r'\[ToolkitProbe\] menus-closed'),
        ('ball_active', r'\[ToolkitProbe\] active-ball (Ball_(?:Wood|Paper|Stone))'),
    ]
    milestones = []
    errors = []
    ball = None
    for line in log.splitlines():
        if '/ERROR]' in line or '/FATAL]' in line:
            errors.append(line[-500:])
        if len(milestones) == len(checks):
            continue
        stage, pattern = checks[len(milestones)]
        match = re.search(pattern + '$', line.strip())
        if match:
            milestones.append(stage)
            if stage == 'ball_active':
                ball = match.group(1)
    reasons = []
    if code not in (None, 0):
        reasons.append(f'Player exited with code {code}')
    if errors:
        reasons.append('BML+ reported errors')
    if not ball:
        reasons.append('Missing BML+ evidence: ' + checks[len(milestones)][0])
    return dict(
        stage=milestones[-1] if milestones else 'no_evidence',
        milestones=milestones,
        active_ball=ball,
        engine_errors=errors[:8],
        diagnostics='\n'.join(reasons),
        status='failed' if reasons else 'review',
    )


def run_ballanced(game, level, runtime, folder, seconds, expected):
    report = stage_ballanced(game, level, runtime, folder)
    if report['map_sha256'] != expected:
        raise ValueError('Level changed during validation')
    binary = folder / 'Bin' / report['player']
    env = dict(os.environ, HOME=str(folder), XDG_CONFIG_HOME=str(folder / 'config'))
    start = time.monotonic()
    with (folder / 'client.log').open('wb') as output:
        proc = subprocess.Popen(
            [str(binary)], cwd=binary.parent, env=env, stdout=output, stderr=output
        )
        try:
            code = proc.wait(timeout=seconds)
        except subprocess.TimeoutExpired:
            code = None
        finally:
            stop_process(proc)
    logs = {}
    for name in ('ModLoader/ModLoader.log', 'Bin/Player.log', 'client.log'):
        path = folder / name
        if path.is_file():
            logs[name] = path.read_text(encoding='utf-8', errors='replace')
    report.update(classify_ballanced(logs.get('ModLoader/ModLoader.log', ''), code))
    report.update(
        nmo_validation='passed',
        survived=code is None,
        exit_code=code,
        seconds=round(time.monotonic() - start, 2),
        logs={name: body[-1900:] for name, body in logs.items()},
        scope='Native BML+ startup only. Review rendering, input, shadows and respawn separately.',
    )
    return report


def stop_process(proc):
    if proc.poll() is None:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


def player_smoke(
    game, level, nmo, *, wine=None, seconds=25, direct=False, original=False, ballanced=None
):
    """A process surviving startup never automatically counts as a successful playthrough."""
    if not 1 <= seconds <= 300:
        raise ValueError('Test duration must be 1..300 seconds')
    if ballanced and (wine or original):
        raise ValueError('Select either native Ballanced + BML+ or the Windows Player')
    if not wine and not original:
        ballanced = ballanced or os.environ.get('BALLANCED_ROOT')
        if not ballanced and (game / 'Bin/Player').is_file():
            ballanced = game
    if not ballanced and not wine and os.name != 'nt':
        raise ValueError(
            'Pass --ballanced or set BALLANCED_ROOT to a native Ballanced runtime with BML+'
        )
    if not level.is_file() or level.suffix.lower() != '.nmo':
        raise ValueError('Select a packed .nmo level')
    expected = digest(level)
    nmo.run('validate', 'all', str(level))
    with tempfile.TemporaryDirectory(prefix='ballance-client-') as tmp:
        folder = Path(tmp) / 'Game'
        if ballanced:
            return run_ballanced(
                game, level, Path(ballanced).expanduser(), folder, seconds, expected
            )
        report = stage_player(game, level, folder, direct=direct, nmo=nmo, original=original)
        if report['map_sha256'] != expected:
            raise ValueError('Level changed during validation')
        report['nmo_validation'] = 'passed'
        env = os.environ.copy()
        cmd = [str(folder / 'Bin/Player.exe')]
        if wine:
            cmd.insert(0, str(wine))
            env.update(WINEDEBUG='-all', WINEPREFIX=str(Path(tmp) / 'prefix'))
        with (Path(tmp) / 'client.log').open('wb') as log:
            try:
                if wine:
                    ini = folder / 'Bin/Player.ini'
                    if ini.is_file():
                        ini.write_bytes(
                            ini.read_bytes()
                            .replace(b'Width=640', b'Width=1280')
                            .replace(b'Height=480', b'Height=800')
                            .replace(b'UnlockWidescreen=0', b'UnlockWidescreen=1')
                            .replace(b'UnlockHighResolution=0', b'UnlockHighResolution=1')
                        )
                    # The 2004 Player reads the installer settings rather than Player.ini.
                    # Only the disposable prefix receives these values.
                    settings = r'HKLM\Software\Ballance\Settings'
                    for key, value in [
                        ('FullScreen', 0),
                        ('VideoMode', 0x05000320),
                        ('VideoDriver', 0),
                        ('Language', 1),
                        ('TargetDir', 'Z:' + str(folder).replace('/', '\\')),
                    ]:
                        subprocess.run(
                            [
                                str(wine),
                                'reg',
                                'add',
                                settings,
                                '/v',
                                key,
                                '/t',
                                'REG_SZ' if isinstance(value, str) else 'REG_DWORD',
                                '/d',
                                str(value),
                                '/f',
                                '/reg:32',
                            ],
                            cwd=folder,
                            env=env,
                            stdout=log,
                            stderr=log,
                            check=True,
                            timeout=45,
                        )
                start = time.monotonic()
                proc = subprocess.Popen(cmd, cwd=folder / 'Bin', env=env, stdout=log, stderr=log)
                try:
                    proc.wait(timeout=seconds)
                    survived = False
                except subprocess.TimeoutExpired:
                    survived = True
                finally:
                    stop_process(proc)
            finally:
                if wine:
                    server = Path(shutil.which(str(wine)) or wine).resolve().with_name('wineserver')
                    if server.is_file():
                        subprocess.run(
                            [str(server), '-k'],
                            env=env,
                            timeout=10,
                            stdout=log,
                            stderr=log,
                            check=False,
                        )
        logs = {
            str(p.relative_to(folder)): p.read_bytes().decode('latin1')
            for p in folder.rglob('*.csv')
        }
        errors = [
            name
            for name, body in logs.items()
            if Path(name).name.lower().startswith('error')
            and any(
                row.count(',') >= 3 and 'systemname' not in row.lower() for row in body.splitlines()
            )
        ]
        code = None if survived else proc.returncode
        report.update(
            engine_errors=errors,
            diagnostics=(Path(tmp) / 'client.log').read_bytes()[-800:].decode('utf-8', 'replace'),
            status='review' if code in (None, 0) and not errors else 'failed',
            platform='Wine' if wine else 'Windows',
            survived=survived,
            seconds=round(time.monotonic() - start, 2),
            logs={name: body[-900:] for name, body in logs.items()},
            exit_code=code,
            scope='Startup only. Check the rendered level and gameplay separately.',
        )
        return report


def review_play(report, observe):
    """Attach human observations to this binary, level digest and run only."""
    if report['status'] != 'review':
        raise ValueError('Only an error-free unreviewed run can receive observations')
    checks = {
        'render': 'Did the expected level render beyond all setup and loading screens?',
        'input': 'Did the ball respond to player input?',
        'shadow': 'Did the ball cast a shadow on the tested floors?',
        'respawn': 'Did the ball respawn at the activated checkpoint after a fall?',
    }
    observations = {}
    for key, question in checks.items():
        choice = observe(question)
        observations[key] = {'y': 'passed', 'n': 'failed'}.get(choice, 'unverified')
        if key == 'render' and choice != 'y':
            break
    report['observations'] = observations
    report['scope'] = 'Manual observations in the reported runtime and startup mode only.'
    if 'failed' in observations.values():
        report['status'] = 'failed'
    elif len(observations) == len(checks) and set(observations.values()) == {'passed'}:
        report['status'] = 'passed'
