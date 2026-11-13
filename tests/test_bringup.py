"""Bringup must select one driver owner and preserve graceful tmux shutdown."""
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import sys
import time
import uuid

import pytest
import yaml


ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.skipif(shutil.which('tmux') is None, reason='tmux not installed')
def test_tmux_stop_delivers_sigint_and_does_not_replace_live_session(tmp_path):
    session = 'rsim-test-' + uuid.uuid4().hex[:10]
    marker = tmp_path/'graceful stop.txt'
    child = tmp_path/'child.py'
    child.write_text('import signal,time\nfrom pathlib import Path\n'
        f'def stop(*_):\n time.sleep(.1)\n print("cleanup complete",flush=True)\n Path({str(marker)!r}).write_text("stopped"); raise SystemExit(0)\n'
        'signal.signal(signal.SIGINT,stop)\nprint("ready",flush=True)\n'
        'while True: time.sleep(.05)\n')
    script = tmp_path/'entry.sh'
    script.write_text('launch_entry=$(realpath "${BASH_SOURCE[0]}")\n'
        f'source {shlex.quote(str(ROOT/"examples/_launch.sh"))}\n'
        'launch_help() { :; }\n'
        'launch_main test "$@"\n')
    # Exercise the YAML exec path as well as SIGINT delivery through tmux/tee.
    recipe = tmp_path/'launch recipe.yaml'
    recipe.write_text(yaml.safe_dump({'commands': {'main': [sys.executable, str(child)]}}))
    settings = tmp_path/'entry.env'
    settings.touch()
    env = {**os.environ, 'RSIM_TMUX_SESSION': session, 'RSIM_ENV_FILE': str(settings),
           'RSIM_CONDA_ENV': '', 'RSIM_CONFIG': str(recipe)}
    def invoke(action):
        return subprocess.run(['bash', str(script), action], env=env, capture_output=True, text=True, timeout=20)
    try:
        assert invoke('start').returncode == 0
        deadline = time.monotonic()+5
        while 'ready' not in invoke('status').stdout:
            assert time.monotonic() < deadline
            time.sleep(.05)
        duplicate = invoke('start')
        assert duplicate.returncode != 0 and 'Session exists' in duplicate.stderr
        assert not marker.exists()
        stopped = invoke('stop')
        assert stopped.returncode == 0, stopped.stderr
        assert marker.read_text() == 'stopped'
    finally:
        subprocess.run(['tmux', 'kill-session', '-t', '='+session], capture_output=True)


@pytest.mark.skipif(shutil.which('tmux') is None, reason='tmux not installed')
def test_hardware_windows_have_independent_lifetimes(tmp_path):
    session='rsim-test-'+uuid.uuid4().hex[:10]
    child=tmp_path/'child.py'
    child.write_text('import time\nprint("ready",flush=True)\nwhile True:time.sleep(.1)\n')
    script=tmp_path/'group.sh'
    script.write_text('launch_entry=$(realpath "${BASH_SOURCE[0]}")\n'
        f'source {shlex.quote(str(ROOT/"examples/_launch.sh"))}\n'
        'launch_group=1\nLAUNCH_WINDOWS=(motor imu)\nlaunch_help() { :; }\n'
        'launch_main test "$@"\n')
    recipe = tmp_path/'hardware.yaml'
    recipe.write_text(yaml.safe_dump({'commands': {
        name: [sys.executable, str(child)] for name in ('motor', 'imu')}}))
    settings = tmp_path/'group.env'
    settings.touch()
    env={**os.environ,'RSIM_TMUX_SESSION':session,'RSIM_ENV_FILE':str(settings),
         'RSIM_CONDA_ENV':'','RSIM_CONFIG':str(recipe)}
    def invoke(*args):return subprocess.run(['bash',str(script),*args],env=env,capture_output=True,text=True,timeout=20)
    try:
        assert invoke('start').returncode==0
        deadline=time.monotonic()+5
        while invoke('status').stdout.count('ready')<2:
            assert time.monotonic()<deadline
            time.sleep(.05)
        assert invoke('stop','imu').returncode==0
        assert 'dead=0' in invoke('status','motor').stdout
        assert invoke('start','imu').returncode==0
        assert invoke('stop','motor').returncode==0
        assert 'dead=0' in invoke('status','imu').stdout
        assert invoke('stop','imu').returncode==0
    finally:
        subprocess.run(['tmux','kill-session','-t','='+session],capture_output=True)


def test_launch_recipe_resolves_paths_and_executes_literal_arguments(tmp_path):
    import json
    from rsim.apps.launch_config import resolve_command

    marker = tmp_path/'argv.json'
    recipe = tmp_path/'launch.yaml'
    literal = '$(touch should-not-exist) with spaces'
    recipe.write_text(yaml.safe_dump({
        'environment': {'RECIPE_DIR': '${CONFIG_DIR}', 'VALUE': literal},
        'commands': {'main': [sys.executable, '-c',
            'import os,sys,json;from pathlib import Path;'
            'Path(sys.argv[1]).write_text(json.dumps([sys.argv[2:],os.environ["RECIPE_DIR"]]))',
            str(marker), '${VALUE}', '${RSIM_ROOT}']},
    }).replace('$(touch', '$$(touch'))
    argv, env = resolve_command(recipe, arguments=['last argument'], environ={})
    assert argv[-3:] == [literal, str(ROOT), 'last argument']
    assert env['RECIPE_DIR'] == str(tmp_path)
    result = subprocess.run([sys.executable, '-m', 'rsim.apps.launch_config',
        '--config', str(recipe), '--', 'last argument'], cwd=ROOT, capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    assert json.loads(marker.read_text()) == [[literal, str(ROOT), 'last argument'], str(tmp_path)]


@pytest.mark.parametrize('text,match', [
    ('commands: {main: echo hello}', 'argv'),
    ('commands: {main: [echo, 42]}', 'argv'),
    ('commands: {main: [echo, "${MISSING}"]}', 'substitution'),
    ('commands: {main: [echo]}\ncommands: {main: [false]}', 'duplicate'),
    ('schema_version: true\ncommands: {main: [echo]}', 'schema'),
    ('environment: {BAD-NAME: x}\ncommands: {main: [echo]}', 'environment name'),
])
def test_invalid_launch_recipe_fails_before_exec(tmp_path, text, match):
    from rsim.apps.launch_config import resolve_command
    recipe = tmp_path/'bad.yaml'
    recipe.write_text(text)
    with pytest.raises(ValueError, match=match):
        resolve_command(recipe, environ={})


def test_adjacent_env_precedence_and_invocation_directory(tmp_path):
    script = tmp_path/'entry.sh'
    script.write_text('launch_entry=$(realpath "${BASH_SOURCE[0]}")\n'
        f'source {shlex.quote(str(ROOT/"examples/_launch.sh"))}\n'
        'launch_help() { :; }\nlaunch_main test "$@"\n')
    for name in ('directory', 'entry', 'explicit'):
        recipe = tmp_path/(name+'.yaml')
        recipe.write_text(yaml.safe_dump({'commands': {'main': ['echo', name, '${RSIM_ROOT}']}}))
        (tmp_path/(name+'.env')).write_text('RSIM_CONDA_ENV=\nRSIM_CONFIG='+shlex.quote(str(recipe))+'\n')
    (tmp_path/'directory.env').rename(tmp_path/'.env')
    env = {key: value for key, value in os.environ.items() if not key.startswith('RSIM_')}
    def plan(settings):
        result = subprocess.run(['bash', str(script), 'plan'], env=settings, cwd=tmp_path,
                                capture_output=True, text=True, timeout=15)
        assert result.returncode == 0, result.stderr
        return result.stdout
    assert 'echo entry '+str(ROOT) in plan(env)
    assert 'echo explicit ' in plan({**env, 'RSIM_ENV_FILE': str(tmp_path/'explicit.env')})
    assert 'echo explicit ' in plan({**env, 'RSIM_ENV_FILE': 'explicit.env'})
    (tmp_path/'entry.env').unlink()
    assert 'echo directory ' in plan(env)


def test_remote_recipe_keeps_zero_default_and_command_subcommand(tmp_path):
    recipe = tmp_path/'remote.yaml'
    recipe.write_text(yaml.safe_dump({'commands': {'main': ['echo', 'keyboard'],
                                                  'command': ['echo', 'rpc']}}))
    settings = tmp_path/'remote.env'
    settings.touch()
    env = {**os.environ, 'RSIM_ENV_FILE': str(settings),
           'RSIM_CONDA_ENV': '', 'RSIM_CONFIG': str(recipe)}
    def plan(*args):
        result = subprocess.run(['bash', str(ROOT/'examples/control/start_remote.sh'), 'plan', *args],
            env=env, cwd=tmp_path, capture_output=True, text=True, timeout=15)
        assert result.returncode == 0, result.stderr
        return result.stdout
    assert 'echo keyboard --dry-run' in plan()
    assert '--dry-run' not in plan('--live')
    assert 'echo rpc move 0' in plan('command', 'move', '0')


@pytest.mark.parametrize('action', ['plan', 'run', 'start'])
def test_launch_requires_recipe_without_reading_historical_settings(tmp_path, action):
    examples = tmp_path/'examples'
    examples.mkdir()
    shutil.copy(ROOT/'examples/_launch.sh', examples/'_launch.sh')
    script = examples/'start_test.sh'
    script.write_text('launch_entry=$(realpath "${BASH_SOURCE[0]}")\n'
                     'source "$(dirname "$launch_entry")/_launch.sh"\n'
                     'launch_main test "$@"\n')
    configs = tmp_path/'configs'
    configs.mkdir()
    marker = tmp_path/'old-settings-read'
    (configs/'test.env').write_text(f'touch {shlex.quote(str(marker))}\nRSIM_CONFIG=obsolete.yaml\n')
    env = {key: value for key, value in os.environ.items() if not key.startswith('RSIM_')}
    result = subprocess.run(['bash', str(script), action], env=env, cwd=tmp_path,
                            capture_output=True, text=True, timeout=15)
    assert result.returncode == 2
    assert 'RSIM_CONFIG is required' in result.stderr
    assert not marker.exists()


def test_explicit_missing_env_fails_instead_of_loading_adjacent_settings(tmp_path):
    env = {**os.environ, 'RSIM_ENV_FILE': str(tmp_path/'missing.env')}
    result = subprocess.run(['bash', str(ROOT/'examples/control/start_remote.sh'), 'plan'],
                            env=env, capture_output=True, text=True, timeout=15)
    assert result.returncode == 2
    assert 'Environment file not found' in result.stderr
