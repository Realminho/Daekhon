"""Offline validation of relocated venv recovery and Windows BAT routing."""
import importlib.util
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
from types import SimpleNamespace
import venv

import pytest

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('windows_runtime_v25_test', ROOT / 'windows_runtime.py')
runtime = importlib.util.module_from_spec(spec)
spec.loader.exec_module(runtime)


def info(prefix, **kw):
    data = dict(prefix=str(prefix), base_prefix=sys.base_prefix, base_executable=sys.executable,
                bits=64, version=[3, 13])
    data.update(kw)
    return SimpleNamespace(returncode=0, stdout=json.dumps(data), stderr='')


def test_executable_exists_but_exit_103_is_not_a_valid_venv(tmp_path):
    exe = tmp_path / '.venv/Scripts/python.exe'
    exe.parent.mkdir(parents=True)
    exe.write_bytes(b'old redirector')
    result = runtime.probe_venv(tmp_path, runner=lambda *a, **k: SimpleNamespace(
        returncode=103, stdout='', stderr='did not find executable at C:/Users/admin/pythoncore-3.14-64/python.exe'))
    assert not result['valid'] and '103' in result['reason'] and 'admin' in result['reason']


def test_activation_fallback_to_system_python_is_not_accepted(tmp_path):
    exe = tmp_path / '.venv/Scripts/python.exe'
    exe.parent.mkdir(parents=True)
    exe.touch()
    result = runtime.probe_venv(tmp_path, runner=lambda *a, **k: info(sys.base_prefix))
    assert not result['valid'] and 'another environment' in result['reason']


@pytest.mark.parametrize('change', [dict(bits=32), dict(version=[3, 10]), dict(version=[3, 15]),
                                   dict(base_executable='Z:/missing-base-python.exe')])
def test_unsupported_or_missing_base_is_not_accepted(tmp_path, change):
    exe = tmp_path / '.venv/Scripts/python.exe'
    exe.parent.mkdir(parents=True)
    exe.touch()
    assert not runtime.probe_venv(tmp_path, runner=lambda *a, **k: info(exe.parents[1], **change))['valid']


def test_valid_venv_is_not_recreated_or_moved(tmp_path):
    exe = tmp_path / '.venv/Scripts/python.exe'
    exe.parent.mkdir(parents=True)
    exe.touch()
    calls = []
    def run(args, **kwargs):
        calls.append(args)
        assert kwargs['env'].get('PYTHONHOME') is None
        return info(tmp_path / '.venv')
    result = runtime.ensure_venv(tmp_path, runner=run)
    assert result['valid'] and not result['changed'] and len(calls) == 1
    assert not list(tmp_path.glob('.venv.invalid-*'))


@pytest.mark.skipif(os.name != 'nt', reason='Windows venv redirector and CMD')
def test_real_moved_venv_reproduces_103_and_is_rebuilt_without_deleting_data(tmp_path):
    project = tmp_path / 'project with spaces'
    project.mkdir()
    old = project / '.venv'
    venv.EnvBuilder(with_pip=False).create(old)
    cfg = old / 'pyvenv.cfg'
    lines = cfg.read_text(encoding='utf-8').splitlines()
    cfg.write_text('\n'.join('home = C:\\missing-admin-python-3.14' if line.startswith('home =') else line
                             for line in lines) + '\n', encoding='utf-8')
    (old / 'sentinel.txt').write_text('keep previous environment', encoding='utf-8')
    user_file = project / 'user-target.json'
    user_file.write_text('{"x": 1}', encoding='utf-8')
    broken = runtime.probe_venv(project)
    assert not broken['valid'] and '103' in broken['reason']
    repaired = runtime.ensure_venv(project, base_python=sys.executable)
    assert repaired['valid'] and repaired['changed']
    assert Path(repaired['backup']).is_relative_to(project)
    assert (Path(repaired['backup']) / 'sentinel.txt').read_text(encoding='utf-8') == 'keep previous environment'
    assert user_file.read_text(encoding='utf-8') == '{"x": 1}'
    assert runtime.probe_venv(project)['valid']


@pytest.mark.skipif(os.name != 'nt', reason='Windows BAT interpreter')
def test_actual_installer_bat_uses_explicit_project_python_for_every_pip(tmp_path):
    """Stub pip/ODBC locally: never install, contact SQL, or launch a robot."""
    project = tmp_path / 'BAT path with spaces'
    project.mkdir()
    env_dir = project / '.venv'
    venv.EnvBuilder(with_pip=False).create(env_dir)
    shutil.copy2(ROOT / 'install_windows.bat', project)
    shutil.copy2(ROOT / 'windows_runtime.py', project)
    (project / 'requirements.txt').write_text('# offline stub\n', encoding='utf-8')
    (project / 'INSTALL_MSSQL_ODBC_DRIVER.bat').write_bytes(b'@echo off\r\nexit /b 0\r\n')
    (project / 'pyodbc.py').write_text("version='test';drivers=lambda:['ODBC Driver 18 for SQL Server']\n", encoding='utf-8')
    pip = project / 'pip'
    pip.mkdir()
    (pip / '__init__.py').touch()
    (pip / '__main__.py').write_text(
        "import sys,pathlib\nwith pathlib.Path('pip-calls.txt').open('a',encoding='utf-8') as f:f.write(sys.prefix+'\\n')\n", encoding='utf-8')
    # A local redirector acts as a working python.exe. py.exe deliberately
    # rejects launcher-only -3.x switches, exercising the fallback path.
    redirector = env_dir / 'Scripts/python.exe'
    shutil.copy2(redirector, project / 'python.exe')
    shutil.copy2(redirector, project / 'py.exe')
    shutil.copy2(env_dir / 'pyvenv.cfg', project / 'pyvenv.cfg')
    env = os.environ.copy()
    for key in ('PYTHONHOME', 'PYTHONPATH', 'VIRTUAL_ENV'):
        env.pop(key, None)
    env['PATH'] = str(project) + os.pathsep + env.get('PATH', '')
    result = subprocess.run(['cmd.exe', '/d', '/c', 'install_windows.bat'], cwd=project,
                            env=env, capture_output=True, text=True, errors='replace', timeout=30.)
    assert result.returncode == 0, result.stdout + result.stderr
    assert 'Installation complete' in result.stdout
    calls = (project / 'pip-calls.txt').read_text(encoding='utf-8').splitlines()
    assert len(calls) == 2 and all(Path(p).resolve() == env_dir.resolve() for p in calls)


def test_direct_bootstrap_repairs_existing_broken_file_before_exec(monkeypatch, tmp_path):
    import run_webui
    (tmp_path / 'seer_client').mkdir()
    (tmp_path / '.venv/Scripts').mkdir(parents=True)
    (tmp_path / '.venv/Scripts/python.exe').touch()
    (tmp_path / 'windows_runtime.py').write_text(
        "from pathlib import Path\ndef probe_venv(root):return dict(valid=(Path(root)/'repaired').exists(),reason='exit 103')\n", encoding='utf-8')
    monkeypatch.setattr(run_webui, '__file__', str(tmp_path / 'seer_client/run_webui.py'))
    monkeypatch.delenv('SEER_WINDOWS_BOOTSTRAPPED', raising=False)
    calls = []
    def install(args, **kw):
        assert args[0] == 'cmd.exe'
        calls.append('repair')
        (tmp_path / 'repaired').touch()
        return SimpleNamespace(returncode=0)
    monkeypatch.setattr(run_webui.subprocess, 'run', install)
    def launch(executable, args, env):
        calls.append('exec')
        assert env['SEER_WINDOWS_BOOTSTRAPPED'] == '1'
        raise RuntimeError('test stops before WebUI execution')
    monkeypatch.setattr(run_webui.os, 'execve', launch)
    with pytest.raises(RuntimeError, match='test stops'):
        run_webui._bootstrap_windows_runtime()
    assert calls == ['repair', 'exec']
